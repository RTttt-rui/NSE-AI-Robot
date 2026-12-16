#ifndef NSE_REZERO_CONTROL_H
#define NSE_REZERO_CONTROL_H
#include <stdint.h>
#include <math.h>

/* 双板人工复位事务。所有时差使用无符号HAL tick差值，支持tick回绕。
 * 阈值为初版静止台架候选，角度deg、速度rad/s、温度℃，尚未实机验证。 */
enum
{
    RZ_IDLE = 0,
    RZ_ARM,
    RZ_LARGE,
    RZ_SMALL,
    RZ_STILL,
    RZ_SAMPLE,
    RZ_PREPARED,
    RZ_COMMIT,
    RZ_RELEASE,
    RZ_DONE,
};
enum { RZ_INS_PREPARED = 2u, RZ_INS_DONE = 3u, RZ_INS_FAILED = 4u };

#define RZ_ENTRY_MS 500u
#define RZ_SETTLE_MS 500u
#define RZ_PHASE_TIMEOUT_MS 30000u
#define RZ_PEER_TIMEOUT_MS 2000u
#define RZ_AXIS_SPEED_RAD_S 0.02f
#define RZ_GYRO_MAX_RAD_S 0.05f
#define RZ_GYRO_SPAN_RAD_S 0.008f
#define RZ_TEMP_ERROR_C 2.0f
#define RZ_TEMP_SPAN_C 0.5f
#define RZ_SAMPLE_MS 2000u
#define RZ_MIN_SAMPLES 1800u

typedef struct
{
    uint8_t valid, home, still, fault;
} NSERezeroAxes;

typedef struct
{
    uint32_t id, serial, since, stable_since, peer_boot, peer_seen_at;
    uint8_t phase, edge_ready, last_up, timing, locked;
} NSERezeroLower;

typedef struct
{
    uint32_t id, boot, since;
    uint8_t phase, locked;
} NSERezeroUpper;

static inline int NSERezeroActive(uint8_t phase)
{
    return phase >= RZ_ARM && phase <= RZ_DONE;
}

static inline void NSERezeroLowerAbort(NSERezeroLower *s, uint32_t now)
{
    s->id = 0;
    s->peer_boot = 0;
    s->phase = RZ_IDLE;
    s->since = s->stable_since = s->peer_seen_at = now;
    s->timing = 0;
    s->locked = 0;
}

static inline void NSERezeroUpperAbort(NSERezeroUpper *s, uint32_t now)
{
    s->id = 0;
    s->phase = RZ_IDLE;
    s->since = now;
    s->locked = 0;
}

static inline void NSERezeroLowerAdvance(NSERezeroLower *s, uint8_t phase, uint32_t now)
{
    s->phase = phase;
    s->since = now;
    s->timing = 0;
}

/* 上档边沿启动事务。任何失联、输入离开安全位置、反馈故障或超时都只取消本次事务，
 * 清除id和locked后回到IDLE；用户拨离上档再拨回即可重试，不保留失败锁存。 */
static inline void NSERezeroLowerStep(NSERezeroLower *s, uint32_t now,
    int rc_ok, int up, int neutral, int link, uint32_t peer_boot,
    uint32_t peer_id, uint8_t peer_phase, NSERezeroAxes a, uint8_t ins)
{
    if (!rc_ok)
    {
        s->edge_ready = 0;
        s->last_up = 0;
    }
    else if (!up)
        s->edge_ready = 1;

    if (s->phase == RZ_DONE && rc_ok && !up)
    {
        NSERezeroLowerAbort(s, now);
        return;
    }

    if (s->phase == RZ_IDLE)
    {
        /* 来源3719544旧条件额外要求!s->last_up，导致拨上时尚未回中/上线便吞掉边沿。
         * 当前保留待触发意图直到条件满足；事务启动才消耗edge_ready，失败仍须重新拨档。 */
        if (rc_ok && up && s->edge_ready && neutral && link &&
            peer_boot && a.valid && !a.fault)
        {
            s->edge_ready = 0;
            if (++s->serial == 0)
                ++s->serial;
            s->id = s->serial;
            s->peer_boot = peer_boot;
            s->locked = 0;
            s->phase = RZ_ARM;
            s->since = s->stable_since = now;
            s->peer_seen_at = now;
            s->timing = 0;
        }
        s->last_up = (uint8_t)(rc_ok && up);
        return;
    }

    s->last_up = (uint8_t)(rc_ok && up);
    if (!rc_ok || !up || !neutral || !link || !peer_boot || !a.valid || a.fault ||
        (s->peer_boot && s->peer_boot != peer_boot) || ins == RZ_INS_FAILED ||
        (s->phase != RZ_DONE && now - s->since > RZ_PHASE_TIMEOUT_MS) ||
        (peer_id && peer_id != s->id) ||
        (s->phase == RZ_ARM && peer_id != s->id && now - s->since > RZ_PEER_TIMEOUT_MS) ||
        (s->phase != RZ_ARM && peer_id != s->id))
    {
        NSERezeroLowerAbort(s, now);
        return;
    }
    s->peer_boot = peer_boot;
    if (peer_id == s->id)
        s->peer_seen_at = now;

    if (s->phase == RZ_ARM)
    {
        if (peer_id == s->id && peer_phase == RZ_ARM && a.still)
        {
            if (!s->timing)
            {
                s->timing = 1;
                s->stable_since = now;
            }
            if (now - s->stable_since >= RZ_ENTRY_MS)
            {
                s->locked = 1;
                NSERezeroLowerAdvance(s, RZ_LARGE, now);
            }
        }
        else
            s->timing = 0;
    }
    else if (s->phase == RZ_LARGE)
    {
        if (a.home && a.still && peer_id == s->id && peer_phase == RZ_LARGE)
            NSERezeroLowerAdvance(s, RZ_SMALL, now);
    }
    else if (s->phase == RZ_SMALL)
    {
        if (a.home && a.still && peer_id == s->id && peer_phase == RZ_STILL)
            NSERezeroLowerAdvance(s, RZ_STILL, now);
    }
    else if (s->phase == RZ_STILL)
    {
        if (a.home && a.still && peer_id == s->id && peer_phase == RZ_STILL)
        {
            if (!s->timing)
            {
                s->timing = 1;
                s->stable_since = now;
            }
            if (now - s->stable_since >= RZ_SETTLE_MS)
                NSERezeroLowerAdvance(s, RZ_SAMPLE, now);
        }
        else
            s->timing = 0;
    }
    else if (s->phase == RZ_SAMPLE)
    {
        /* 来源3719544未复核当前机械位置/静止；窗口完成不代表提交时仍然静止。 */
        if (a.home && a.still && peer_id == s->id &&
            peer_phase == RZ_PREPARED && ins == RZ_INS_PREPARED)
            NSERezeroLowerAdvance(s, RZ_COMMIT, now);
    }
    else if (s->phase == RZ_COMMIT)
    {
        /* 来源3719544仅检查对端阶段；当前释放提交前再检查本板归中和静止。 */
        if (a.home && a.still && peer_id == s->id && peer_phase == RZ_COMMIT)
            NSERezeroLowerAdvance(s, RZ_RELEASE, now);
    }
    else if (s->phase == RZ_RELEASE)
    {
        if (ins == RZ_INS_FAILED || (peer_id && peer_id != s->id))
        {
            NSERezeroLowerAbort(s, now);
            return;
        }
        if (ins == RZ_INS_DONE && peer_id == s->id && peer_phase == RZ_DONE)
            NSERezeroLowerAdvance(s, RZ_DONE, now);
    }
}

/* 上板只接受当前下板会话中按顺序到达的事务。失联或本地状态异常会释放复位锁，
 * 不进入错误锁存；正常BP_ENABLE授权仍由原有独立握手处理。 */
static inline void NSERezeroUpperStep(NSERezeroUpper *s, uint32_t now,
    int safe, uint32_t boot, uint32_t id, uint8_t command,
    NSERezeroAxes a, uint8_t ins)
{
    if (!safe || !boot || (s->boot && s->boot != boot))
    {
        s->boot = boot;
        NSERezeroUpperAbort(s, now);
        return;
    }
    s->boot = boot;

    if (s->phase != RZ_IDLE && id != s->id)
    {
        NSERezeroUpperAbort(s, now);
        return;
    }

    if (!id && command == RZ_IDLE)
    {
        if (s->phase == RZ_DONE || s->phase != RZ_IDLE)
            NSERezeroUpperAbort(s, now);
        return;
    }

    if (command == RZ_ARM && id && s->phase == RZ_IDLE)
    {
        if (!a.valid || a.fault || !a.still)
            return;
        s->id = id;
        s->phase = RZ_ARM;
        s->since = now;
    }
    if (!id || id != s->id || s->phase == RZ_IDLE)
        return;
    if (!a.valid || a.fault || ins == RZ_INS_FAILED ||
        (s->phase != RZ_DONE && now - s->since > RZ_PHASE_TIMEOUT_MS))
    {
        NSERezeroUpperAbort(s, now);
        return;
    }

    switch (s->phase)
    {
    case RZ_ARM:
        if (command == RZ_LARGE)
        {
            s->phase = RZ_LARGE;
            s->locked = 1;
            s->since = now;
        }
        else if (command != RZ_ARM)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_LARGE:
        if (command == RZ_SMALL)
        {
            s->phase = RZ_SMALL;
            s->since = now;
        }
        else if (command != RZ_LARGE)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_SMALL:
        if (command == RZ_SMALL && a.home && a.still)
        {
            s->phase = RZ_STILL;
            s->since = now;
        }
        else if (command != RZ_SMALL)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_STILL:
        if (command == RZ_SAMPLE && a.home && a.still)
        {
            s->phase = RZ_SAMPLE;
            s->since = now;
        }
        /* 来源3719544旧条件：command != RZ_STILL && command != RZ_SAMPLE。
         * 上报STILL后下板尚未收到确认时仍发送SMALL，须等待而非取消。 */
        else if (command != RZ_SMALL && command != RZ_STILL && command != RZ_SAMPLE)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_SAMPLE:
        if (ins == RZ_INS_PREPARED)
        {
            s->phase = RZ_PREPARED;
            /* 来源a61df64：原实现漏重置s->since导致RZ_SAMPLE与RZ_PREPARED共享30s超时；当前进入新阶段重置计时。 */
            s->since = now;
        }
        else if (command != RZ_SAMPLE)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_PREPARED:
        if (command == RZ_COMMIT && a.home && a.still)
        {
            s->phase = RZ_COMMIT;
            s->since = now;
        }
        else if (command != RZ_SAMPLE && command != RZ_COMMIT)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_COMMIT:
        /* 来源3719544只检查command；上板也须在释放时仍处于机械中心且静止。 */
        if (command == RZ_RELEASE && a.home && a.still)
        {
            s->phase = RZ_RELEASE;
            s->since = now;
        }
        else if (command != RZ_COMMIT && command != RZ_RELEASE)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_RELEASE:
        if (ins == RZ_INS_DONE)
            s->phase = RZ_DONE;
        else if (command != RZ_RELEASE)
            NSERezeroUpperAbort(s, now);
        break;
    case RZ_DONE:
        /* 来源3719544旧条件：command != RZ_DONE。
         * 完成上报被下板确认前，合法命令仍为RELEASE。 */
        if (command != RZ_RELEASE && command != RZ_DONE)
            NSERezeroUpperAbort(s, now);
        break;
    default:
        NSERezeroUpperAbort(s, now);
        break;
    }
}

/* 输入为扣除现有偏置后的角速度；均值恢复为原始传感器零偏。
 * 窗口中任一样本异常都会拒绝本次标定，由调用方清除事务并允许重试。 */
typedef struct
{
    uint32_t count, first, last;
    float mean[3], lo[3], hi[3], accel[3], tlo, thi;
} NSEGyroWindow;

static inline int NSEGyroWindowPush(NSEGyroWindow *w, uint32_t now,
    const float residual[3], const float offset[3], const float acc[3], float temp, float ref)
{
    float accel_norm2 = 0.0f;
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!isfinite(acc[i]) || !isfinite(residual[i]) || !isfinite(offset[i]) ||
            fabsf(residual[i]) > RZ_GYRO_MAX_RAD_S || fabsf(residual[i] + offset[i]) > 0.1f)
            return -1;
        accel_norm2 += acc[i] * acc[i];
    }
    if (!isfinite(temp) || fabsf(temp - ref) > RZ_TEMP_ERROR_C ||
        accel_norm2 < 9.3f * 9.3f || accel_norm2 > 10.3f * 10.3f)
        return -1;
    if (w->count && (now - w->last > 5u || now == w->last))
        return -1;
    if (!w->count)
    {
        w->first = now;
        w->tlo = w->thi = temp;
    }
    w->last = now;
    ++w->count;
    if (temp < w->tlo) w->tlo = temp;
    if (temp > w->thi) w->thi = temp;
    if (w->thi - w->tlo > RZ_TEMP_SPAN_C)
        return -1;
    for (unsigned i = 0; i < 3; ++i)
    {
        float raw = residual[i] + offset[i];
        if (w->count == 1) w->lo[i] = w->hi[i] = raw;
        if (raw < w->lo[i]) w->lo[i] = raw;
        if (raw > w->hi[i]) w->hi[i] = raw;
        if (w->hi[i] - w->lo[i] > RZ_GYRO_SPAN_RAD_S)
            return -1;
        w->mean[i] += (raw - w->mean[i]) / (float)w->count;
        w->accel[i] += (acc[i] - w->accel[i]) / (float)w->count;
    }
    return w->count >= RZ_MIN_SAMPLES && now - w->first >= RZ_SAMPLE_MS;
}

#endif
