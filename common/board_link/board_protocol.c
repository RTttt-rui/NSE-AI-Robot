#include "board_protocol.h"
#include <string.h>
static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}
static void put32(uint8_t *p, uint32_t x)
{
    put16(p, (uint16_t)x);
    put16(p + 2, (uint16_t)(x >> 16));
}
static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t get32(const uint8_t *p)
{
    return get16(p) | ((uint32_t)get16(p + 2) << 16);
}
/* 不依赖实现定义的无符号到有符号溢出转换，也不进行未对齐指针解引用。 */
static int16_t signed16(uint16_t v)
{
    return v <= 32767u ? (int16_t)v : (int16_t)(-1 - (int32_t)(65535u - v));
}
static int32_t signed32(uint32_t v)
{
    return v <= 2147483647u ? (int32_t)v : -1 - (int32_t)(UINT32_MAX - v);
}
void BPEncodeLower(uint8_t o[BP_LOWER_SIZE], const BPLower *s)
{
    memset(o, 0, BP_LOWER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->flags;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->remote_seq);
    put16(o + 10, s->remote_age);
    for (unsigned i = 0; i < 5; i++)
        put16(o + 12 + 2 * i, (uint16_t)s->channel[i]);
    o[22] = s->switch_left;
    o[23] = s->switch_right;
    put32(o + 24, s->reset_id);
    o[28] = s->reset_phase; /* 29..30保留0，取消旧键鼠字段 */
    o[31] = s->mode;
    o[32] = s->ref_valid;
    o[33] = s->robot_id;
    put16(o + 34, s->heat);
    put16(o + 36, s->heat_limit);
    put16(o + 38, s->cooling);
    put16(o + 40, s->bullet_speed_cms);
    put16(o + 42, (uint16_t)s->large_yaw_cdeg);
    put32(o + 44, (uint32_t)s->base_wz_mdeg_s);
    o[48] = s->lower_ready;
    o[49] = s->speed_limit_mps;
    put16(o + 50, s->arm_epoch);
    put16(o + 52, s->fire_event);
    o[54] = s->event_kind;
    o[55] = s->event_arg;
    o[56] = s->output_flags;
    o[57] = s->barrel;
    put16(o + 58, s->heat_seq);
}
int BPDecodeLower(BPLower *s, const uint8_t *p, size_t n)
{
    if (!s || !p || n != BP_LOWER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & 0x80u) ||
        (p[31] > 3 || p[31] == 2) || (p[29] || p[30] || p[28] > RZ_DONE || (!!get32(p + 24) != !!p[28])) ||
        (p[32] & ~15u) || (p[48] & ~7u) || (p[56] & ~7u) || p[57] != 1 || p[54] > 1 ||
        (p[54] && (!get16(p + 52) || p[55] != 1)))
        return 0;
    memset(s, 0, sizeof(*s));
    s->flags = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->remote_seq = get16(p + 8);
    s->remote_age = get16(p + 10);
    for (unsigned i = 0; i < 5; i++)
    {
        s->channel[i] = signed16(get16(p + 12 + 2 * i));
        if (s->channel[i] < -660 || s->channel[i] > 660)
            return 0;
    }
    s->switch_left = p[22];
    s->switch_right = p[23];
    if ((s->flags & BP_RC_VALID) &&
        (!s->switch_left || s->switch_left > 3 || !s->switch_right || s->switch_right > 3))
        return 0;
    s->reset_id = get32(p + 24);
    s->reset_phase = p[28];
    s->mode = p[31];
    s->ref_valid = p[32];
    s->robot_id = p[33];
    s->heat = get16(p + 34);
    s->heat_limit = get16(p + 36);
    s->cooling = get16(p + 38);
    s->bullet_speed_cms = get16(p + 40);
    s->large_yaw_cdeg = signed16(get16(p + 42));
    s->base_wz_mdeg_s = signed32(get32(p + 44));
    s->lower_ready = p[48];
    s->speed_limit_mps = p[49];
    s->arm_epoch = get16(p + 50);
    s->fire_event = get16(p + 52);
    s->event_kind = p[54];
    s->event_arg = p[55];
    s->output_flags = p[56];
    s->barrel = p[57];
    s->heat_seq = get16(p + 58);
    return s->large_yaw_cdeg >= -18000 && s->large_yaw_cdeg < 18000;
}
void BPEncodeUpper(uint8_t o[BP_UPPER_SIZE], const BPUpper *s)
{
    memset(o, 0, BP_UPPER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->status;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->echo_lower_seq);
    put16(o + 10, s->ack_arm_epoch);
    put32(o + 12, s->echo_lower_boot);
    put16(o + 16, (uint16_t)s->small_yaw_cdeg);
    put16(o + 18, (uint16_t)s->pitch_cdeg);
    put32(o + 20, s->reset_id);
    put16(o + 24, s->fault);
    put16(o + 26, s->vision_age);
    put16(o + 28, s->vision_seq);
    put16(o + 30, s->ack_fire_event);
    put32(o + 32, s->loader_cycles);
    o[36] = s->request_valid;
    o[37] = s->mode;
    o[38] = s->event_result;
    o[39] = s->reset_phase;
}
int BPDecodeUpper(BPUpper *s, const uint8_t *p, size_t n)
{
    /* 来源bda395c：原校验仅允许status低6位(0x3F)，新增BP_U_VISION_TARGET(0x40)后
     * 会误拒合法目标位；原if校验保留在#else上方对照，当前使用BP_U_STATUS_MASK(0x7F)，bit7仍拒绝。
     * 当前生效实现见下方if。 */
#if 0 /* bda395c */
    if (!s || !p || n != BP_UPPER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & ~63u) || p[36] ||
        (p[39] > RZ_DONE || (!!get32(p + 20) != !!p[39])) || (p[37] > 3 || p[37] == 2) || p[38] > 3)
        return 0;
#endif
    if (!s || !p || n != BP_UPPER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & ~BP_U_STATUS_MASK) || p[36] ||
        (p[39] > RZ_DONE || (!!get32(p + 20) != !!p[39])) || (p[37] > 3 || p[37] == 2) || p[38] > 3)
        return 0;
    memset(s, 0, sizeof(*s));
    s->status = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->echo_lower_seq = get16(p + 8);
    s->ack_arm_epoch = get16(p + 10);
    s->echo_lower_boot = get32(p + 12);
    s->small_yaw_cdeg = signed16(get16(p + 16));
    s->pitch_cdeg = signed16(get16(p + 18));
    s->reset_id = get32(p + 20);
    s->reset_phase = p[39];
    s->fault = get16(p + 24);
    s->vision_age = get16(p + 26);
    s->vision_seq = get16(p + 28);
    s->ack_fire_event = get16(p + 30);
    s->loader_cycles = get32(p + 32);
    s->mode = p[37];
    s->event_result = p[38];
    return 1;
}
uint8_t BPCRC8(const uint8_t *p, size_t n)
{
    uint8_t c = 0;
    while (n--)
    {
        c ^= *p++;
        for (unsigned j = 0; j < 8; j++)
            c = (uint8_t)((c & 128u) ? ((unsigned)c << 1) ^ 0x31u : ((unsigned)c << 1));
    }
    return c;
}
int BPSequenceNew(uint16_t next, uint16_t previous)
{
    uint16_t d = (uint16_t)(next - previous);
    return d && d < 0x8000u;
}
int BPRemoteUsable(const BPLower *s, uint32_t age)
{
    return s && (s->flags & BP_RC_VALID) && age < BP_LINK_TIMEOUT_MS && s->remote_age < BP_RC_TIMEOUT_MS &&
           age < BP_RC_TIMEOUT_MS - s->remote_age;
}
int BPRemoteNeutral(const BPLower *s)
{
    for (unsigned i = 0; i < 4; i++)
        if (s->channel[i] < -30 || s->channel[i] > 30)
            return 0;
    return s->channel[4] >= -100 && s->channel[4] <= 100 && !s->buttons && !s->keys;
}
void BPLocalArmStep(BPLocalArm *a, int control_ok, int stop, int neutral, uint32_t now)
{
    if (stop)
    {
        a->stop_seen = 1;
        a->require_stop = 1;
    }
    if (!control_ok || stop)
    {
        if (a->enabled)
            a->require_stop = 1;
        /* 来源a61df64：非stop故障退出时原实现未清除残留stop_seen；当前同步清零以强制故障后重新拨停。 */
        if (!stop)
            a->stop_seen = 0;
        a->enabled = 0;
        a->neutral_timing = 0;
        return;
    }
    if (a->enabled)
        return;
    if (!neutral || (a->require_stop && !a->stop_seen))
    {
        a->neutral_timing = 0;
        return;
    }
    if (!a->neutral_timing)
    {
        a->neutral_since = now;
        a->neutral_timing = 1;
    }
    if (now - a->neutral_since >= 200u)
    {
        a->enabled = 1;
        a->require_stop = 0;
        a->stop_seen = 0;
        a->neutral_timing = 0;
    }
}
void BPLowerArmStep(BPLowerArm *a, const BPUpper *p, int link, int rc, int stop, int neutral, uint32_t now)
{
    if (link && p->boot != a->peer_boot)
    {
        if (a->ever_armed)
            a->require_stop = 1;
        if (!stop)
            a->stop_seen = 0;
        a->peer_boot = p->boot;
        a->phase = 0;
        a->neutral_timing = 0;
    }
    if (stop)
    {
        a->stop_seen = 1;
        a->require_stop = 1;
    }
    if (!link || !rc || stop || (link && (p->fault & BP_FAULT_CRITICAL_MASK)))
    {
        if (a->phase || a->ever_armed)
            a->require_stop = 1;
        /* 来源a61df64：非stop故障退出时原实现未清除残留stop_seen；当前同步清零以强制故障后重新拨停。 */
        if (!stop)
            a->stop_seen = 0;
        a->phase = 0;
        a->neutral_timing = 0;
        return;
    }
    if (a->phase == 0)
    {
        if (!neutral || !(p->status & BP_U_SAFE_SEEN) || (a->require_stop && !a->stop_seen))
        {
            a->neutral_timing = 0;
            return;
        }
        if (!a->neutral_timing)
        {
            a->neutral_since = now;
            a->neutral_timing = 1;
        }
        if (now - a->neutral_since >= 200u)
        {
            if (++a->epoch == 0)
                ++a->epoch;
            a->phase = 1;
            a->neutral_timing = 0;
            a->require_stop = 0;
            a->stop_seen = 0;
        }
    }
    else if (a->phase == 1 && !(p->status & BP_U_SAFE_SEEN))
    {
        /* 对端尚未上电/反馈晚到导致拒绝REQUEST时，先重新发布SAFE，避免双方永久等待。 */
        a->phase = 0;
        a->neutral_timing = 0;
    }
    else if (p->ack_arm_epoch == a->epoch && (p->status & BP_U_ENABLED))
    {
        a->phase = 2;
        a->ever_armed = 1;
    }
    else if (a->phase == 2)
    {
        a->phase = 0;
        a->require_stop = 1;
        a->neutral_timing = 0;
    }
}
int BPUpperArmStep(BPUpperArm *a, const BPLower *s, int link, uint32_t age, int local_ok)
{
    if (!link)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (s->boot != a->lower_boot)
    {
        a->lower_boot = s->boot;
        a->safe_seen = 0;
        a->enabled = 0;
        a->epoch = 0;
    }
    if (!(s->flags & BP_ENABLE))
    {
        a->enabled = 0;
        a->safe_seen = 1;
        return 0;
    }
    if (!BPRemoteUsable(s, age) || (s->flags & (BP_ESTOP | BP_LOWER_FAULT)) || !local_ok || !s->arm_epoch)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (!a->safe_seen)
        return a->enabled = 0;
    /* 从停止重新使能必须使用新epoch。运行期间也不能无SAFE阶段更换epoch。 */
    if ((!a->enabled && a->epoch && !BPSequenceNew(s->arm_epoch, a->epoch)) ||
        (a->enabled && a->epoch != s->arm_epoch))
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    a->epoch = s->arm_epoch;
    return a->enabled = 1;
}
void BPThermalUpdate(BPThermal *t, const BPLower *s, uint32_t now)
{
    /* 来源a61df64：原实现未拦截空帧(s->boot==0)，断链调用时误清本地记账与source_boot；当前增加入口防御。 */
    if (!t || !s || !s->boot)
        return;
    if (t->initialized)
    {
        float decay = (float)(now - t->last_ms) * s->cooling / 1000.0f;
        t->estimated = t->estimated > decay ? t->estimated - decay : 0;
    }
    if (!t->initialized || s->boot != t->source_boot)
    {
        t->estimated = (float)s->heat;
        t->initialized = 1;
        t->source_boot = s->boot;
        t->heat_seq = s->heat_seq;
    }
    else if (s->heat_seq != t->heat_seq)
    {
        if ((float)s->heat > t->estimated)
            t->estimated = (float)s->heat;
        t->heat_seq = s->heat_seq;
    }
    t->last_ms = now;
}
int BPThermalReserve(BPThermal *t, const BPLower *s, float cost, unsigned count)
{
    float needed = cost * count;
    if (!t->initialized || !count || !(cost > 0) || !(s->ref_valid & BP_REF_HEAT) ||
        !(s->ref_valid & BP_REF_STATE) || !s->heat_limit ||
        t->estimated + needed + 5.0f > (float)s->heat_limit)
        return 0;
    t->estimated += needed;
    return 1;
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "board_protocol.h"
#include <string.h>
static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}
static void put32(uint8_t *p, uint32_t x)
{
    put16(p, (uint16_t)x);
    put16(p + 2, (uint16_t)(x >> 16));
}
static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t get32(const uint8_t *p)
{
    return get16(p) | ((uint32_t)get16(p + 2) << 16);
}
/* 不依赖实现定义的无符号到有符号溢出转换，也不进行未对齐指针解引用。 */
static int16_t signed16(uint16_t v)
{
    return v <= 32767u ? (int16_t)v : (int16_t)(-1 - (int32_t)(65535u - v));
}
static int32_t signed32(uint32_t v)
{
    return v <= 2147483647u ? (int32_t)v : -1 - (int32_t)(UINT32_MAX - v);
}
void BPEncodeLower(uint8_t o[BP_LOWER_SIZE], const BPLower *s)
{
    memset(o, 0, BP_LOWER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->flags;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->remote_seq);
    put16(o + 10, s->remote_age);
    for (unsigned i = 0; i < 5; i++)
        put16(o + 12 + 2 * i, (uint16_t)s->channel[i]);
    o[22] = s->switch_left;
    o[23] = s->switch_right;
    put16(o + 24, (uint16_t)s->mouse_x);
    put16(o + 26, (uint16_t)s->mouse_y);
    put16(o + 28, s->keys);
    o[30] = s->buttons;
    o[31] = s->mode;
    o[32] = s->ref_valid;
    o[33] = s->robot_id;
    put16(o + 34, s->heat);
    put16(o + 36, s->heat_limit);
    put16(o + 38, s->cooling);
    put16(o + 40, s->bullet_speed_cms);
    put16(o + 42, (uint16_t)s->large_yaw_cdeg);
    put32(o + 44, (uint32_t)s->base_wz_mdeg_s);
    o[48] = s->lower_ready;
    o[49] = s->speed_limit_mps;
    put16(o + 50, s->arm_epoch);
    put16(o + 52, s->fire_event);
    o[54] = s->event_kind;
    o[55] = s->event_arg;
    o[56] = s->output_flags;
    o[57] = s->barrel;
    put16(o + 58, s->heat_seq);
}
int BPDecodeLower(BPLower *s, const uint8_t *p, size_t n)
{
    if (!s || !p || n != BP_LOWER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & 0x80u) ||
        (p[31] > 3 || p[31] == 2) || (p[24] || p[25] || p[26] || p[27] || p[28] || p[29] || p[30]) ||
        (p[32] & ~15u) || (p[48] & ~7u) || (p[56] & ~7u) || p[57] != 1 || p[54] > 1 ||
        (p[54] && (!get16(p + 52) || p[55] != 1)))
        return 0;
    memset(s, 0, sizeof(*s));
    s->flags = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->remote_seq = get16(p + 8);
    s->remote_age = get16(p + 10);
    for (unsigned i = 0; i < 5; i++)
    {
        s->channel[i] = signed16(get16(p + 12 + 2 * i));
        if (s->channel[i] < -660 || s->channel[i] > 660)
            return 0;
    }
    s->switch_left = p[22];
    s->switch_right = p[23];
    if ((s->flags & BP_RC_VALID) &&
        (!s->switch_left || s->switch_left > 3 || !s->switch_right || s->switch_right > 3))
        return 0;
    s->mouse_x = signed16(get16(p + 24));
    s->mouse_y = signed16(get16(p + 26));
    s->keys = get16(p + 28);
    s->buttons = p[30];
    s->mode = p[31];
    s->ref_valid = p[32];
    s->robot_id = p[33];
    s->heat = get16(p + 34);
    s->heat_limit = get16(p + 36);
    s->cooling = get16(p + 38);
    s->bullet_speed_cms = get16(p + 40);
    s->large_yaw_cdeg = signed16(get16(p + 42));
    s->base_wz_mdeg_s = signed32(get32(p + 44));
    s->lower_ready = p[48];
    s->speed_limit_mps = p[49];
    s->arm_epoch = get16(p + 50);
    s->fire_event = get16(p + 52);
    s->event_kind = p[54];
    s->event_arg = p[55];
    s->output_flags = p[56];
    s->barrel = p[57];
    s->heat_seq = get16(p + 58);
    return s->large_yaw_cdeg >= -18000 && s->large_yaw_cdeg < 18000;
}
void BPEncodeUpper(uint8_t o[BP_UPPER_SIZE], const BPUpper *s)
{
    memset(o, 0, BP_UPPER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->status;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->echo_lower_seq);
    put16(o + 10, s->ack_arm_epoch);
    put32(o + 12, s->echo_lower_boot);
    put16(o + 16, (uint16_t)s->small_yaw_cdeg);
    put16(o + 18, (uint16_t)s->pitch_cdeg);
    put32(o + 20, (uint32_t)s->large_yaw_request_mdeg_s);
    put16(o + 24, s->fault);
    put16(o + 26, s->vision_age);
    put16(o + 28, s->vision_seq);
    put16(o + 30, s->ack_fire_event);
    put32(o + 32, s->loader_cycles);
    o[36] = s->request_valid;
    o[37] = s->mode;
    o[38] = s->event_result;
}
int BPDecodeUpper(BPUpper *s, const uint8_t *p, size_t n)
{
    if (!s || !p || n != BP_UPPER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & ~63u) || p[36] ||
        get32(p + 20) || (p[37] > 3 || p[37] == 2) || p[38] > 3 || p[39])
        return 0;
    memset(s, 0, sizeof(*s));
    s->status = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->echo_lower_seq = get16(p + 8);
    s->ack_arm_epoch = get16(p + 10);
    s->echo_lower_boot = get32(p + 12);
    s->small_yaw_cdeg = signed16(get16(p + 16));
    s->pitch_cdeg = signed16(get16(p + 18));
    s->fault = get16(p + 24);
    s->vision_age = get16(p + 26);
    s->vision_seq = get16(p + 28);
    s->ack_fire_event = get16(p + 30);
    s->loader_cycles = get32(p + 32);
    s->mode = p[37];
    s->event_result = p[38];
    return 1;
}
uint8_t BPCRC8(const uint8_t *p, size_t n)
{
    uint8_t c = 0;
    while (n--)
    {
        c ^= *p++;
        for (unsigned j = 0; j < 8; j++)
            c = (uint8_t)((c & 128u) ? ((unsigned)c << 1) ^ 0x31u : ((unsigned)c << 1));
    }
    return c;
}
int BPSequenceNew(uint16_t next, uint16_t previous)
{
    uint16_t d = (uint16_t)(next - previous);
    return d && d < 0x8000u;
}
int BPRemoteUsable(const BPLower *s, uint32_t age)
{
    return s && (s->flags & BP_RC_VALID) && age < BP_LINK_TIMEOUT_MS && s->remote_age < BP_RC_TIMEOUT_MS &&
           age < BP_RC_TIMEOUT_MS - s->remote_age;
}
int BPRemoteNeutral(const BPLower *s)
{
    for (unsigned i = 0; i < 4; i++)
        if (s->channel[i] < -30 || s->channel[i] > 30)
            return 0;
    return s->channel[4] >= -100 && s->channel[4] <= 100 && !s->buttons && !s->keys;
}
void BPLowerArmStep(BPLowerArm *a, const BPUpper *p, int link, int rc, int stop, int neutral, uint32_t now)
{
    if (link && p->boot != a->peer_boot)
    {
        if (a->ever_armed)
            a->require_stop = 1;
        a->peer_boot = p->boot;
        a->phase = 0;
        a->neutral_timing = 0;
    }
    if (stop)
    {
        a->stop_seen = 1;
        a->require_stop = 1;
    }
    if (!link || !rc || stop || (link && p->fault))
    {
        if (a->phase || a->ever_armed)
            a->require_stop = 1;
        a->phase = 0;
        a->neutral_timing = 0;
        return;
    }
    if (a->phase == 0)
    {
        if (!neutral || !(p->status & BP_U_SAFE_SEEN) || (a->require_stop && !a->stop_seen))
        {
            a->neutral_timing = 0;
            return;
        }
        if (!a->neutral_timing)
        {
            a->neutral_since = now;
            a->neutral_timing = 1;
        }
        if (now - a->neutral_since >= 200u)
        {
            if (++a->epoch == 0)
                ++a->epoch;
            a->phase = 1;
            a->neutral_timing = 0;
            a->require_stop = 0;
            a->stop_seen = 0;
        }
    }
    else if (a->phase == 1 && !(p->status & BP_U_SAFE_SEEN))
    {
        /* 对端尚未上电/反馈晚到导致拒绝REQUEST时，先重新发布SAFE，避免双方永久等待。 */
        a->phase = 0;
        a->neutral_timing = 0;
    }
    else if (p->ack_arm_epoch == a->epoch && (p->status & BP_U_ENABLED))
    {
        a->phase = 2;
        a->ever_armed = 1;
    }
    else if (a->phase == 2)
    {
        a->phase = 0;
        a->require_stop = 1;
        a->neutral_timing = 0;
    }
}
int BPUpperArmStep(BPUpperArm *a, const BPLower *s, int link, uint32_t age, int local_ok)
{
    if (!link)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (s->boot != a->lower_boot)
    {
        a->lower_boot = s->boot;
        a->safe_seen = 0;
        a->enabled = 0;
        a->epoch = 0;
    }
    if (!(s->flags & BP_ENABLE))
    {
        a->enabled = 0;
        a->safe_seen = 1;
        return 0;
    }
    if (!BPRemoteUsable(s, age) || (s->flags & (BP_ESTOP | BP_LOWER_FAULT)) || !local_ok || !s->arm_epoch)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (!a->safe_seen)
        return a->enabled = 0;
    /* 从停止重新使能必须使用新epoch。运行期间也不能无SAFE阶段更换epoch。 */
    if ((!a->enabled && a->epoch && !BPSequenceNew(s->arm_epoch, a->epoch)) ||
        (a->enabled && a->epoch != s->arm_epoch))
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    a->epoch = s->arm_epoch;
    return a->enabled = 1;
}
void BPThermalUpdate(BPThermal *t, const BPLower *s, uint32_t now)
{
    if (t->initialized)
    {
        float decay = (float)(now - t->last_ms) * s->cooling / 1000.0f;
        t->estimated = t->estimated > decay ? t->estimated - decay : 0;
    }
    if (!t->initialized || s->boot != t->source_boot)
    {
        t->estimated = (float)s->heat;
        t->initialized = 1;
        t->source_boot = s->boot;
        t->heat_seq = s->heat_seq;
    }
    else if (s->heat_seq != t->heat_seq)
    {
        if ((float)s->heat > t->estimated)
            t->estimated = (float)s->heat;
        t->heat_seq = s->heat_seq;
    }
    t->last_ms = now;
}
int BPThermalReserve(BPThermal *t, const BPLower *s, float cost, unsigned count)
{
    float needed = cost * count;
    if (!t->initialized || !count || !(cost > 0) || !(s->ref_valid & BP_REF_HEAT) ||
        !(s->ref_valid & BP_REF_STATE) || !s->heat_limit ||
        t->estimated + needed + 5.0f > (float)s->heat_limit)
        return 0;
    t->estimated += needed;
    return 1;
}
#endif

/* 来源3c0948f：V1编解码保留；V2复位字段保持60/40字节及原分片布局；由本文件上方复位实现替代，仅供对照。 */
#if 0 /* NSE_REZERO_LEGACY_3C0948F */
#include "board_protocol.h"
#include <string.h>
static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}
static void put32(uint8_t *p, uint32_t x)
{
    put16(p, (uint16_t)x);
    put16(p + 2, (uint16_t)(x >> 16));
}
static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t get32(const uint8_t *p)
{
    return get16(p) | ((uint32_t)get16(p + 2) << 16);
}
/* 不依赖实现定义的无符号到有符号溢出转换，也不进行未对齐指针解引用。 */
static int16_t signed16(uint16_t v)
{
    return v <= 32767u ? (int16_t)v : (int16_t)(-1 - (int32_t)(65535u - v));
}
static int32_t signed32(uint32_t v)
{
    return v <= 2147483647u ? (int32_t)v : -1 - (int32_t)(UINT32_MAX - v);
}
void BPEncodeLower(uint8_t o[BP_LOWER_SIZE], const BPLower *s)
{
    memset(o, 0, BP_LOWER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->flags;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->remote_seq);
    put16(o + 10, s->remote_age);
    for (unsigned i = 0; i < 5; i++)
        put16(o + 12 + 2 * i, (uint16_t)s->channel[i]);
    o[22] = s->switch_left;
    o[23] = s->switch_right;
    put16(o + 24, (uint16_t)s->mouse_x);
    put16(o + 26, (uint16_t)s->mouse_y);
    put16(o + 28, s->keys);
    o[30] = s->buttons;
    o[31] = s->mode;
    o[32] = s->ref_valid;
    o[33] = s->robot_id;
    put16(o + 34, s->heat);
    put16(o + 36, s->heat_limit);
    put16(o + 38, s->cooling);
    put16(o + 40, s->bullet_speed_cms);
    put16(o + 42, (uint16_t)s->large_yaw_cdeg);
    put32(o + 44, (uint32_t)s->base_wz_mdeg_s);
    o[48] = s->lower_ready;
    o[49] = s->speed_limit_mps;
    put16(o + 50, s->arm_epoch);
    put16(o + 52, s->fire_event);
    o[54] = s->event_kind;
    o[55] = s->event_arg;
    o[56] = s->output_flags;
    o[57] = s->barrel;
    put16(o + 58, s->heat_seq);
}
int BPDecodeLower(BPLower *s, const uint8_t *p, size_t n)
{
    if (!s || !p || n != BP_LOWER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & 0x80u) ||
        (p[31] > 3 || p[31] == 2) || (p[24] || p[25] || p[26] || p[27] || p[28] || p[29] || p[30]) ||
        (p[32] & ~15u) || (p[48] & ~7u) || (p[56] & ~7u) || p[57] != 1 || p[54] > 1 ||
        (p[54] && (!get16(p + 52) || p[55] != 1)))
        return 0;
    memset(s, 0, sizeof(*s));
    s->flags = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->remote_seq = get16(p + 8);
    s->remote_age = get16(p + 10);
    for (unsigned i = 0; i < 5; i++)
    {
        s->channel[i] = signed16(get16(p + 12 + 2 * i));
        if (s->channel[i] < -660 || s->channel[i] > 660)
            return 0;
    }
    s->switch_left = p[22];
    s->switch_right = p[23];
    if ((s->flags & BP_RC_VALID) &&
        (!s->switch_left || s->switch_left > 3 || !s->switch_right || s->switch_right > 3))
        return 0;
    s->mouse_x = signed16(get16(p + 24));
    s->mouse_y = signed16(get16(p + 26));
    s->keys = get16(p + 28);
    s->buttons = p[30];
    s->mode = p[31];
    s->ref_valid = p[32];
    s->robot_id = p[33];
    s->heat = get16(p + 34);
    s->heat_limit = get16(p + 36);
    s->cooling = get16(p + 38);
    s->bullet_speed_cms = get16(p + 40);
    s->large_yaw_cdeg = signed16(get16(p + 42));
    s->base_wz_mdeg_s = signed32(get32(p + 44));
    s->lower_ready = p[48];
    s->speed_limit_mps = p[49];
    s->arm_epoch = get16(p + 50);
    s->fire_event = get16(p + 52);
    s->event_kind = p[54];
    s->event_arg = p[55];
    s->output_flags = p[56];
    s->barrel = p[57];
    s->heat_seq = get16(p + 58);
    return s->large_yaw_cdeg >= -18000 && s->large_yaw_cdeg < 18000;
}
void BPEncodeUpper(uint8_t o[BP_UPPER_SIZE], const BPUpper *s)
{
    memset(o, 0, BP_UPPER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->status;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->echo_lower_seq);
    put16(o + 10, s->ack_arm_epoch);
    put32(o + 12, s->echo_lower_boot);
    put16(o + 16, (uint16_t)s->small_yaw_cdeg);
    put16(o + 18, (uint16_t)s->pitch_cdeg);
    put32(o + 20, (uint32_t)s->large_yaw_request_mdeg_s);
    put16(o + 24, s->fault);
    put16(o + 26, s->vision_age);
    put16(o + 28, s->vision_seq);
    put16(o + 30, s->ack_fire_event);
    put32(o + 32, s->loader_cycles);
    o[36] = s->request_valid;
    o[37] = s->mode;
    o[38] = s->event_result;
}
int BPDecodeUpper(BPUpper *s, const uint8_t *p, size_t n)
{
    if (!s || !p || n != BP_UPPER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & ~63u) || p[36] ||
        get32(p + 20) || (p[37] > 3 || p[37] == 2) || p[38] > 3 || p[39])
        return 0;
    memset(s, 0, sizeof(*s));
    s->status = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->echo_lower_seq = get16(p + 8);
    s->ack_arm_epoch = get16(p + 10);
    s->echo_lower_boot = get32(p + 12);
    s->small_yaw_cdeg = signed16(get16(p + 16));
    s->pitch_cdeg = signed16(get16(p + 18));
    s->fault = get16(p + 24);
    s->vision_age = get16(p + 26);
    s->vision_seq = get16(p + 28);
    s->ack_fire_event = get16(p + 30);
    s->loader_cycles = get32(p + 32);
    s->mode = p[37];
    s->event_result = p[38];
    return 1;
}
uint8_t BPCRC8(const uint8_t *p, size_t n)
{
    uint8_t c = 0;
    while (n--)
    {
        c ^= *p++;
        for (unsigned j = 0; j < 8; j++)
            c = (uint8_t)((c & 128u) ? ((unsigned)c << 1) ^ 0x31u : ((unsigned)c << 1));
    }
    return c;
}
int BPSequenceNew(uint16_t next, uint16_t previous)
{
    uint16_t d = (uint16_t)(next - previous);
    return d && d < 0x8000u;
}
int BPRemoteUsable(const BPLower *s, uint32_t age)
{
    return s && (s->flags & BP_RC_VALID) && age < BP_LINK_TIMEOUT_MS && s->remote_age < BP_RC_TIMEOUT_MS &&
           age < BP_RC_TIMEOUT_MS - s->remote_age;
}
int BPRemoteNeutral(const BPLower *s)
{
    for (unsigned i = 0; i < 4; i++)
        if (s->channel[i] < -30 || s->channel[i] > 30)
            return 0;
    return s->channel[4] >= -100 && s->channel[4] <= 100 && !s->buttons && !s->keys;
}
void BPLocalArmStep(BPLocalArm *a, int control_ok, int stop, int neutral, uint32_t now)
{
    if (stop)
    {
        a->stop_seen = 1;
        a->require_stop = 1;
    }
    if (!control_ok || stop)
    {
        if (a->enabled)
            a->require_stop = 1;
        a->enabled = 0;
        a->neutral_timing = 0;
        return;
    }
    if (a->enabled)
        return;
    if (!neutral || (a->require_stop && !a->stop_seen))
    {
        a->neutral_timing = 0;
        return;
    }
    if (!a->neutral_timing)
    {
        a->neutral_since = now;
        a->neutral_timing = 1;
    }
    if (now - a->neutral_since >= 200u)
    {
        a->enabled = 1;
        a->require_stop = 0;
        a->stop_seen = 0;
        a->neutral_timing = 0;
    }
}
void BPLowerArmStep(BPLowerArm *a, const BPUpper *p, int link, int rc, int stop, int neutral, uint32_t now)
{
    if (link && p->boot != a->peer_boot)
    {
        if (a->ever_armed)
            a->require_stop = 1;
        a->peer_boot = p->boot;
        a->phase = 0;
        a->neutral_timing = 0;
    }
    if (stop)
    {
        a->stop_seen = 1;
        a->require_stop = 1;
    }
    if (!link || !rc || stop || (link && (p->fault & BP_FAULT_CRITICAL_MASK)))
    {
        if (a->phase || a->ever_armed)
            a->require_stop = 1;
        a->phase = 0;
        a->neutral_timing = 0;
        return;
    }
    if (a->phase == 0)
    {
        if (!neutral || !(p->status & BP_U_SAFE_SEEN) || (a->require_stop && !a->stop_seen))
        {
            a->neutral_timing = 0;
            return;
        }
        if (!a->neutral_timing)
        {
            a->neutral_since = now;
            a->neutral_timing = 1;
        }
        if (now - a->neutral_since >= 200u)
        {
            if (++a->epoch == 0)
                ++a->epoch;
            a->phase = 1;
            a->neutral_timing = 0;
            a->require_stop = 0;
            a->stop_seen = 0;
        }
    }
    else if (a->phase == 1 && !(p->status & BP_U_SAFE_SEEN))
    {
        /* 对端尚未上电/反馈晚到导致拒绝REQUEST时，先重新发布SAFE，避免双方永久等待。 */
        a->phase = 0;
        a->neutral_timing = 0;
    }
    else if (p->ack_arm_epoch == a->epoch && (p->status & BP_U_ENABLED))
    {
        a->phase = 2;
        a->ever_armed = 1;
    }
    else if (a->phase == 2)
    {
        a->phase = 0;
        a->require_stop = 1;
        a->neutral_timing = 0;
    }
}
int BPUpperArmStep(BPUpperArm *a, const BPLower *s, int link, uint32_t age, int local_ok)
{
    if (!link)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (s->boot != a->lower_boot)
    {
        a->lower_boot = s->boot;
        a->safe_seen = 0;
        a->enabled = 0;
        a->epoch = 0;
    }
    if (!(s->flags & BP_ENABLE))
    {
        a->enabled = 0;
        a->safe_seen = 1;
        return 0;
    }
    if (!BPRemoteUsable(s, age) || (s->flags & (BP_ESTOP | BP_LOWER_FAULT)) || !local_ok || !s->arm_epoch)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (!a->safe_seen)
        return a->enabled = 0;
    /* 从停止重新使能必须使用新epoch。运行期间也不能无SAFE阶段更换epoch。 */
    if ((!a->enabled && a->epoch && !BPSequenceNew(s->arm_epoch, a->epoch)) ||
        (a->enabled && a->epoch != s->arm_epoch))
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    a->epoch = s->arm_epoch;
    return a->enabled = 1;
}
void BPThermalUpdate(BPThermal *t, const BPLower *s, uint32_t now)
{
    if (t->initialized)
    {
        float decay = (float)(now - t->last_ms) * s->cooling / 1000.0f;
        t->estimated = t->estimated > decay ? t->estimated - decay : 0;
    }
    if (!t->initialized || s->boot != t->source_boot)
    {
        t->estimated = (float)s->heat;
        t->initialized = 1;
        t->source_boot = s->boot;
        t->heat_seq = s->heat_seq;
    }
    else if (s->heat_seq != t->heat_seq)
    {
        if ((float)s->heat > t->estimated)
            t->estimated = (float)s->heat;
        t->heat_seq = s->heat_seq;
    }
    t->last_ms = now;
}
int BPThermalReserve(BPThermal *t, const BPLower *s, float cost, unsigned count)
{
    float needed = cost * count;
    if (!t->initialized || !count || !(cost > 0) || !(s->ref_valid & BP_REF_HEAT) ||
        !(s->ref_valid & BP_REF_STATE) || !s->heat_limit ||
        t->estimated + needed + 5.0f > (float)s->heat_limit)
        return 0;
    t->estimated += needed;
    return 1;
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "board_protocol.h"
#include <string.h>
static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}
static void put32(uint8_t *p, uint32_t x)
{
    put16(p, (uint16_t)x);
    put16(p + 2, (uint16_t)(x >> 16));
}
static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t get32(const uint8_t *p)
{
    return get16(p) | ((uint32_t)get16(p + 2) << 16);
}
/* 不依赖实现定义的无符号到有符号溢出转换，也不进行未对齐指针解引用。 */
static int16_t signed16(uint16_t v)
{
    return v <= 32767u ? (int16_t)v : (int16_t)(-1 - (int32_t)(65535u - v));
}
static int32_t signed32(uint32_t v)
{
    return v <= 2147483647u ? (int32_t)v : -1 - (int32_t)(UINT32_MAX - v);
}
void BPEncodeLower(uint8_t o[BP_LOWER_SIZE], const BPLower *s)
{
    memset(o, 0, BP_LOWER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->flags;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->remote_seq);
    put16(o + 10, s->remote_age);
    for (unsigned i = 0; i < 5; i++)
        put16(o + 12 + 2 * i, (uint16_t)s->channel[i]);
    o[22] = s->switch_left;
    o[23] = s->switch_right;
    put16(o + 24, (uint16_t)s->mouse_x);
    put16(o + 26, (uint16_t)s->mouse_y);
    put16(o + 28, s->keys);
    o[30] = s->buttons;
    o[31] = s->mode;
    o[32] = s->ref_valid;
    o[33] = s->robot_id;
    put16(o + 34, s->heat);
    put16(o + 36, s->heat_limit);
    put16(o + 38, s->cooling);
    put16(o + 40, s->bullet_speed_cms);
    put16(o + 42, (uint16_t)s->large_yaw_cdeg);
    put32(o + 44, (uint32_t)s->base_wz_mdeg_s);
    o[48] = s->lower_ready;
    o[49] = s->speed_limit_mps;
    put16(o + 50, s->arm_epoch);
    put16(o + 52, s->fire_event);
    o[54] = s->event_kind;
    o[55] = s->event_arg;
    o[56] = s->output_flags;
    o[57] = s->barrel;
    put16(o + 58, s->heat_seq);
}
int BPDecodeLower(BPLower *s, const uint8_t *p, size_t n)
{
    if (!s || !p || n != BP_LOWER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & 0x80u) ||
        (p[31] > 3 || p[31] == 2) || (p[24] || p[25] || p[26] || p[27] || p[28] || p[29] || p[30]) ||
        (p[32] & ~15u) || (p[48] & ~7u) || (p[56] & ~7u) || p[57] != 1 || p[54] > 1 ||
        (p[54] && (!get16(p + 52) || p[55] != 1)))
        return 0;
    memset(s, 0, sizeof(*s));
    s->flags = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->remote_seq = get16(p + 8);
    s->remote_age = get16(p + 10);
    for (unsigned i = 0; i < 5; i++)
    {
        s->channel[i] = signed16(get16(p + 12 + 2 * i));
        if (s->channel[i] < -660 || s->channel[i] > 660)
            return 0;
    }
    s->switch_left = p[22];
    s->switch_right = p[23];
    if ((s->flags & BP_RC_VALID) &&
        (!s->switch_left || s->switch_left > 3 || !s->switch_right || s->switch_right > 3))
        return 0;
    s->mouse_x = signed16(get16(p + 24));
    s->mouse_y = signed16(get16(p + 26));
    s->keys = get16(p + 28);
    s->buttons = p[30];
    s->mode = p[31];
    s->ref_valid = p[32];
    s->robot_id = p[33];
    s->heat = get16(p + 34);
    s->heat_limit = get16(p + 36);
    s->cooling = get16(p + 38);
    s->bullet_speed_cms = get16(p + 40);
    s->large_yaw_cdeg = signed16(get16(p + 42));
    s->base_wz_mdeg_s = signed32(get32(p + 44));
    s->lower_ready = p[48];
    s->speed_limit_mps = p[49];
    s->arm_epoch = get16(p + 50);
    s->fire_event = get16(p + 52);
    s->event_kind = p[54];
    s->event_arg = p[55];
    s->output_flags = p[56];
    s->barrel = p[57];
    s->heat_seq = get16(p + 58);
    return s->large_yaw_cdeg >= -18000 && s->large_yaw_cdeg < 18000;
}
void BPEncodeUpper(uint8_t o[BP_UPPER_SIZE], const BPUpper *s)
{
    memset(o, 0, BP_UPPER_SIZE);
    o[0] = BP_VERSION;
    o[1] = s->status;
    put16(o + 2, s->seq);
    put32(o + 4, s->boot);
    put16(o + 8, s->echo_lower_seq);
    put16(o + 10, s->ack_arm_epoch);
    put32(o + 12, s->echo_lower_boot);
    put16(o + 16, (uint16_t)s->small_yaw_cdeg);
    put16(o + 18, (uint16_t)s->pitch_cdeg);
    put32(o + 20, (uint32_t)s->large_yaw_request_mdeg_s);
    put16(o + 24, s->fault);
    put16(o + 26, s->vision_age);
    put16(o + 28, s->vision_seq);
    put16(o + 30, s->ack_fire_event);
    put32(o + 32, s->loader_cycles);
    o[36] = s->request_valid;
    o[37] = s->mode;
    o[38] = s->event_result;
}
int BPDecodeUpper(BPUpper *s, const uint8_t *p, size_t n)
{
    if (!s || !p || n != BP_UPPER_SIZE || p[0] != BP_VERSION || !get32(p + 4) || (p[1] & ~63u) || p[36] ||
        get32(p + 20) || (p[37] > 3 || p[37] == 2) || p[38] > 3 || p[39])
        return 0;
    memset(s, 0, sizeof(*s));
    s->status = p[1];
    s->seq = get16(p + 2);
    s->boot = get32(p + 4);
    s->echo_lower_seq = get16(p + 8);
    s->ack_arm_epoch = get16(p + 10);
    s->echo_lower_boot = get32(p + 12);
    s->small_yaw_cdeg = signed16(get16(p + 16));
    s->pitch_cdeg = signed16(get16(p + 18));
    s->fault = get16(p + 24);
    s->vision_age = get16(p + 26);
    s->vision_seq = get16(p + 28);
    s->ack_fire_event = get16(p + 30);
    s->loader_cycles = get32(p + 32);
    s->mode = p[37];
    s->event_result = p[38];
    return 1;
}
uint8_t BPCRC8(const uint8_t *p, size_t n)
{
    uint8_t c = 0;
    while (n--)
    {
        c ^= *p++;
        for (unsigned j = 0; j < 8; j++)
            c = (uint8_t)((c & 128u) ? ((unsigned)c << 1) ^ 0x31u : ((unsigned)c << 1));
    }
    return c;
}
int BPSequenceNew(uint16_t next, uint16_t previous)
{
    uint16_t d = (uint16_t)(next - previous);
    return d && d < 0x8000u;
}
int BPRemoteUsable(const BPLower *s, uint32_t age)
{
    return s && (s->flags & BP_RC_VALID) && age < BP_LINK_TIMEOUT_MS && s->remote_age < BP_RC_TIMEOUT_MS &&
           age < BP_RC_TIMEOUT_MS - s->remote_age;
}
int BPRemoteNeutral(const BPLower *s)
{
    for (unsigned i = 0; i < 4; i++)
        if (s->channel[i] < -30 || s->channel[i] > 30)
            return 0;
    return s->channel[4] >= -100 && s->channel[4] <= 100 && !s->buttons && !s->keys;
}
void BPLowerArmStep(BPLowerArm *a, const BPUpper *p, int link, int rc, int stop, int neutral, uint32_t now)
{
    if (link && p->boot != a->peer_boot)
    {
        if (a->ever_armed)
            a->require_stop = 1;
        a->peer_boot = p->boot;
        a->phase = 0;
        a->neutral_timing = 0;
    }
    if (stop)
    {
        a->stop_seen = 1;
        a->require_stop = 1;
    }
    if (!link || !rc || stop || (link && p->fault))
    {
        if (a->phase || a->ever_armed)
            a->require_stop = 1;
        a->phase = 0;
        a->neutral_timing = 0;
        return;
    }
    if (a->phase == 0)
    {
        if (!neutral || !(p->status & BP_U_SAFE_SEEN) || (a->require_stop && !a->stop_seen))
        {
            a->neutral_timing = 0;
            return;
        }
        if (!a->neutral_timing)
        {
            a->neutral_since = now;
            a->neutral_timing = 1;
        }
        if (now - a->neutral_since >= 200u)
        {
            if (++a->epoch == 0)
                ++a->epoch;
            a->phase = 1;
            a->neutral_timing = 0;
            a->require_stop = 0;
            a->stop_seen = 0;
        }
    }
    else if (a->phase == 1 && !(p->status & BP_U_SAFE_SEEN))
    {
        /* 对端尚未上电/反馈晚到导致拒绝REQUEST时，先重新发布SAFE，避免双方永久等待。 */
        a->phase = 0;
        a->neutral_timing = 0;
    }
    else if (p->ack_arm_epoch == a->epoch && (p->status & BP_U_ENABLED))
    {
        a->phase = 2;
        a->ever_armed = 1;
    }
    else if (a->phase == 2)
    {
        a->phase = 0;
        a->require_stop = 1;
        a->neutral_timing = 0;
    }
}
int BPUpperArmStep(BPUpperArm *a, const BPLower *s, int link, uint32_t age, int local_ok)
{
    if (!link)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (s->boot != a->lower_boot)
    {
        a->lower_boot = s->boot;
        a->safe_seen = 0;
        a->enabled = 0;
        a->epoch = 0;
    }
    if (!(s->flags & BP_ENABLE))
    {
        a->enabled = 0;
        a->safe_seen = 1;
        return 0;
    }
    if (!BPRemoteUsable(s, age) || (s->flags & (BP_ESTOP | BP_LOWER_FAULT)) || !local_ok || !s->arm_epoch)
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    if (!a->safe_seen)
        return a->enabled = 0;
    /* 从停止重新使能必须使用新epoch。运行期间也不能无SAFE阶段更换epoch。 */
    if ((!a->enabled && a->epoch && !BPSequenceNew(s->arm_epoch, a->epoch)) ||
        (a->enabled && a->epoch != s->arm_epoch))
    {
        a->enabled = 0;
        a->safe_seen = 0;
        return 0;
    }
    a->epoch = s->arm_epoch;
    return a->enabled = 1;
}
void BPThermalUpdate(BPThermal *t, const BPLower *s, uint32_t now)
{
    if (t->initialized)
    {
        float decay = (float)(now - t->last_ms) * s->cooling / 1000.0f;
        t->estimated = t->estimated > decay ? t->estimated - decay : 0;
    }
    if (!t->initialized || s->boot != t->source_boot)
    {
        t->estimated = (float)s->heat;
        t->initialized = 1;
        t->source_boot = s->boot;
        t->heat_seq = s->heat_seq;
    }
    else if (s->heat_seq != t->heat_seq)
    {
        if ((float)s->heat > t->estimated)
            t->estimated = (float)s->heat;
        t->heat_seq = s->heat_seq;
    }
    t->last_ms = now;
}
int BPThermalReserve(BPThermal *t, const BPLower *s, float cost, unsigned count)
{
    float needed = cost * count;
    if (!t->initialized || !count || !(cost > 0) || !(s->ref_valid & BP_REF_HEAT) ||
        !(s->ref_valid & BP_REF_STATE) || !s->heat_limit ||
        t->estimated + needed + 5.0f > (float)s->heat_limit)
        return 0;
    t->estimated += needed;
    return 1;
}
#endif

#endif
