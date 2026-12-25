#ifndef NSE_BOARD_PROTOCOL_H
#define NSE_BOARD_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#include "rezero_control.h"

/* 线上协议只有显式的小端整数；这里的自然对齐结构是应用快照，严禁直接 memcpy 上 CAN。
 * V2 下行60B、上行40B，外层保留 s/length/payload/CRC8/e，共64B/44B。
 * ID表示方向：0x311下板→上板；0x312上板→下板。物理CAN2每帧最多8B。 */
/* V1来源3c0948f：#define BP_VERSION 1u。V2明确将原键鼠保留区用于复位事务，两板须同时更新。 */
#define BP_VERSION 2u
#define BP_LOWER_SIZE 60u
#define BP_UPPER_SIZE 40u
#define BP_MAX_PAYLOAD 60u
#define BP_LINK_TIMEOUT_MS 50u
#define BP_RC_TIMEOUT_MS 100u
#define BP_FRAGMENT_TIMEOUT_MS 20u
#define BP_PERIOD_MS 10u
#define BP_RC_VALID 0x01u
#define BP_ESTOP 0x02u
#define BP_ENABLE 0x04u
#define BP_FIRE_PERMIT 0x08u
#define BP_LOWER_FAULT 0x10u
#define BP_FOCUS_UPPER 0x20u
#define BP_SYNCED 0x40u
#define BP_REF_STATE 0x01u
#define BP_REF_HEAT 0x02u
#define BP_REF_SPEED 0x04u
#define BP_REF_SPEED_LIMIT 0x08u
#define BP_OUTPUT_CHASSIS 0x01u
#define BP_OUTPUT_GIMBAL 0x02u
#define BP_OUTPUT_SHOOTER 0x04u
/* 线上fault沿用16bit；仅SHOOTER不撤销云台授权，未知位一律保守禁止。 */
#define BP_FAULT_GIMBAL 0x0001u
#define BP_FAULT_SHOOTER 0x0002u
#define BP_FAULT_CRITICAL_MASK ((uint16_t)~BP_FAULT_SHOOTER)
#define BP_U_HEALTHY 0x01u
#define BP_U_HOMED 0x02u
#define BP_U_ENABLED 0x04u
#define BP_U_STOP 0x08u
#define BP_U_VISION 0x10u
#define BP_U_SAFE_SEEN 0x20u
#define BP_U_VISION_TARGET 0x40u /* 自瞄模式且视觉控制有效、正跟踪有效目标；区别于无目标扫描。 */
#define BP_U_STATUS_MASK 0x7Fu
#define BP_MODE_STOP 0u
#define BP_MODE_MANUAL 1u
#define BP_MODE_RESERVED 2u /* 原键鼠模式取消；收包时明确拒收。 */
#define BP_MODE_VISION 3u

typedef struct
{
    uint32_t reset_id;
    uint8_t reset_phase;
    uint8_t flags;
    uint16_t seq;
    uint32_t boot;
    uint16_t remote_seq, remote_age;
    int16_t channel[5]; /* 左横、左纵、右横、右纵、拨轮；对应原RC字段，不交换通道。 */
    uint8_t switch_left, switch_right;
    /* V2线帧24..27 reset_id，28 reset_phase，29..30保留0；以下旧键鼠字段仅留源码兼容，禁止发送。 */
    int16_t mouse_x, mouse_y;
    uint16_t keys;
    uint8_t buttons, mode, ref_valid, robot_id;
    uint16_t heat, heat_limit, cooling, bullet_speed_cms;
    int16_t large_yaw_cdeg;
    int32_t base_wz_mdeg_s;
    uint8_t lower_ready, speed_limit_mps;
    uint16_t arm_epoch, fire_event;
    uint8_t event_kind, event_arg;
    uint8_t output_flags, barrel; /* 新增56/57：裁判输出允许位与枪管；目前固定17mm-1。 */
    uint16_t heat_seq;            /* 新增58..59：仅真实0x0202更新；重发CAN不能刷新热量样本。 */
} BPLower;

typedef struct
{
    uint32_t reset_id;
    uint8_t reset_phase;
    uint8_t status;
    uint16_t seq;
    uint32_t boot;
    uint16_t echo_lower_seq, ack_arm_epoch;
    uint32_t echo_lower_boot;
    int16_t small_yaw_cdeg, pitch_cdeg;
    int32_t large_yaw_request_mdeg_s; /* 第一版不接受跨板大Yaw请求，必须为0。 */
    uint16_t fault, vision_age, vision_seq, ack_fire_event;
    uint32_t loader_cycles;
    uint8_t request_valid, mode, event_result;
} BPUpper;

void BPEncodeLower(uint8_t out[BP_LOWER_SIZE], const BPLower *s);
int BPDecodeLower(BPLower *s, const uint8_t *in, size_t length);
void BPEncodeUpper(uint8_t out[BP_UPPER_SIZE], const BPUpper *s);
int BPDecodeUpper(BPUpper *s, const uint8_t *in, size_t length);
uint8_t BPCRC8(const uint8_t *data, size_t length);
int BPSequenceNew(uint16_t next, uint16_t previous);
int BPRemoteUsable(const BPLower *s, uint32_t receive_age);
int BPRemoteNeutral(const BPLower *s);

/* 下板本地授权与上板握手独立，不因上板失联/故障/未归中而停止底盘和大Yaw。
 * 首次启动回中200ms；本地输入/总线故障后仍须左上停止，再回工作档且回中200ms。 */
typedef struct
{
    uint32_t neutral_since;
    uint8_t enabled, require_stop, stop_seen, neutral_timing;
} BPLocalArm;
void BPLocalArmStep(BPLocalArm *a, int control_ok, int stop, int neutral, uint32_t now);

/* 恢复联锁与STM32无关，可用真实实现做主机故障注入测试。
 * 来源eafd2b0：原整车握手现仅负责上板授权，不能用phase门控下板本地运动。
 * 首次启动可在200ms中位后使能；运行后的故障必须先左上档停止，再回工作档且摇杆/拨轮回中，不能自动续跑。 */
typedef struct
{
    uint32_t peer_boot, neutral_since;
    uint16_t epoch;
    uint8_t phase, ever_armed, require_stop, stop_seen, neutral_timing;
} BPLowerArm;
typedef struct
{
    uint32_t lower_boot;
    uint16_t epoch;
    uint8_t safe_seen, enabled;
} BPUpperArm;
void BPLowerArmStep(BPLowerArm *a, const BPUpper *peer, int link_ok, int rc_ok, int estop, int neutral,
                    uint32_t now);
int BPUpperArmStep(BPUpperArm *a, const BPLower *in, int link_ok, uint32_t receive_age, int local_ok);

/* 热预算只在上板记账。即使同一裁判样本被CAN重发，也不能抹掉本地已预留的热量。 */
typedef struct
{
    float estimated;
    uint32_t last_ms;
    uint16_t heat_seq;
    uint32_t source_boot;
    uint8_t initialized;
} BPThermal;
void BPThermalUpdate(BPThermal *t, const BPLower *s, uint32_t now);
int BPThermalReserve(BPThermal *t, const BPLower *s, float cost, unsigned count);
#endif

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#ifndef NSE_BOARD_PROTOCOL_H
#define NSE_BOARD_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>

/* 线上协议只有显式的小端整数；这里的自然对齐结构是应用快照，严禁直接 memcpy 上 CAN。
 * V1 下行60B、上行40B，外层保留 s/length/payload/CRC8/e，共64B/44B。
 * ID表示方向：0x311下板→上板；0x312上板→下板。物理CAN2每帧最多8B。 */
#define BP_VERSION 1u
#define BP_LOWER_SIZE 60u
#define BP_UPPER_SIZE 40u
#define BP_MAX_PAYLOAD 60u
#define BP_LINK_TIMEOUT_MS 50u
#define BP_RC_TIMEOUT_MS 100u
#define BP_FRAGMENT_TIMEOUT_MS 20u
#define BP_PERIOD_MS 10u
#define BP_RC_VALID 0x01u
#define BP_ESTOP 0x02u
#define BP_ENABLE 0x04u
#define BP_FIRE_PERMIT 0x08u
#define BP_LOWER_FAULT 0x10u
#define BP_FOCUS_UPPER 0x20u
#define BP_SYNCED 0x40u
#define BP_REF_STATE 0x01u
#define BP_REF_HEAT 0x02u
#define BP_REF_SPEED 0x04u
#define BP_REF_SPEED_LIMIT 0x08u
#define BP_OUTPUT_CHASSIS 0x01u
#define BP_OUTPUT_GIMBAL 0x02u
#define BP_OUTPUT_SHOOTER 0x04u
#define BP_U_HEALTHY 0x01u
#define BP_U_HOMED 0x02u
#define BP_U_ENABLED 0x04u
#define BP_U_STOP 0x08u
#define BP_U_VISION 0x10u
#define BP_U_SAFE_SEEN 0x20u
#define BP_MODE_STOP 0u
#define BP_MODE_MANUAL 1u
#define BP_MODE_RESERVED 2u /* 原键鼠模式取消；收包时明确拒收。 */
#define BP_MODE_VISION 3u

typedef struct
{
    uint8_t flags;
    uint16_t seq;
    uint32_t boot;
    uint16_t remote_seq, remote_age;
    int16_t channel[5]; /* 左横、左纵、右横、右纵、拨轮；对应原RC字段，不交换通道。 */
    uint8_t switch_left, switch_right;
    /* 24..30为兼容草案保留字段，本版必须全0，不实现键鼠模式。 */
    int16_t mouse_x, mouse_y;
    uint16_t keys;
    uint8_t buttons, mode, ref_valid, robot_id;
    uint16_t heat, heat_limit, cooling, bullet_speed_cms;
    int16_t large_yaw_cdeg;
    int32_t base_wz_mdeg_s;
    uint8_t lower_ready, speed_limit_mps;
    uint16_t arm_epoch, fire_event;
    uint8_t event_kind, event_arg;
    uint8_t output_flags, barrel; /* 新增56/57：裁判输出允许位与枪管；目前固定17mm-1。 */
    uint16_t heat_seq;            /* 新增58..59：仅真实0x0202更新；重发CAN不能刷新热量样本。 */
} BPLower;

typedef struct
{
    uint8_t status;
    uint16_t seq;
    uint32_t boot;
    uint16_t echo_lower_seq, ack_arm_epoch;
    uint32_t echo_lower_boot;
    int16_t small_yaw_cdeg, pitch_cdeg;
    int32_t large_yaw_request_mdeg_s; /* 第一版不接受跨板大Yaw请求，必须为0。 */
    uint16_t fault, vision_age, vision_seq, ack_fire_event;
    uint32_t loader_cycles;
    uint8_t request_valid, mode, event_result;
} BPUpper;

void BPEncodeLower(uint8_t out[BP_LOWER_SIZE], const BPLower *s);
int BPDecodeLower(BPLower *s, const uint8_t *in, size_t length);
void BPEncodeUpper(uint8_t out[BP_UPPER_SIZE], const BPUpper *s);
int BPDecodeUpper(BPUpper *s, const uint8_t *in, size_t length);
uint8_t BPCRC8(const uint8_t *data, size_t length);
int BPSequenceNew(uint16_t next, uint16_t previous);
int BPRemoteUsable(const BPLower *s, uint32_t receive_age);
int BPRemoteNeutral(const BPLower *s);

/* 恢复联锁与STM32无关，可用真实实现做主机故障注入测试。
 * 首次启动可在200ms中位后使能；运行后的故障必须先左上档停止，再回工作档且摇杆/拨轮回中，不能自动续跑。 */
typedef struct
{
    uint32_t peer_boot, neutral_since;
    uint16_t epoch;
    uint8_t phase, ever_armed, require_stop, stop_seen, neutral_timing;
} BPLowerArm;
typedef struct
{
    uint32_t lower_boot;
    uint16_t epoch;
    uint8_t safe_seen, enabled;
} BPUpperArm;
void BPLowerArmStep(BPLowerArm *a, const BPUpper *peer, int link_ok, int rc_ok, int estop, int neutral,
                    uint32_t now);
int BPUpperArmStep(BPUpperArm *a, const BPLower *in, int link_ok, uint32_t receive_age, int local_ok);

/* 热预算只在上板记账。即使同一裁判样本被CAN重发，也不能抹掉本地已预留的热量。 */
typedef struct
{
    float estimated;
    uint32_t last_ms;
    uint16_t heat_seq;
    uint32_t source_boot;
    uint8_t initialized;
} BPThermal;
void BPThermalUpdate(BPThermal *t, const BPLower *s, uint32_t now);
int BPThermalReserve(BPThermal *t, const BPLower *s, float cost, unsigned count);
#endif
#endif
