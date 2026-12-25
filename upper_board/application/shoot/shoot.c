#include "runtime_support.h"
#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "motor_task.h"
#include "gimbal.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "bsp_jscope.h"
#include "general_def.h"
#include "nse_board_config.h"
#include "bsp_log.h"
#include <math.h>

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static uint32_t active_since, completed_cycles, last_boot;
static uint16_t last_token;
/* 来源9567be1原active/fault共存；a61df64取消超时锁存，现恢复为可自恢复的10秒卡弹超时中止保护。 */
#define NSE_SHOOT_STALL_TIMEOUT_MS 10000u
static uint8_t active;
static uint8_t stall_fault;
static float loader_target;
static uint8_t active_count;
static float loader_position_speed_limit;
/* 连发沿参考工程走速度环；单发仍沿用上方/下方原位置状态。 */
static uint8_t burst_active;
static uint32_t burst_progress_since;

void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config =
            {
                .can_handle = &hcan1,
            },
        .controller_param_init_config =
            {
                .speed_PID =
                    {
                        .Kp = 20, // 20
                        .Ki = 1,  // 1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 10000,
                        .MaxOut = 15000,
                    },
                .current_PID =
                    {
                        .Kp = 0.7, // 0.7
                        .Ki = 0.1, // 0.1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 10000,
                        .MaxOut = 15000,
                    },
            },
        .controller_setting_init_config =
            {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,

                .outer_loop_type = SPEED_LOOP,
                .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
            },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 1, friction_l = DJIMotorInit(&friction_config);
    NSECheckTask(friction_l);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);
    NSECheckTask(friction_r);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config =
            {
                .can_handle = &hcan1,
                .tx_id = 3, // C610/C620共用ID空间，不能与右摩擦轮ID 2重复；电调硬件ID也需设为3
            },
        .controller_param_init_config =
            {
                .angle_PID =
                    {
                        // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                        .Kp = 10, // 10
                        .Ki = 0,
                        .Kd = 0,
                        /* 来源acac6b4：原200deg/s在启用位置环后将拨盘严重限速。
                         * 用户要求七槽拨盘放开速度，当前上限见#else及robot_def.h。 */
#if 0 /* NSE_LOADER_SLOW_POSITION_LIMIT_ACAC6B4 */
                        .MaxOut = 200,
#else
                        .MaxOut = LOADER_POSITION_MAX_SPEED_APS,
#endif
                    },
                .speed_PID =
                    {
                        .Kp = 10, // 10
                        .Ki = 1,  // 1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 5000,
                        /* 来源de07f12：旧 .MaxOut = 5000（50%）；按用户要求停用。
                         * C610手册第8页：±10000对应±10A，当前电流参考上限为70%。 */
                        .MaxOut = 7000,
                    },
                .current_PID =
                    {
                        .Kp = 0.7, // 0.7
                        .Ki = 0.1, // 0.1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 5000,
                        /* 来源de07f12：旧 .MaxOut = 5000（50%）；当前实现为下行7000。
                         * 同时约束软件电流环及驱动最终CAN命令：±7000，即±7A（70%）。 */
                        .MaxOut = 7000,
                    },
            },
        .controller_setting_init_config =
            {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
                .close_loop_type = ANGLE_LOOP | CURRENT_LOOP | SPEED_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_REVERSE, // 注意方向设置为拨盘的拨出的击发方向
            },
        .motor_type = M2006 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);
    NSECheckTask(loader);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    NSECheckTask(shoot_pub);
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    NSECheckTask(shoot_sub);
#if GIMBAL_JSCOPE_AXIS == GIMBAL_JSCOPE_LOADER
    /* GimbalInit先清空回调，拨盘实例在此处完成初始化后再注册。 */
    MotorTaskSetJScopeMotor(NULL);
    MotorTaskSetJScopeCallback(ShootJScopeSendLoader);
#endif
}

/* 机器人发射机构控制核心任务 */

/* 每个摩擦轮只由自身反馈决定是否可输出，拨盘离线不再联停摩擦轮。 */
static uint8_t ShootMotorOnline(DJIMotorInstance *motor)
{
    return motor && motor->feed_cnt && DaemonIsOnline(motor->daemon);
}

uint8_t ShootFeedbackOnline(void)
{
    return ShootMotorOnline(friction_l) && ShootMotorOnline(friction_r) && ShootMotorOnline(loader);
}

static void FrictionControl(DJIMotorInstance *motor)
{
    if (shoot_cmd_recv.friction_mode == FRICTION_ON && ShootMotorOnline(motor))
    {
        DJIMotorEnable(motor);
        DJIMotorSetRef(motor, NSE_FRICTION_SPEED_APS);
    }
    else
        DJIMotorStop(motor);
}
uint8_t ShootCanAccept(void)
{
    /* 来源2026-12-01工作区临时诊断：原在#if 0中旁路左右摩擦轮达速检查，仅用于排障验证。
     * 停用原因：未达速或摩擦轮堵转时强推弹丸会导致严重卡弹与机构损坏；当前恢复达速门槛并增加!stall_fault约束。 */
#if 0 /* NSE_DIAG_BYPASS_FRICTION_READY_20261201_LEGACY：临时诊断旁路留存，停用 */
    return NSE_FRICTION_SPEED_APS > 0 && !active && ShootFeedbackOnline();
#else
    float tolerance = fabsf(NSE_FRICTION_SPEED_APS) * 0.05f + 50.0f;
    if (!ShootFeedbackOnline() || stall_fault)
        return 0;
    float left = friction_l->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                     ? -NSE_FRICTION_SPEED_APS
                     : NSE_FRICTION_SPEED_APS;
    float right = friction_r->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                      ? -NSE_FRICTION_SPEED_APS
                      : NSE_FRICTION_SPEED_APS;
    return NSE_FRICTION_SPEED_APS > 0 && !active &&
           fabsf(friction_l->measure.speed_aps - left) < tolerance &&
           fabsf(friction_r->measure.speed_aps - right) < tolerance;
#endif
}
uint16_t ShootFault(void)
{
    /* 来源a61df64：原实现恒返回0，卡弹时无保护且上层不可见；当前返回非永久锁存的卡弹保护标志，
     * 收到LOAD_STOP/SHOOT_OFF/FRICTION_OFF/禁火/会话切换后自动清零恢复。 */
    return stall_fault;
}
uint32_t ShootCompletedCycles(void)
{
    return completed_cycles;
}

/*
 * 拨盘 J-Scope 采样，必须在 DJIMotorControl() 后调用。
 * 0 速度目标(deg/s)，1 速度反馈(deg/s)，2 位置反馈(deg)，
 * 3 速度PID输出，4 限幅前最终输出，5 限幅后CAN命令，6 电流反馈，
 * 7 load_mode，8 shoot_mode，9 fire_authorized，10 shoot_rate(发/s)。
 * 这组通道只用于观测，不改变拨盘控制条件；fire_count、令牌和遥控
 * 原始拨轮值继续通过 RTT 的 [SHOOT_BLOCK]/[LOAD_CMD] 查看。
 */
void ShootJScopeSendLoader(void)
{
    if (loader == NULL)
        return;

    float sample[11];
    sample[0] = loader->trace.signal[2];
    sample[1] = loader->trace.signal[3];
    sample[2] = loader->measure.total_angle;
    sample[3] = loader->trace.signal[7];
    sample[4] = loader->trace.signal[8];
    sample[5] = loader->trace.signal[9];
    sample[6] = (float)loader->measure.real_current;
    sample[7] = (float)shoot_cmd_recv.load_mode;
    sample[8] = (float)shoot_cmd_recv.shoot_mode;
    sample[9] = (float)shoot_cmd_recv.fire_authorized;
    sample[10] = isfinite(shoot_cmd_recv.shoot_rate) ? shoot_cmd_recv.shoot_rate : 0.0f;
    JScopeSendSample(loader->trace.timestamp_us, sample);
}

/* 三发限速只作用于本次位置动作；停止、换模式和完成均恢复原值。 */
static void LoaderPositionFinish(void)
{
    if (active_count == 3u)
        loader->motor_controller.angle_PID.MaxOut = loader_position_speed_limit;
    active_count = 0u;
    active = 0u;
}

void ShootTask(void)
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    /* 2026-11-28新增只读RTT诊断：500ms一条；窗口内短暂掉线也保留位记录。
     * online/lost位：1=左摩擦轮，2=右摩擦轮，4=拨盘。下方原启停判定保持不变。 */
#if !DISABLE_LOG_SYSTEM
    static uint32_t last_log_ms;
    static uint8_t lost_since_log;
    uint32_t log_now = HAL_GetTick();
    uint8_t left_online = ShootMotorOnline(friction_l);
    uint8_t right_online = ShootMotorOnline(friction_r);
    uint8_t loader_online = ShootMotorOnline(loader);
    uint8_t online = (uint8_t)(left_online ? 1u : 0u) |
                     (uint8_t)(right_online ? 2u : 0u) |
                     (uint8_t)(loader_online ? 4u : 0u);
    float friction_tolerance = fabsf(NSE_FRICTION_SPEED_APS) * 0.05f + 50.0f;
    uint8_t left_ready = left_online &&
                         fabsf(friction_l->measure.speed_aps -
                               (friction_l->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                                    ? -NSE_FRICTION_SPEED_APS : NSE_FRICTION_SPEED_APS)) < friction_tolerance;
    uint8_t right_ready = right_online &&
                          fabsf(friction_r->measure.speed_aps -
                                (friction_r->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                                     ? -NSE_FRICTION_SPEED_APS : NSE_FRICTION_SPEED_APS)) < friction_tolerance;
    /* stop_bits是当前ShootTask本轮会停拨盘或不给拨盘目标的原因快照。
     * 1 cmd_off, 2 auth_off, 4 friction_off, 8 feedback_off,
     * 16 loader_off, 32/64摩擦轮反馈离线, 128 load_stop, 256无新令牌,
     * 512摩擦轮未达速, 1024连发窗口结束/未激活, 2048 source_boot变化。 */
    uint16_t stop_bits = 0u;
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF) stop_bits |= 1u;
    if (!shoot_cmd_recv.fire_authorized) stop_bits |= 2u;
    if (shoot_cmd_recv.friction_mode != FRICTION_ON) stop_bits |= 4u;
    if (!left_online || !right_online || !loader_online) stop_bits |= 8u;
    if (!loader_online) stop_bits |= 16u;
    if (!left_online) stop_bits |= 32u;
    if (!right_online) stop_bits |= 64u;
    if (shoot_cmd_recv.load_mode == LOAD_STOP) stop_bits |= 128u;
    if (!shoot_cmd_recv.fire_count) stop_bits |= 256u;
    if (!left_ready || !right_ready) stop_bits |= 512u;
    if (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE && !burst_active) stop_bits |= 1024u;
    if (last_boot != shoot_cmd_recv.source_boot) stop_bits |= 2048u;
    lost_since_log |= (uint8_t)(7u & ~online);
    if (log_now - last_log_ms >= 500u)
    {
        last_log_ms = log_now;
        LOGINFO("[SHOOT] t=%u on=%u fric=%u load=%u auth=%u online=%u lost=%u fault=%u active=%u burst=%u token=%u count=%u",
                (unsigned int)log_now, (unsigned int)shoot_cmd_recv.shoot_mode,
                (unsigned int)shoot_cmd_recv.friction_mode, (unsigned int)shoot_cmd_recv.load_mode,
                (unsigned int)shoot_cmd_recv.fire_authorized, (unsigned int)online,
                (unsigned int)lost_since_log, (unsigned int)ShootFault(), (unsigned int)active,
                (unsigned int)burst_active, (unsigned int)shoot_cmd_recv.fire_id,
                (unsigned int)shoot_cmd_recv.fire_count);
        /* 位于 ShootTask 控制更新前，ref 和电机环量可能是上一轮数据。
         * cmd/iref 为电机环计算值，不等同于物理转矩；用于区分软件撤销输出
         * 与“已有控制命令但电机不转”。 */
        LOGINFO("[FRICTION] t=%u mode=%u Lref=%d Lspd=%d Liref=%d Lcmd=%d Lcur=%d Lecd=%u Lstop=%u Lfeed=%u Rref=%d Rspd=%d Riref=%d Rcmd=%d Rcur=%d Recd=%u Rstop=%u Rfeed=%u",
                (unsigned int)log_now, (unsigned int)shoot_cmd_recv.friction_mode,
                isfinite(friction_l->motor_controller.pid_ref) ? (int)friction_l->motor_controller.pid_ref : 0,
                isfinite(friction_l->measure.speed_aps) ? (int)friction_l->measure.speed_aps : 0,
                isfinite(friction_l->motor_controller.speed_PID.Output) ? (int)friction_l->motor_controller.speed_PID.Output : 0,
                isfinite(friction_l->output_command) ? (int)friction_l->output_command : 0,
                (int)friction_l->measure.real_current, (unsigned int)friction_l->measure.ecd,
                (unsigned int)(friction_l->stop_flag == MOTOR_STOP), (unsigned int)friction_l->feed_cnt,
                isfinite(friction_r->motor_controller.pid_ref) ? (int)friction_r->motor_controller.pid_ref : 0,
                isfinite(friction_r->measure.speed_aps) ? (int)friction_r->measure.speed_aps : 0,
                isfinite(friction_r->motor_controller.speed_PID.Output) ? (int)friction_r->motor_controller.speed_PID.Output : 0,
                isfinite(friction_r->output_command) ? (int)friction_r->output_command : 0,
                (int)friction_r->measure.real_current, (unsigned int)friction_r->measure.ecd,
                (unsigned int)(friction_r->stop_flag == MOTOR_STOP), (unsigned int)friction_r->feed_cnt);
        /* 此处位于本轮控制前：ref为上轮逻辑目标，cmd为最近电机环计算值，
         * 不代表CAN已成功送达。速度单位deg/s；cur/cmd均为电调原始码值。
         * 拨盘反向配置下，正ref对应负反馈速度。只读观察，不改变控制。 */
        LOGINFO("[LOADER] t=%u accept=%u ref=%d spd=%d cmd=%d cur=%d ecd=%u feed=%u cycles=%u",
                (unsigned int)log_now, (unsigned int)ShootCanAccept(),
                isfinite(loader->motor_controller.pid_ref) ? (int)loader->motor_controller.pid_ref : 0,
                isfinite(loader->measure.speed_aps) ? (int)loader->measure.speed_aps : 0,
                isfinite(loader->output_command) ? (int)loader->output_command : 0,
                (int)loader->measure.real_current, (unsigned int)loader->measure.ecd,
                (unsigned int)loader->feed_cnt, (unsigned int)completed_cycles);
        LOGINFO("[SHOOT_BLOCK] t=%u bits=%u cmd=%u auth=%u fric=%u load=%u online=%u L=%u R=%u D=%u ready=%u/%u accept=%u active=%u burst=%u token=%u/%u count=%u rate=%d bootchg=%u motor_stop=%u",
                (unsigned int)log_now, (unsigned int)stop_bits,
                (unsigned int)shoot_cmd_recv.shoot_mode, (unsigned int)shoot_cmd_recv.fire_authorized,
                (unsigned int)shoot_cmd_recv.friction_mode, (unsigned int)shoot_cmd_recv.load_mode,
                (unsigned int)online, (unsigned int)left_online, (unsigned int)right_online,
                (unsigned int)loader_online, (unsigned int)left_ready, (unsigned int)right_ready,
                (unsigned int)ShootCanAccept(), (unsigned int)active, (unsigned int)burst_active,
                (unsigned int)shoot_cmd_recv.fire_id, (unsigned int)last_token,
                (unsigned int)shoot_cmd_recv.fire_count,
                isfinite(shoot_cmd_recv.shoot_rate) ? (int)(shoot_cmd_recv.shoot_rate * 100.0f) : 0,
                (unsigned int)(last_boot != shoot_cmd_recv.source_boot),
                (unsigned int)(loader->stop_flag == MOTOR_STOP));
        lost_since_log = 0;
    }
#endif
    /* 摩擦轮独立预转许可来自CMD最终friction_mode；总急停/失联令其为OFF。
     * shoot_mode/fire_authorized/拨盘离线只撤销拨弹，不连带关闭在线摩擦轮。 */
    FrictionControl(friction_l);
    FrictionControl(friction_r);
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF || !shoot_cmd_recv.fire_authorized ||
        shoot_cmd_recv.friction_mode != FRICTION_ON || !ShootFeedbackOnline())
    {
        DJIMotorStop(loader);
        LoaderPositionFinish();
        burst_active = 0;
        stall_fault = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    DJIMotorEnable(loader);
    /* 人工停止/mode=0/视觉超时仍立即中断；有效mode=1由CMD保持LOAD_3_BULLET。 */
    if (shoot_cmd_recv.load_mode == LOAD_STOP || shoot_cmd_recv.friction_mode != FRICTION_ON)
    {
        LoaderPositionFinish();
        burst_active = 0;
        stall_fault = 0;
        last_token = shoot_cmd_recv.fire_id;
    }

    if (last_boot != shoot_cmd_recv.source_boot)
    {
        LoaderPositionFinish();
        burst_active = 0;
        stall_fault = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
    }
    if (stall_fault)
    {
        LoaderPositionFinish();
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0.0f);
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    if (active_count == 3u && shoot_cmd_recv.load_mode != LOAD_3_BULLET)
        LoaderPositionFinish();
    /* 来源2183549的连发与单发共用下方位置目标，旧实现保留于文件末
     * NSE_STABILITY_LEGACY_E563B96。现仅连发改用YueLu/basic_framework速度公式。
     * 每个已预留热量的新token最多放行一个射频周期；续发无需等待位置到位。 */
    if (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE)
    {
        LoaderPositionFinish();
        uint32_t now = HAL_GetTick();
        float rate = shoot_cmd_recv.shoot_rate;
        if (!isfinite(rate) || rate <= 0.0f)
            rate = 0.0f;
        if (rate > NSE_MAX_SHOOT_RATE)
            rate = NSE_MAX_SHOOT_RATE;
        float period_ms = rate > 0.0f ? 1000.0f / rate : 0.0f;
        if (shoot_cmd_recv.fire_count && shoot_cmd_recv.fire_id != last_token)
        {
            last_token = shoot_cmd_recv.fire_id;
            if (rate > 0.0f && shoot_cmd_recv.friction_mode == FRICTION_ON && ShootCanAccept())
            {
                if (!burst_active)
                {
                    loader_target = loader->measure.total_angle;
                    burst_progress_since = now;
                }
                burst_active = 1;
                active_since = now;
            }
        }
        float speed = 0.0f;
        if (burst_active && period_ms && now - active_since < period_ms && ShootCanAccept())
        {
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            float step = ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            float travel = sign * (loader->measure.total_angle - loader_target);
            if (travel >= step)
            {
                uint32_t cycles = (uint32_t)(travel / step);
                completed_cycles += cycles;
                loader_target += sign * (float)cycles * step;
                burst_progress_since = now;
            }
            /* 来源a61df64：原实现移除超时后在7A电流上限下会无限期堵转；
             * 当前恢复10秒无进度卡弹超时中止（非永久锁存，收到停止/关发即自动复位）。 */
#if 0
            speed = rate * 360.0f * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE;
#else
            if (now - burst_progress_since > NSE_SHOOT_STALL_TIMEOUT_MS)
            {
                stall_fault = 1;
                burst_active = 0;
                speed = 0.0f;
            }
            else
                speed = rate * 360.0f * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE;
#endif
        }
        else
            burst_active = 0;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, speed);
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    burst_active = 0;
    if (shoot_cmd_recv.fire_count && shoot_cmd_recv.fire_id != last_token)
    {
        last_token = shoot_cmd_recv.fire_id;
        if (!active && shoot_cmd_recv.load_mode != LOAD_STOP && shoot_cmd_recv.friction_mode == FRICTION_ON &&
            ShootCanAccept() &&
            (shoot_cmd_recv.load_mode != LOAD_3_BULLET ||
             (shoot_cmd_recv.fire_count == 3u && isfinite(shoot_cmd_recv.shoot_rate) &&
              shoot_cmd_recv.shoot_rate > 0.0f)))
        {
            /* ONE_BULLET_DELTA_ANGLE为拨盘输出轴分度，DJI total_angle为电机轴角：乘减速比。
             * PID/电机方向未调参；机械分度与允许完成时间仍须按实物验证。 */
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            active_count = shoot_cmd_recv.load_mode == LOAD_3_BULLET ? 3u : 1u;
            loader_target = loader->measure.total_angle +
                            sign * active_count * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            if (active_count == 3u)
            {
                float rate = fminf(shoot_cmd_recv.shoot_rate, NSE_MAX_SHOOT_RATE);
                loader_position_speed_limit = loader->motor_controller.angle_PID.MaxOut;
                loader->motor_controller.angle_PID.MaxOut =
                    fminf(loader_position_speed_limit, rate * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER);
            }
            active = 1;
            active_since = HAL_GetTick();
        }
    }
    if (active)
    {
        if (fabsf(loader->measure.total_angle - loader_target) < 2.0f &&
            fabsf(loader->measure.speed_aps) < 50.0f)
        {
            completed_cycles += active_count;
            LoaderPositionFinish();
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0);
        }
        else if (HAL_GetTick() - active_since > NSE_SHOOT_STALL_TIMEOUT_MS)
        {
            /* 来源a61df64：原实现超10秒仍保持同一位置目标及7A堵转电流；
             * 当前超10秒中止本次位置动作并置非永久锁存stall_fault，释放堵转电流。 */
            LoaderPositionFinish();
            stall_fault = 1;
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0);
        }
        else
        {
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            /* DJI驱动会在位置环前反转目标，因此把物理目标转换回驱动的逻辑目标。 */
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            DJIMotorSetRef(loader, sign * loader_target);
        }
    }
    else
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
    }
    /* completed_cycles是编码器确认的拨盘动作，不等于检测到真实弹丸出膛。 */
    PubPushMessage(shoot_pub, &shoot_feedback_data);
}


/* =============================================================================
 * 历史完整源码留存（只供对照，不参与当前编译）
 * 来源：CAN2改造前提交6d6860f，原路径：NSEonLu/application/shoot/shoot.c
 * 当前生效实现位于本文件上方。按用户要求保留过去代码，不用删除代替停用。
 * 该区是历史快照；若要恢复旧方案，需要同时核对协议、角色、接口和构建，不能单独启用。
 * ============================================================================= */
#if 0 /* NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN */
#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20, // 20
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 1,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 3, // C610/C620共用ID空间，不能与右摩擦轮ID 2重复；电调硬件ID也需设为3
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 10, // 10
                .Ki = 0,
                .Kd = 0,
                .MaxOut = 200,
            },
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
    // if (hibernate_time + dead_time > DWT_GetTimeline_ms())
    //     return;

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;
    // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
    case LOAD_1_BULLET:                                                                     // 激活能量机关/干扰对方用,英雄用.
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                              // 切换到角度环
        DJIMotorSetRef(loader, loader->measure.total_angle + ONE_BULLET_DELTA_ANGLE); // 控制量增加一发弹丸的角度
        hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
        dead_time = 150;                                                                    // 完成1发弹丸发射的时间
        break;
    // 三连发,如果不需要后续可能删除
    case LOAD_3_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                                  // 切换到速度环
        DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE); // 增加3发
        hibernate_time = DWT_GetTimeline_ms();                                                  // 记录触发指令的时间
        dead_time = 300;                                                                        // 完成3发弹丸发射的时间
        break;
    // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8);
        // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
        break;
    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
    case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        // ...
        break;
    default:
        while (1)
            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }

    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        case SMALL_AMU_18:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        case SMALL_AMU_30:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        default: // 当前为了调试设定的默认值4000,因为还没有加入裁判系统无法读取弹速.
            DJIMotorSetRef(friction_l, 8000);
            DJIMotorSetRef(friction_r, 8000);
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }

    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}

#endif /* NSE_LEGACY_SNAPSHOT_6D6860F_END */

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "nse_board_config.h"
#include <math.h>

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static uint32_t active_since, completed_cycles, last_boot;
static uint16_t last_token;
static uint8_t active, fault;
static float loader_target;

void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config =
            {
                .can_handle = &hcan1,
            },
        .controller_param_init_config =
            {
                .speed_PID =
                    {
                        .Kp = 20, // 20
                        .Ki = 1,  // 1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 10000,
                        .MaxOut = 15000,
                    },
                .current_PID =
                    {
                        .Kp = 0.7, // 0.7
                        .Ki = 0.1, // 0.1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 10000,
                        .MaxOut = 15000,
                    },
            },
        .controller_setting_init_config =
            {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,

                .outer_loop_type = SPEED_LOOP,
                .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
            },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 1, friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config =
            {
                .can_handle = &hcan1,
                .tx_id = 3, // C610/C620共用ID空间，不能与右摩擦轮ID 2重复；电调硬件ID也需设为3
            },
        .controller_param_init_config =
            {
                .angle_PID =
                    {
                        // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                        .Kp = 10, // 10
                        .Ki = 0,
                        .Kd = 0,
                        .MaxOut = 200,
                    },
                .speed_PID =
                    {
                        .Kp = 10, // 10
                        .Ki = 1,  // 1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 5000,
                        .MaxOut = 5000,
                    },
                .current_PID =
                    {
                        .Kp = 0.7, // 0.7
                        .Ki = 0.1, // 0.1
                        .Kd = 0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 5000,
                        .MaxOut = 5000,
                    },
            },
        .controller_setting_init_config =
            {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
                .close_loop_type = ANGLE_LOOP | CURRENT_LOOP | SPEED_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_REVERSE, // 注意方向设置为拨盘的拨出的击发方向
            },
        .motor_type = M2006 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */

uint8_t ShootFeedbackOnline(void)
{
    return friction_l && friction_r && loader && friction_l->feed_cnt && friction_r->feed_cnt &&
           loader->feed_cnt && DaemonIsOnline(friction_l->daemon) && DaemonIsOnline(friction_r->daemon) &&
           DaemonIsOnline(loader->daemon);
}
uint8_t ShootCanAccept(void)
{
    float tolerance = fabsf(NSE_FRICTION_SPEED_APS) * 0.05f + 50.0f;
    if (!ShootFeedbackOnline())
        return 0;
    float left = friction_l->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                     ? -NSE_FRICTION_SPEED_APS
                     : NSE_FRICTION_SPEED_APS;
    float right = friction_r->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                      ? -NSE_FRICTION_SPEED_APS
                      : NSE_FRICTION_SPEED_APS;
    return NSE_FRICTION_SPEED_APS > 0 && !active && !fault &&
           fabsf(friction_l->measure.speed_aps - left) < tolerance &&
           fabsf(friction_r->measure.speed_aps - right) < tolerance;
}
uint16_t ShootFault(void)
{
    return fault;
}
uint32_t ShootCompletedCycles(void)
{
    return completed_cycles;
}
void ShootTask(void)
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    /* 所有目标写入之前先处理停止；禁止旧switch-case在急停之后又设置连续拨弹速度。 */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF || !shoot_cmd_recv.fire_authorized || !ShootFeedbackOnline() ||
        fault)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
        active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    DJIMotorEnable(friction_l);
    DJIMotorEnable(friction_r);
    DJIMotorEnable(loader);
    float friction = shoot_cmd_recv.friction_mode == FRICTION_ON ? NSE_FRICTION_SPEED_APS : 0.0f;
    DJIMotorSetRef(friction_l, friction);
    DJIMotorSetRef(friction_r, friction);
    /* 松拨轮/视觉撤销开火也必须立即终止本次拨弹，不能等旧位置目标走完再停。 */
    if (shoot_cmd_recv.load_mode == LOAD_STOP || shoot_cmd_recv.friction_mode != FRICTION_ON)
    {
        active = 0;
        last_token = shoot_cmd_recv.fire_id;
    }

    if (last_boot != shoot_cmd_recv.source_boot)
    {
        active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
    }
    if (shoot_cmd_recv.fire_count && shoot_cmd_recv.fire_id != last_token)
    {
        last_token = shoot_cmd_recv.fire_id;
        if (!active && shoot_cmd_recv.load_mode != LOAD_STOP && shoot_cmd_recv.friction_mode == FRICTION_ON &&
            ShootCanAccept())
        {
            /* ONE_BULLET_DELTA_ANGLE为拨盘输出轴分度，DJI total_angle为电机轴角：乘减速比。
             * PID/电机方向未调参；机械分度与允许完成时间仍须按实物验证。 */
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            loader_target =
                loader->measure.total_angle + sign * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            active = 1;
            active_since = HAL_GetTick();
        }
    }
    if (active)
    {
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        /* DJI驱动会在位置环前反转目标，因此把物理目标转换回驱动的逻辑目标。 */
        float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
        DJIMotorSetRef(loader, sign * loader_target);
        if (fabsf(loader->measure.total_angle - loader_target) < 2.0f &&
            fabsf(loader->measure.speed_aps) < 50.0f)
        {
            active = 0;
            completed_cycles++;
        }
        else if (HAL_GetTick() - active_since > 10000u)
        {
            fault = 1;
            active = 0;
            DJIMotorStop(loader);
        }
    }
    else
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
    }
    /* completed_cycles是编码器确认的拨盘动作，不等于检测到真实弹丸出膛。 */
    PubPushMessage(shoot_pub, &shoot_feedback_data);
}
#endif

/* 来源d27cb77：旧版仅单发位置动作且连发使用八槽换算。
 * 停用原因：接入视觉三发锁存与七槽换算；当前生效实现见本文件首个ShootTask。 */
#if 0 /* NSE_SHOOT_BEFORE_THREE_SHOT_D27CB77 */
void ShootTask(void)
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    /* 2026-11-28新增只读RTT诊断：500ms一条；窗口内短暂掉线也保留位记录。
     * online/lost位：1=左摩擦轮，2=右摩擦轮，4=拨盘。下方原启停判定保持不变。 */
#if !DISABLE_LOG_SYSTEM
    static uint32_t last_log_ms;
    static uint8_t lost_since_log;
    uint32_t log_now = HAL_GetTick();
    uint8_t online = (friction_l->feed_cnt && DaemonIsOnline(friction_l->daemon) ? 1u : 0u) |
                     (friction_r->feed_cnt && DaemonIsOnline(friction_r->daemon) ? 2u : 0u) |
                     (loader->feed_cnt && DaemonIsOnline(loader->daemon) ? 4u : 0u);
    lost_since_log |= (uint8_t)(7u & ~online);
    if (log_now - last_log_ms >= 500u)
    {
        last_log_ms = log_now;
        LOGINFO("[SHOOT] t=%u on=%u fric=%u load=%u auth=%u online=%u lost=%u fault=%u active=%u burst=%u token=%u count=%u",
                (unsigned int)log_now, (unsigned int)shoot_cmd_recv.shoot_mode,
                (unsigned int)shoot_cmd_recv.friction_mode, (unsigned int)shoot_cmd_recv.load_mode,
                (unsigned int)shoot_cmd_recv.fire_authorized, (unsigned int)online,
                (unsigned int)lost_since_log, (unsigned int)fault, (unsigned int)active,
                (unsigned int)burst_active, (unsigned int)shoot_cmd_recv.fire_id,
                (unsigned int)shoot_cmd_recv.fire_count);
        /* 此处位于本轮控制前：ref为上轮逻辑目标，cmd为最近电机环计算值，
         * 不代表CAN已成功送达。速度单位deg/s；cur/cmd均为电调原始码值。
         * 拨盘反向配置下，正ref对应负反馈速度。只读观察，不改变控制。 */
        LOGINFO("[LOADER] t=%u accept=%u ref=%d spd=%d cmd=%d cur=%d ecd=%u feed=%u cycles=%u",
                (unsigned int)log_now, (unsigned int)ShootCanAccept(),
                isfinite(loader->motor_controller.pid_ref) ? (int)loader->motor_controller.pid_ref : 0,
                isfinite(loader->measure.speed_aps) ? (int)loader->measure.speed_aps : 0,
                isfinite(loader->output_command) ? (int)loader->output_command : 0,
                (int)loader->measure.real_current, (unsigned int)loader->measure.ecd,
                (unsigned int)loader->feed_cnt, (unsigned int)completed_cycles);
        lost_since_log = 0;
    }
#endif
    /* 所有目标写入之前先处理停止；禁止旧switch-case在急停之后又设置连续拨弹速度。 */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF || !ShootFeedbackOnline() || fault)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
        active = 0;
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    DJIMotorEnable(friction_l);
    DJIMotorEnable(friction_r);
    float friction = shoot_cmd_recv.friction_mode == FRICTION_ON ? NSE_FRICTION_SPEED_APS : 0.0f;
    DJIMotorSetRef(friction_l, friction);
    DJIMotorSetRef(friction_r, friction);
    if (!shoot_cmd_recv.fire_authorized)
    {
        /* 未授权时允许摩擦轮预转，但拨盘不继承任何旧动作。 */
        DJIMotorStop(loader);
        active = 0;
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    DJIMotorEnable(loader);
    /* 松拨轮/视觉撤销开火也必须立即终止本次拨弹，不能等旧位置目标走完再停。 */
    if (shoot_cmd_recv.load_mode == LOAD_STOP || shoot_cmd_recv.friction_mode != FRICTION_ON)
    {
        active = 0;
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
    }

    if (last_boot != shoot_cmd_recv.source_boot)
    {
        active = 0;
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
    }
    /* 来源2183549的连发与单发共用下方位置目标，旧实现保留于文件末
     * NSE_STABILITY_LEGACY_E563B96。现仅连发改用YueLu/basic_framework速度公式。
     * 每个已预留热量的新token最多放行一个射频周期；续发无需等待位置到位。 */
    if (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE)
    {
        active = 0;
        uint32_t now = HAL_GetTick();
        float rate = shoot_cmd_recv.shoot_rate;
        if (!isfinite(rate) || rate <= 0.0f)
            rate = 0.0f;
        if (rate > NSE_MAX_SHOOT_RATE)
            rate = NSE_MAX_SHOOT_RATE;
        float period_ms = rate > 0.0f ? 1000.0f / rate : 0.0f;
        if (shoot_cmd_recv.fire_count && shoot_cmd_recv.fire_id != last_token)
        {
            last_token = shoot_cmd_recv.fire_id;
            if (rate > 0.0f && shoot_cmd_recv.friction_mode == FRICTION_ON && ShootCanAccept())
            {
                if (!burst_active)
                {
                    loader_target = loader->measure.total_angle;
                    burst_progress_since = now;
                }
                burst_active = 1;
                active_since = now;
            }
        }
        float speed = 0.0f;
        if (burst_active && period_ms && now - active_since < period_ms && ShootCanAccept())
        {
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            float step = ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            float travel = sign * (loader->measure.total_angle - loader_target);
            if (travel >= step)
            {
                uint32_t cycles = (uint32_t)(travel / step);
                completed_cycles += cycles;
                loader_target += sign * (float)cycles * step;
                burst_progress_since = now;
            }
            if (now - burst_progress_since > 10000u)
            {
                fault = 1;
                burst_active = 0;
                DJIMotorStop(loader);
            }
            else
                speed = rate * 360.0f * REDUCTION_RATIO_LOADER / 8.0f;
        }
        else
            burst_active = 0;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, speed);
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    burst_active = 0;
    if (shoot_cmd_recv.fire_count && shoot_cmd_recv.fire_id != last_token)
    {
        last_token = shoot_cmd_recv.fire_id;
        if (!active && shoot_cmd_recv.load_mode != LOAD_STOP && shoot_cmd_recv.friction_mode == FRICTION_ON &&
            ShootCanAccept())
        {
            /* ONE_BULLET_DELTA_ANGLE为拨盘输出轴分度，DJI total_angle为电机轴角：乘减速比。
             * PID/电机方向未调参；机械分度与允许完成时间仍须按实物验证。 */
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            loader_target =
                loader->measure.total_angle + sign * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            active = 1;
            active_since = HAL_GetTick();
        }
    }
    if (active)
    {
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        /* DJI驱动会在位置环前反转目标，因此把物理目标转换回驱动的逻辑目标。 */
        float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
        DJIMotorSetRef(loader, sign * loader_target);
        if (fabsf(loader->measure.total_angle - loader_target) < 2.0f &&
            fabsf(loader->measure.speed_aps) < 50.0f)
        {
            active = 0;
            completed_cycles++;
        }
        else if (HAL_GetTick() - active_since > 10000u)
        {
            fault = 1;
            active = 0;
            DJIMotorStop(loader);
        }
    }
    else
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
    }
    /* completed_cycles是编码器确认的拨盘动作，不等于检测到真实弹丸出膛。 */
    PubPushMessage(shoot_pub, &shoot_feedback_data);
}
#endif

/* 来源9567be1：三电机反馈联停、拨盘10秒超时故障锁存的旧实现。
 * 停用原因：改为摩擦轮独立预转与拨盘限流/热预算；当前生效实现见文件首部。
 * 本区仅供对照，不参与构建。 */
#if 0 /* NSE_SHOOT_LINKED_STOP_9567BE1 */
static uint8_t active, fault;
static uint32_t burst_progress_since;
uint8_t ShootFeedbackOnline(void)
{
    return friction_l && friction_r && loader && friction_l->feed_cnt && friction_r->feed_cnt &&
           loader->feed_cnt && DaemonIsOnline(friction_l->daemon) && DaemonIsOnline(friction_r->daemon) &&
           DaemonIsOnline(loader->daemon);
}

uint8_t ShootCanAccept(void)
{
    float tolerance = fabsf(NSE_FRICTION_SPEED_APS) * 0.05f + 50.0f;
    if (!ShootFeedbackOnline())
        return 0;
    float left = friction_l->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                     ? -NSE_FRICTION_SPEED_APS
                     : NSE_FRICTION_SPEED_APS;
    float right = friction_r->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                      ? -NSE_FRICTION_SPEED_APS
                      : NSE_FRICTION_SPEED_APS;
    return NSE_FRICTION_SPEED_APS > 0 && !active && !fault &&
           fabsf(friction_l->measure.speed_aps - left) < tolerance &&
           fabsf(friction_r->measure.speed_aps - right) < tolerance;
}

uint16_t ShootFault(void)
{
    return fault;
}

void ShootTask(void)
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    /* 2026-11-28新增只读RTT诊断：500ms一条；窗口内短暂掉线也保留位记录。
     * online/lost位：1=左摩擦轮，2=右摩擦轮，4=拨盘。下方原启停判定保持不变。 */
#if !DISABLE_LOG_SYSTEM
    static uint32_t last_log_ms;
    static uint8_t lost_since_log;
    uint32_t log_now = HAL_GetTick();
    uint8_t online = (friction_l->feed_cnt && DaemonIsOnline(friction_l->daemon) ? 1u : 0u) |
                     (friction_r->feed_cnt && DaemonIsOnline(friction_r->daemon) ? 2u : 0u) |
                     (loader->feed_cnt && DaemonIsOnline(loader->daemon) ? 4u : 0u);
    lost_since_log |= (uint8_t)(7u & ~online);
    if (log_now - last_log_ms >= 500u)
    {
        last_log_ms = log_now;
        LOGINFO("[SHOOT] t=%u on=%u fric=%u load=%u auth=%u online=%u lost=%u fault=%u active=%u burst=%u token=%u count=%u",
                (unsigned int)log_now, (unsigned int)shoot_cmd_recv.shoot_mode,
                (unsigned int)shoot_cmd_recv.friction_mode, (unsigned int)shoot_cmd_recv.load_mode,
                (unsigned int)shoot_cmd_recv.fire_authorized, (unsigned int)online,
                (unsigned int)lost_since_log, (unsigned int)fault, (unsigned int)active,
                (unsigned int)burst_active, (unsigned int)shoot_cmd_recv.fire_id,
                (unsigned int)shoot_cmd_recv.fire_count);
        /* 此处位于本轮控制前：ref为上轮逻辑目标，cmd为最近电机环计算值，
         * 不代表CAN已成功送达。速度单位deg/s；cur/cmd均为电调原始码值。
         * 拨盘反向配置下，正ref对应负反馈速度。只读观察，不改变控制。 */
        LOGINFO("[LOADER] t=%u accept=%u ref=%d spd=%d cmd=%d cur=%d ecd=%u feed=%u cycles=%u",
                (unsigned int)log_now, (unsigned int)ShootCanAccept(),
                isfinite(loader->motor_controller.pid_ref) ? (int)loader->motor_controller.pid_ref : 0,
                isfinite(loader->measure.speed_aps) ? (int)loader->measure.speed_aps : 0,
                isfinite(loader->output_command) ? (int)loader->output_command : 0,
                (int)loader->measure.real_current, (unsigned int)loader->measure.ecd,
                (unsigned int)loader->feed_cnt, (unsigned int)completed_cycles);
        lost_since_log = 0;
    }
#endif
    /* 所有目标写入之前先处理停止；禁止旧switch-case在急停之后又设置连续拨弹速度。 */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF || !ShootFeedbackOnline() || fault)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
        LoaderPositionFinish();
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    DJIMotorEnable(friction_l);
    DJIMotorEnable(friction_r);
    float friction = shoot_cmd_recv.friction_mode == FRICTION_ON ? NSE_FRICTION_SPEED_APS : 0.0f;
    DJIMotorSetRef(friction_l, friction);
    DJIMotorSetRef(friction_r, friction);
    if (!shoot_cmd_recv.fire_authorized)
    {
        /* 未授权时允许摩擦轮预转，但拨盘不继承任何旧动作。 */
        DJIMotorStop(loader);
        LoaderPositionFinish();
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    DJIMotorEnable(loader);
    /* 人工停止/mode=0/视觉超时仍立即中断；有效mode=1由CMD保持LOAD_3_BULLET。 */
    if (shoot_cmd_recv.load_mode == LOAD_STOP || shoot_cmd_recv.friction_mode != FRICTION_ON)
    {
        LoaderPositionFinish();
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
    }

    if (last_boot != shoot_cmd_recv.source_boot)
    {
        LoaderPositionFinish();
        burst_active = 0;
        last_token = shoot_cmd_recv.fire_id;
        last_boot = shoot_cmd_recv.source_boot;
    }
    if (active_count == 3u && shoot_cmd_recv.load_mode != LOAD_3_BULLET)
        LoaderPositionFinish();
    /* 来源2183549的连发与单发共用下方位置目标，旧实现保留于文件末
     * NSE_STABILITY_LEGACY_E563B96。现仅连发改用YueLu/basic_framework速度公式。
     * 每个已预留热量的新token最多放行一个射频周期；续发无需等待位置到位。 */
    if (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE)
    {
        LoaderPositionFinish();
        uint32_t now = HAL_GetTick();
        float rate = shoot_cmd_recv.shoot_rate;
        if (!isfinite(rate) || rate <= 0.0f)
            rate = 0.0f;
        if (rate > NSE_MAX_SHOOT_RATE)
            rate = NSE_MAX_SHOOT_RATE;
        float period_ms = rate > 0.0f ? 1000.0f / rate : 0.0f;
        if (shoot_cmd_recv.fire_count && shoot_cmd_recv.fire_id != last_token)
        {
            last_token = shoot_cmd_recv.fire_id;
            if (rate > 0.0f && shoot_cmd_recv.friction_mode == FRICTION_ON && ShootCanAccept())
            {
                if (!burst_active)
                {
                    loader_target = loader->measure.total_angle;
                    burst_progress_since = now;
                }
                burst_active = 1;
                active_since = now;
            }
        }
        float speed = 0.0f;
        if (burst_active && period_ms && now - active_since < period_ms && ShootCanAccept())
        {
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            float step = ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            float travel = sign * (loader->measure.total_angle - loader_target);
            if (travel >= step)
            {
                uint32_t cycles = (uint32_t)(travel / step);
                completed_cycles += cycles;
                loader_target += sign * (float)cycles * step;
                burst_progress_since = now;
            }
            if (now - burst_progress_since > 10000u)
            {
                fault = 1;
                burst_active = 0;
                DJIMotorStop(loader);
            }
            else
                /* 来源d27cb77除以8；现使用实际槽数，7槽/秒对应12960deg/s。 */
                speed = rate * 360.0f * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE;
        }
        else
            burst_active = 0;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, speed);
        PubPushMessage(shoot_pub, &shoot_feedback_data);
        return;
    }
    burst_active = 0;
    if (shoot_cmd_recv.fire_count && shoot_cmd_recv.fire_id != last_token)
    {
        last_token = shoot_cmd_recv.fire_id;
        if (!active && shoot_cmd_recv.load_mode != LOAD_STOP && shoot_cmd_recv.friction_mode == FRICTION_ON &&
            ShootCanAccept() &&
            (shoot_cmd_recv.load_mode != LOAD_3_BULLET ||
             (shoot_cmd_recv.fire_count == 3u && isfinite(shoot_cmd_recv.shoot_rate) &&
              shoot_cmd_recv.shoot_rate > 0.0f)))
        {
            /* ONE_BULLET_DELTA_ANGLE为拨盘输出轴分度，DJI total_angle为电机轴角：乘减速比。
             * PID/电机方向未调参；机械分度与允许完成时间仍须按实物验证。 */
            float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
            active_count = shoot_cmd_recv.load_mode == LOAD_3_BULLET ? 3u : 1u;
            loader_target = loader->measure.total_angle +
                            sign * active_count * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
            if (active_count == 3u)
            {
                float rate = fminf(shoot_cmd_recv.shoot_rate, NSE_MAX_SHOOT_RATE);
                loader_position_speed_limit = loader->motor_controller.angle_PID.MaxOut;
                loader->motor_controller.angle_PID.MaxOut =
                    fminf(loader_position_speed_limit, rate * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER);
            }
            active = 1;
            active_since = HAL_GetTick();
        }
    }
    if (active)
    {
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        /* DJI驱动会在位置环前反转目标，因此把物理目标转换回驱动的逻辑目标。 */
        float sign = loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
        DJIMotorSetRef(loader, sign * loader_target);
        if (fabsf(loader->measure.total_angle - loader_target) < 2.0f &&
            fabsf(loader->measure.speed_aps) < 50.0f)
        {
            completed_cycles += active_count;
            LoaderPositionFinish();
        }
        else if (HAL_GetTick() - active_since > 10000u)
        {
            fault = 1;
            LoaderPositionFinish();
            DJIMotorStop(loader);
        }
    }
    else
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
    }
    /* completed_cycles是编码器确认的拨盘动作，不等于检测到真实弹丸出膛。 */
    PubPushMessage(shoot_pub, &shoot_feedback_data);
}
#endif
