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
