#include "LK9025.h"
#include "stdlib.h"
#include "general_def.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

static uint8_t idx;
static LKMotorInstance *lkmotor_instance[LK_MOTOR_MX_CNT] = {NULL};
/* 旧0x280广播发送器保留为禁用代码；当前工程使用每台电机独立0x141/0xA1报文。 */
#if 0
static CANInstance *sender_instance;
#endif

/* 协议层最终安全限幅：MF单电机0xA1的iqControl范围为-2048~2048。 */
static float LKMotorClampOutput(float value, float limit)
{
    if (!isfinite(value))
        return 0.0f;

    if (limit < 0.0f)
        limit = -limit;
    if (limit > LK_MOTOR_SINGLE_IQ_MAX)
        limit = LK_MOTOR_SINGLE_IQ_MAX;

    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

/* 停止/掉线时清空PID内部积分，避免重新使能瞬间产生旧积分冲击。 */
static void LKMotorResetPID(PIDInstance *pid)
{
    if (pid == NULL)
        return;
    pid->Measure = 0.0f;
    pid->Last_Measure = 0.0f;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_ITerm = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;
    pid->Ref = 0.0f;
}

/**
 * @brief 电机反馈报文解析
 *
 * @param _instance 发生中断的caninstance
 */
static void LKMotorDecode(CANInstance *_instance)
{
    if (_instance == NULL || _instance->rx_len < 8 || _instance->id == NULL)
        return;

    LKMotorInstance *motor = (LKMotorInstance *)_instance->id; // 通过caninstance保存的father id获取对应的motorinstance
    LKMotor_Measure_t *measure = &motor->measure;
    uint8_t *rx_buff = _instance->rx_buff;

    /* 当前控制链路只发送A1；拒绝把其他命令回复误当作实时控制反馈。 */
    if (rx_buff[0] != LK_MOTOR_SINGLE_TORQUE_CMD)
        return;

    uint8_t had_feedback = motor->feedback_received;
    motor->feedback_received = 1U;
    motor->feedback_sequence++;
    DaemonReload(motor->daemon); // 喂狗
    measure->feed_dt = DWT_GetDeltaT(&measure->feed_dwt_cnt);

    // 与厂家示例一致：encoderValue = (canRxData[7] << 8) + canRxData[6]。
    measure->last_ecd = had_feedback ? measure->ecd :
                                           (uint16_t)((rx_buff[7] << 8) | rx_buff[6]);
    measure->ecd = (uint16_t)((rx_buff[7] << 8) | rx_buff[6]);

    measure->angle_single_round = ECD_ANGLE_COEF_LK * measure->ecd;

    measure->speed_rads = (1 - SPEED_SMOOTH_COEF) * measure->speed_rads +
                          DEGREE_2_RAD * SPEED_SMOOTH_COEF * (float)((int16_t)(rx_buff[5] << 8 | rx_buff[4]));

    measure->real_current = (1 - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rx_buff[3] << 8 | rx_buff[2]));

    measure->temperature = rx_buff[1];

    if (had_feedback)
    {
        int32_t ecd_delta = (int32_t)measure->ecd - (int32_t)measure->last_ecd;
        if (ecd_delta > (int32_t)LK_MOTOR_ENCODER_HALF_RANGE)
            measure->total_round--;
        else if (ecd_delta < -(int32_t)LK_MOTOR_ENCODER_HALF_RANGE)
            measure->total_round++;
    }
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
}

static void LKMotorLostCallback(void *motor_ptr)
{
    LKMotorInstance *motor = (LKMotorInstance *)motor_ptr;
    if (motor == NULL)
        return;
    /* 来源a61df64：原实现无锁修改stop_flag与PID积分，与1kHz LKMotorControl/CAN1 ISR并发竞态；当前加关中断保护。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    motor->feedback_received = 0U;
    motor->stop_flag = MOTOR_STOP;
    motor->pid_ref = 0.0f;
    motor->output_current = 0.0f;
    motor->output_current_unlimited = 0.0f;
    LKMotorResetPID(&motor->angle_PID);
    LKMotorResetPID(&motor->speed_PID);
    LKMotorResetPID(&motor->current_PID);
    __set_PRIMASK(primask);
    LOGWARNING("[LKMotor] motor lost, motor id: %d, feedback id: 0x%03X", motor->motor_id, motor->feedback_id);
}

LKMotorInstance *LKMotorInit(Motor_Init_Config_s *config)
{
    if (config == NULL || idx >= LK_MOTOR_MX_CNT)
        return NULL;

    LKMotorInstance *motor = (LKMotorInstance *)malloc(sizeof(LKMotorInstance));
    if (motor == NULL)
        return NULL;
    memset(motor, 0, sizeof(LKMotorInstance));

    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    motor->speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;
    motor->current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    motor->output_limit = LK_MOTOR_SINGLE_IQ_MAX;

    uint32_t motor_id = config->can_init_config.tx_id;
    if (motor_id < 1U || motor_id > LK_MOTOR_MX_CNT)
    {
        free(motor);
        return NULL;
    }
    motor->motor_id = (uint8_t)motor_id;
    motor->feedback_id = LK_MOTOR_FEEDBACK_ID_BASE + motor_id;

    config->can_init_config.id = motor;
    config->can_init_config.can_module_callback = LKMotorDecode;
    config->can_init_config.rx_id = motor->feedback_id;
    /* ID=1时收发均使用0x141；不注册、不发送0x280广播报文。 */
    config->can_init_config.tx_id = motor->feedback_id;

    /* 原广播注册方式保留作对照，不参与编译。 */
#if 0
    config->can_init_config.tx_id = LK_MOTOR_BROADCAST_ID + motor_id - 1U;
#endif

    Daemon_Init_Config_s daemon_config = {
        .callback = LKMotorLostCallback,
        .owner_id = motor,
        .reload_count = 5, // 50ms无反馈即认为掉线
    };
    motor->daemon = DaemonRegister(&daemon_config);
    motor->motor_can_ins = CANRegister(&config->can_init_config);
    if (motor->daemon == NULL || motor->motor_can_ins == NULL)
    {
        free(motor);
        return NULL;
    }

    LKMotorEnable(motor);
    DWT_GetDeltaT(&motor->measure.feed_dwt_cnt);
    lkmotor_instance[idx++] = motor;

    return motor;
}

/*
 * 原0x280广播控制链路完整保留作协议对照，不参与当前固件编译。
 * 当前CAN1同时挂载DJI电机，实际运行路径见下方LKMotorControl()单电机实现。
 */
#if 0
static void LKMotorControlBroadcastLegacy(void)
{
    if (sender_instance == NULL || idx == 0)
        return;

    float pid_measure, pid_ref;
    int16_t set;
    LKMotorInstance *motor;
    LKMotor_Measure_t *measure;
    Motor_Control_Setting_s *setting;

    memset(sender_instance->tx_buff, 0, sizeof(sender_instance->tx_buff));
    sender_instance->tx_id = LK_MOTOR_BROADCAST_ID;
    sender_instance->txconf.StdId = LK_MOTOR_BROADCAST_ID;

    for (size_t i = 0; i < idx; ++i)
    {
        motor = lkmotor_instance[i];
        measure = &motor->measure;
        setting = &motor->motor_settings;
        pid_ref = motor->pid_ref;

        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1.0f;

        if ((setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP)
        {
            pid_measure = setting->angle_feedback_source == OTHER_FEED ?
                              *motor->other_angle_feedback_ptr : measure->total_angle;
            pid_ref = PIDCalculate(&motor->angle_PID, pid_measure, pid_ref);
        }

        if ((setting->close_loop_type & SPEED_LOOP) &&
            (setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            pid_measure = setting->speed_feedback_source == OTHER_FEED ?
                              *motor->other_speed_feedback_ptr : measure->speed_rads;
            pid_ref = PIDCalculate(&motor->speed_PID, pid_measure, pid_ref);
        }

        set = motor->stop_flag == MOTOR_STOP ? 0 : (int16_t)pid_ref;
        memcpy(sender_instance->tx_buff + ((uint32_t)motor->motor_id - 1U) * 2U,
               &set, sizeof(set));
    }

    CANTransmit(sender_instance, 0.2f);
}
#endif

/*
 * 为所有LK实例计算闭环并分别发送单电机0xA1转矩命令。
 * 发送格式：ID=0x140+电机ID，DATA[0]=0xA1，DATA[4:5]=iqControl小端。
 */
void LKMotorControl()
{
    if (idx == 0)
        return;

    float pid_measure, pid_ref;
    int16_t set;
    LKMotorInstance *motor;
    LKMotor_Measure_t *measure;
    Motor_Control_Setting_s *setting;

    for (size_t i = 0; i < idx; ++i)
    {
        motor = lkmotor_instance[i];
        if (motor == NULL || motor->motor_can_ins == NULL)
            continue;

        /* 来源a61df64：原实现跨任务无锁读取stop_flag、pid_ref、settings与measure，
         * 与GimbalTask模式切换及CAN1 ISR反馈更新存在竞态；当前在短关中断内快照本拍状态。 */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        Motor_Working_Type_e stop_flag = motor->stop_flag;
        if (stop_flag == MOTOR_STOP)
        {
            motor->pid_ref = 0.0f;
            motor->output_current_unlimited = 0.0f;
            motor->output_current = 0.0f;
            __set_PRIMASK(primask);

            uint8_t *stop_tx_buff = motor->motor_can_ins->tx_buff;
            memset(stop_tx_buff, 0, 8U);
            stop_tx_buff[0] = LK_MOTOR_SINGLE_TORQUE_CMD;
            CANTransmit(motor->motor_can_ins, 0.2f);
            continue;
        }
        LKMotor_Measure_t measure_snap = motor->measure;
        Motor_Control_Setting_s setting_snap = motor->motor_settings;
        pid_ref = motor->pid_ref;
        __set_PRIMASK(primask);

        measure = &measure_snap;
        setting = &setting_snap;

        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1;

        if ((setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP)
        {
            if (setting->angle_feedback_source == OTHER_FEED && motor->other_angle_feedback_ptr != NULL)
                pid_measure = *motor->other_angle_feedback_ptr;
            else
                pid_measure = measure->total_angle;
            pid_ref = PIDCalculate(&motor->angle_PID, pid_measure, pid_ref);
            if ((setting->feedforward_flag & SPEED_FEEDFORWARD) && motor->speed_feedforward_ptr != NULL)
                pid_ref += *motor->speed_feedforward_ptr;
        }

        if ((setting->close_loop_type & SPEED_LOOP) && (setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if (setting->speed_feedback_source == OTHER_FEED && motor->other_speed_feedback_ptr != NULL)
                pid_measure = *motor->other_speed_feedback_ptr;
            else
                pid_measure = measure->speed_rads;
            pid_ref = PIDCalculate(&motor->speed_PID, pid_measure, pid_ref);
            if ((setting->feedforward_flag & CURRENT_FEEDFORWARD) && motor->current_feedforward_ptr != NULL)
                pid_ref += *motor->current_feedforward_ptr;
        }

        if (setting->close_loop_type & CURRENT_LOOP)
        {
            pid_ref = PIDCalculate(&motor->current_PID, measure->real_current, pid_ref);
        }

        if (setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref *= -1.0f;

        motor->output_current_unlimited = pid_ref;
        motor->output_current = LKMotorClampOutput(pid_ref, motor->output_limit);
        set = (int16_t)motor->output_current;

        uint8_t *tx_buff = motor->motor_can_ins->tx_buff;
        memset(tx_buff, 0, 8U);
        tx_buff[0] = LK_MOTOR_SINGLE_TORQUE_CMD;
        tx_buff[4] = (uint8_t)((uint16_t)set & 0x00FFU);
        tx_buff[5] = (uint8_t)(((uint16_t)set >> 8U) & 0x00FFU);

        CANTransmit(motor->motor_can_ins, 0.2f);
    }
}

void LKMotorStop(LKMotorInstance *motor)
{
    if (motor == NULL)
        return;
    /* 来源a61df64：原实现无锁停机清零PID，与1kHz LKMotorControl并发竞态；当前加关中断保护。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    motor->stop_flag = MOTOR_STOP;
    motor->pid_ref = 0.0f;
    motor->output_current = 0.0f;
    motor->output_current_unlimited = 0.0f;
    LKMotorResetPID(&motor->angle_PID);
    LKMotorResetPID(&motor->speed_PID);
    LKMotorResetPID(&motor->current_PID);
    __set_PRIMASK(primask);
}

void LKMotorEnable(LKMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_ENALBED;
}

void LKMotorSetRef(LKMotorInstance *motor, float ref)
{
    if (motor == NULL)
        return;
    motor->pid_ref = isfinite(ref) ? ref : 0.0f;
}

void LKMotorChangeFeed(LKMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type)
{
    if (motor == NULL)
        return;
    if (loop == ANGLE_LOOP)
        motor->motor_settings.angle_feedback_source = type;
    else if (loop == SPEED_LOOP)
        motor->motor_settings.speed_feedback_source = type;
}

void LKMotorOuterLoop(LKMotorInstance *motor, Closeloop_Type_e outer_loop)
{
    if (motor != NULL)
        motor->motor_settings.outer_loop_type = outer_loop;
}

void LKMotorSetOutputLimit(LKMotorInstance *motor, float limit)
{
    if (motor == NULL)
        return;
    if (!isfinite(limit) || limit < 0.0f)
        limit = 0.0f;
    if (limit > LK_MOTOR_SINGLE_IQ_MAX)
        limit = LK_MOTOR_SINGLE_IQ_MAX;
    motor->output_limit = limit;
}

uint8_t LKMotorIsOnline(LKMotorInstance *motor)
{
    /* Daemon注册后计数器初值并非0，因此还要确认确实收到过电机反馈。 */
    return motor != NULL && motor->feedback_received != 0U &&
           motor->daemon != NULL && DaemonIsOnline(motor->daemon);
}
