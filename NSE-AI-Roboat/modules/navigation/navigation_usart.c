#include "navigation_usart.h"
#include "runtime_support.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "bsp_log.h"
#include "string.h"
#include "rm_referee.h"
#include "cmsis_os.h"
#include "robot_def.h" // 集中配置假裁判开关；不在模块内另设默认值。
#include "task.h" // CMD与10Hz发送任务之间用临界区保护模拟状态快照。
#include <float.h>

_Static_assert(sizeof(float) == 4, "referee protocol requires float32");

static Navigation_Ctrl_s navigation_ctrl[2];
static uint8_t navigation_init_flag = 0;

static USARTInstance *navigation_usart_instance;
static DaemonInstance *navigation_daemon_instance;

static uint8_t navigation_parse_buf[NAVIGATION_FRAME_SIZE];
static uint8_t navigation_parse_idx = 0;
static uint32_t navigation_frame_count = 0;
static uint32_t navigation_error_count = 0;
static Navigation_Debug_s navigation_debug;
static uint8_t navigation_command_expired;

/* 任务临界区或接收ISR内调用。过期锁存，防止长期失联后时钟整圈回绕复活旧命令。 */
static uint8_t NavigationCommandFresh(uint32_t now_ms)
{
    if (navigation_debug.has_valid_frame && !navigation_command_expired &&
        (uint32_t)(now_ms - navigation_debug.last_valid_ms) >= NAVIGATION_COMMAND_TIMEOUT_MS)
    {
        navigation_command_expired = 1;
        navigation_debug.timeout_count++;
        navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_TIMEOUT;
    }
    return navigation_init_flag && navigation_debug.has_valid_frame && !navigation_command_expired;
}

uint8_t NavigationUSARTGetCommand(Navigation_Ctrl_s *command)
{
    if (!command) return 0;
    taskENTER_CRITICAL();
    uint8_t fresh = NavigationCommandFresh(HAL_GetTick());
    *command = navigation_debug.command;
    command->status = navigation_ctrl[NAVIGATION_TEMP].status;
    command->frame_count = navigation_frame_count;
    command->error_count = navigation_error_count;
    if (!fresh) command->vx = command->vy = command->vz = 0;
    taskEXIT_CRITICAL();
    return fresh;
}

void NavigationUSARTGetDebug(Navigation_Debug_s *snapshot)
{
    if (!snapshot) return;
    taskENTER_CRITICAL();
    *snapshot = navigation_debug;
    uint32_t now_ms = HAL_GetTick();
    /* 来源d8132b8：旧online只看daemon计数；现与CMD共享精确100ms有效期。 */
    snapshot->online = NavigationCommandFresh(now_ms);
    snapshot->timeout_count = navigation_debug.timeout_count;
    snapshot->age_ms = snapshot->has_valid_frame ? now_ms - snapshot->last_valid_ms : UINT32_MAX;
    snapshot->command.status = navigation_ctrl[NAVIGATION_TEMP].status;
    snapshot->command.frame_count = navigation_frame_count;
    snapshot->command.error_count = navigation_error_count;
    taskEXIT_CRITICAL();
}

#if NAVIGATION_FAKE_REFEREE_ENABLE
/* 全部时间单位为ms：31秒开始掉血，40秒到50；61秒开始回血，95秒到370。
 * 以整数秒段解释用户时序，40~41秒和95~96秒保持终值，96秒起回真实数据。 */
#define NAVIGATION_FAKE_DAMAGE_BEGIN_MS 31000u
#define NAVIGATION_FAKE_DAMAGE_END_MS 40000u
#define NAVIGATION_FAKE_RECOVER_BEGIN_MS 61000u
#define NAVIGATION_FAKE_RECOVER_END_MS 95000u
#define NAVIGATION_FAKE_FINISH_MS 96000u

/* 两个任务只在临界区内读写这些变量。完成标记锁存到退出，防止长时间停留后
 * HAL毫秒计数再次回绕时误重启；起点为0也是合法值，不用时间戳兼作有效标志。 */
static uint32_t navigation_fake_started_at;
static uint8_t navigation_fake_active;
static uint8_t navigation_fake_completed;
#endif

void NavigationSetRefereeSimulationActive(uint8_t active, uint32_t now_ms)
{
#if NAVIGATION_FAKE_REFEREE_ENABLE
    taskENTER_CRITICAL();
    if (!active)
    {
        /* 退出有效导航状态即清理本轮，下次进入重新从400HP开始。 */
        navigation_fake_active = 0;
        navigation_fake_completed = 0;
        navigation_fake_started_at = 0;
    }
    else if (!navigation_fake_active)
    {
        navigation_fake_started_at = now_ms;
        navigation_fake_active = 1;
        navigation_fake_completed = 0;
    }
    else if (!navigation_fake_completed &&
             (uint32_t)(now_ms - navigation_fake_started_at) >= NAVIGATION_FAKE_FINISH_MS)
        navigation_fake_completed = 1; // 无符号差值允许本轮跨越一次HAL时钟回绕。
    taskEXIT_CRITICAL();
#else
    /* 关闭宏后不维护任何模拟状态，CMD仍可调用同一接口。 */
    (void)active;
    (void)now_ms;
#endif
}

uint8_t NavigationGetRefereeTxStatus(Navigation_Referee_Status_s *status)
{
    if (status == NULL)
        return 0;
#if NAVIGATION_FAKE_REFEREE_ENABLE
    uint32_t elapsed_ms;
    uint8_t simulate;

    taskENTER_CRITICAL();
    elapsed_ms = HAL_GetTick() - navigation_fake_started_at;
    simulate = navigation_fake_active && !navigation_fake_completed;
    if (simulate && elapsed_ms >= NAVIGATION_FAKE_FINISH_MS)
    {
        /* 即使发送任务先于下一次CMD更新到达96秒，也立即选真实数据并锁存完成。 */
        navigation_fake_completed = 1;
        simulate = 0;
    }
    taskEXIT_CRITICAL();

    if (simulate)
    {
        /* 真实裁判读取失败时保持其余字段为0；只覆盖发送副本，不影响热量/功率。 */
        memset(status, 0, sizeof(*status));
        (void)RefereeGetNavigationStatus(status);
        status->self_status = 1;
        status->is_recover = elapsed_ms >= NAVIGATION_FAKE_RECOVER_BEGIN_MS;
        if (elapsed_ms < NAVIGATION_FAKE_DAMAGE_BEGIN_MS)
            status->hp = 400.0f;
        else if (elapsed_ms < NAVIGATION_FAKE_DAMAGE_END_MS)
            status->hp = 400.0f - 350.0f *
                (float)(elapsed_ms - NAVIGATION_FAKE_DAMAGE_BEGIN_MS) /
                (float)(NAVIGATION_FAKE_DAMAGE_END_MS - NAVIGATION_FAKE_DAMAGE_BEGIN_MS);
        else if (elapsed_ms < NAVIGATION_FAKE_RECOVER_BEGIN_MS)
            status->hp = 50.0f;
        else if (elapsed_ms < NAVIGATION_FAKE_RECOVER_END_MS)
            status->hp = 50.0f + 320.0f *
                (float)(elapsed_ms - NAVIGATION_FAKE_RECOVER_BEGIN_MS) /
                (float)(NAVIGATION_FAKE_RECOVER_END_MS - NAVIGATION_FAKE_RECOVER_BEGIN_MS);
        else
            status->hp = 370.0f; // 95秒到达终值，保持至96秒，不自动循环。
        return 1;
    }
#endif
    /* 宏关闭、未进入导航、提前退出或本轮完成时，保持原真实裁判有效性判定。 */
    return RefereeGetNavigationStatus(status);
}

static void NavigationRefereeTxTask(void const *argument)
{
    Navigation_Referee_Status_s status;
    uint8_t frame[NAVIGATION_REFEREE_FRAME_SIZE];
    (void)argument;

    for (;;)
    {
        /* 来源40b55f6：旧出口只回传真实裁判；因增加可选模拟而停用，原判断保留。
         * 当前生效入口见#else，编码/串口/发送频率继续沿用原实现。 */
#if 0
        if (RefereeGetNavigationStatus(&status) && NavigationEncodeRefereeFrame(&status, frame))
#else
        if (NavigationGetRefereeTxStatus(&status) && NavigationEncodeRefereeFrame(&status, frame))
#endif
            (void)HAL_UART_Transmit(navigation_usart_instance->usart_handle,
                                    frame, NAVIGATION_REFEREE_FRAME_SIZE, 10);
        osDelay(100); // 10 Hz; transmit from task context, never from the referee RX interrupt
    }
}

uint8_t NavigationEncodeRefereeFrame(const Navigation_Referee_Status_s *status,
                                     uint8_t frame[NAVIGATION_REFEREE_FRAME_SIZE])
{
    uint32_t hp_bits;

    if (status == NULL || frame == NULL || !(status->hp >= 0.0f && status->hp <= FLT_MAX))
        return 0;

    memset(frame, 0, NAVIGATION_REFEREE_FRAME_SIZE);
    frame[0] = NAVIGATION_REFEREE_FRAME_HEADER;
    frame[14] = status->is_recover != 0;
    frame[15] = status->self_status != 0;
    frame[16] = status->zone_status;
    frame[17] = status->is_defence != 0;
    memcpy(&hp_bits, &status->hp, sizeof(hp_bits));
    frame[18] = (uint8_t)hp_bits;
    frame[19] = (uint8_t)(hp_bits >> 8);
    frame[20] = (uint8_t)(hp_bits >> 16);
    frame[21] = (uint8_t)(hp_bits >> 24);
    return 1;
}


/**
 * @brief 按协议计算校验和: 前13字节逐字节累加为uint16_t
 *
 * @param packet 控制帧
 * @return uint16_t
 */
static uint16_t NavigationCalcChecksum(const uint8_t *packet)
{
    uint16_t checksum = 0;

    for (uint8_t i = 0; i < NAVIGATION_CHECKSUM_CALC_LEN; i++)
        checksum += packet[i];

    return checksum;
}

/**
 * @brief 按小端格式读取uint16_t
 *
 * @param data 指向低字节在前的2字节数据
 * @return uint16_t 解析后的16位无符号数
 */
static uint16_t NavigationReadU16LE(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

/**
 * @brief 按小端格式读取float32
 *
 * @note STM32和ROS端当前均按IEEE754 float32传输, 这里避免直接强转导致非对齐访问风险.
 *
 * @param data 指向低字节在前的4字节数据
 * @return float 解析后的浮点数
 */
static float NavigationReadFloatLE(const uint8_t *data)
{
    uint32_t raw = (uint32_t)data[0] |
                   ((uint32_t)data[1] << 8) |
                   ((uint32_t)data[2] << 16) |
                   ((uint32_t)data[3] << 24);
    float value;

    memcpy(&value, &raw, sizeof(value));
    return value;
}

/**
 * @brief 记录解析错误状态
 *
 * @note 错误帧不会更新vx/vy, 只更新状态和错误计数, 防止非法数据进入控制链路.
 */
static void NavigationSetError(Navigation_Status_e status)
{
    navigation_ctrl[NAVIGATION_TEMP].status = status;
    navigation_ctrl[NAVIGATION_TEMP].error_count = ++navigation_error_count;
}

/**
 * @brief 检查速度字段是否合法
 *
 * @note vx/vy为-2.5~2.5 m/s；vz现为yaw角速度rad/s，沿用现有随动旋转速度上限。
 */
static uint8_t NavigationSpeedIsLegal(float vx, float vy, float vz)
{
    if (!(vx >= NAVIGATION_SPEED_MIN_MPS && vx <= NAVIGATION_SPEED_MAX_MPS))
        return 0;
    if (!(vy >= NAVIGATION_SPEED_MIN_MPS && vy <= NAVIGATION_SPEED_MAX_MPS))
        return 0;
    /* 来源f48c3da：旧版拒收非零vz；当前在#else按角速度单位校验，仍拒绝NaN/Inf。 */
#if 0
    if (!(vz >= -NAVIGATION_RESERVED_VZ_ABS_LIMIT && vz <= NAVIGATION_RESERVED_VZ_ABS_LIMIT))
#else
    float wz_deg_s = vz * 57.2957795f;
    if (!(wz_deg_s >= -CHASSIS_FOLLOW_MAX_WZ_DEG_S && wz_deg_s <= CHASSIS_FOLLOW_MAX_WZ_DEG_S))
#endif
        return 0;

    return 1;
}

/**
 * @brief 重置流式解析器状态
 */
static void NavigationResetParser(void)
{
    navigation_parse_idx = 0;
}

/**
 * @brief 校验失败后重新同步帧头
 *
 * @note 当前buffer中可能包含下一帧的0xA5, 因此失败后不直接全部丢弃,
 *       而是从已收数据中查找下一个帧头, 提高抗粘包/错帧能力.
 */
static void NavigationResyncParser(void)
{
    for (uint8_t i = 1; i < NAVIGATION_FRAME_SIZE; i++)
    {
        if (navigation_parse_buf[i] == NAVIGATION_FRAME_HEADER)
        {
            uint8_t remain_len = NAVIGATION_FRAME_SIZE - i;

            memmove(navigation_parse_buf, &navigation_parse_buf[i], remain_len);
            navigation_parse_idx = remain_len;
            return;
        }
    }

    NavigationResetParser();
}

/**
 * @brief 接受一帧合法导航数据并更新对外数据缓存
 *
 * @note 只有完整通过帧头、checksum、速度范围检查的帧才会喂daemon.
 */
static void NavigationAcceptFrame(const uint8_t *packet, float vx, float vy, float vz, uint16_t checksum)
{
    uint32_t now_ms = HAL_GetTick();
    (void)NavigationCommandFresh(now_ms); // 即使期间未被CMD读取，也记录长间隔内发生的超时。
    navigation_ctrl[NAVIGATION_LAST] = navigation_ctrl[NAVIGATION_TEMP];

    navigation_ctrl[NAVIGATION_TEMP].vx = vx;
    navigation_ctrl[NAVIGATION_TEMP].vy = vy;
    navigation_ctrl[NAVIGATION_TEMP].vz = vz;
    navigation_ctrl[NAVIGATION_TEMP].checksum = checksum;
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_OK;
    navigation_ctrl[NAVIGATION_TEMP].frame_count = ++navigation_frame_count;
    navigation_ctrl[NAVIGATION_TEMP].error_count = navigation_error_count;

    /* 0ms同样是合法接收时刻；仅完整合法帧更新命令时间与过期锁存。 */
    navigation_debug.interval_ms = navigation_debug.has_valid_frame ? now_ms - navigation_debug.last_valid_ms : 0;
    navigation_debug.last_valid_ms = now_ms;
    navigation_debug.command = navigation_ctrl[NAVIGATION_TEMP];
    navigation_debug.has_valid_frame = 1;
    navigation_command_expired = 0;

    (void)packet;
    DaemonReload(navigation_daemon_instance);
}

/**
 * @brief 解析一帧完整的导航控制帧
 *
 * @param packet ROS上位机发送的控制帧
 * @return uint8_t
 */
static uint8_t NavigationDecodeFrame(const uint8_t *packet)
{
    uint16_t checksum_calc;
    uint16_t checksum_recv;
    float vx;
    float vy;
    float vz;

    if (packet[0] != NAVIGATION_FRAME_HEADER)
    {
        NavigationSetError(NAVIGATION_STATUS_FRAME_ERROR);
        return 0;
    }

    checksum_calc = NavigationCalcChecksum(packet);
    checksum_recv = NavigationReadU16LE(&packet[13]);
    if (checksum_calc != checksum_recv)
    {
        NavigationSetError(NAVIGATION_STATUS_CHECKSUM_ERROR);
        return 0;
    }

    vx = NavigationReadFloatLE(&packet[1]);
    vy = NavigationReadFloatLE(&packet[5]);
    vz = NavigationReadFloatLE(&packet[9]);
    if (!NavigationSpeedIsLegal(vx, vy, vz))
    {
        NavigationSetError(NAVIGATION_STATUS_ILLEGAL_CMD);
        return 0;
    }

    NavigationAcceptFrame(packet, vx, vy, vz, checksum_recv);
    return 1;
}

/**
 * @brief 校验失败后重新同步帧头
 *
 * @note 当前buffer中可能包含下一帧的0xA5, 因此失败后不直接全部丢弃,
 *       而是从已收数据中查找下一个帧头, 提高抗粘包/错帧能力.
 */
static void NavigationParseByte(uint8_t data)
{
    if (navigation_parse_idx == 0)
    {
        if (data != NAVIGATION_FRAME_HEADER)
        {
            NavigationSetError(NAVIGATION_STATUS_FRAME_ERROR);
            return;
        }
    }

    navigation_parse_buf[navigation_parse_idx++] = data;

    if (navigation_parse_idx < NAVIGATION_FRAME_SIZE)
        return;

    if (NavigationDecodeFrame(navigation_parse_buf))
        NavigationResetParser();
    else
        NavigationResyncParser();
}

/**
 * @brief 导航串口接收回调
 *
 */
static void NavigationRxCallback(void)
{
    uint16_t recv_len = navigation_usart_instance->recv_len;

    if (recv_len == 0 || recv_len > NAVIGATION_RX_BUFFER_SIZE)
    {
        NavigationSetError(NAVIGATION_STATUS_LENGTH_ERROR);
        NavigationResetParser();
        return;
    }

    for (uint16_t i = 0; i < recv_len; i++)
        NavigationParseByte(navigation_usart_instance->recv_buff[i]);
}

/**
 * @brief 导航串口离线/超时回调函数
 *
 * @param id
 */
static void NavigationLostCallback(void *id)
{
    (void)id;
    /* 来源d8132b8：旧回调清空新命令、重置解析并重启UART，可能覆盖刚来的合法帧。
     * 当前实现只在临界区按时间戳复查；串口硬件错误仍由BSP错误回调处理。 */
#if 0
    memset(navigation_ctrl, 0, sizeof(navigation_ctrl));
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_TIMEOUT;
    navigation_ctrl[NAVIGATION_LAST].status = NAVIGATION_STATUS_TIMEOUT;
    NavigationResetParser();
    USARTServiceInit(navigation_usart_instance);
    LOGWARNING("[navigation] navigation usart lost");
#else
    taskENTER_CRITICAL();
    (void)NavigationCommandFresh(HAL_GetTick());
    taskEXIT_CRITICAL();
#endif
}


/**
 * @brief 初始化导航USART模块并注册daemon
 *
 * @param navigation_usart_handle 导航通信使用的USART句柄, 当前为USART1
 * @return Navigation_Ctrl_s* 导航数据双缓冲指针
 */
Navigation_Ctrl_s *NavigationUSARTInit(UART_HandleTypeDef *navigation_usart_handle)
{
    USART_Init_Config_s conf;

    memset(navigation_ctrl, 0, sizeof(navigation_ctrl));
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_OFFLINE;
    navigation_ctrl[NAVIGATION_LAST].status = NAVIGATION_STATUS_OFFLINE;

    conf.module_callback = NavigationRxCallback;
    memset(&navigation_debug, 0, sizeof(navigation_debug));
    navigation_command_expired = 0;
    conf.usart_handle = navigation_usart_handle;
    conf.recv_buff_size = NAVIGATION_RX_BUFFER_SIZE;
    navigation_usart_instance = USARTRegister(&conf);
    if(!navigation_usart_instance)return NULL;

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = NAVIGATION_OFFLINE_RELOAD_COUNT,
        .callback = NavigationLostCallback,
        .owner_id = NULL,
    };
    navigation_daemon_instance = DaemonRegister(&daemon_conf);
    NSECheckTask(navigation_daemon_instance);

    osThreadDef(nav_referee_tx, NavigationRefereeTxTask, osPriorityBelowNormal, 0, 256);
    /* 来源d740767：当前仅接收导航数据，停用真假裁判回传；接收仍由上方USARTRegister注册。 */
    // NSECheckTask(osThreadCreate(osThread(nav_referee_tx), NULL));
    (void)osThread(nav_referee_tx); // 保留任务定义供对照，避免未使用警告；不启动发送任务。

    navigation_init_flag = 1;
    return navigation_ctrl;
}

uint8_t NavigationUSARTIsOnline(void)
{
    /* 来源d8132b8旧daemon门保留；当前命令有效性统一使用原子快照与100ms年龄。 */
#if 0
    if (navigation_init_flag)
        return DaemonIsOnline(navigation_daemon_instance);
    return 0;
#else
    Navigation_Ctrl_s command;
    return NavigationUSARTGetCommand(&command);
#endif
}


/**
 * @brief 获取当前导航串口modules的状态
 *
 * @return Navigation_Status_e
 */
Navigation_Status_e NavigationUSARTGetStatus(void)
{
    return navigation_ctrl[NAVIGATION_TEMP].status;
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#include "navigation_usart.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "bsp_log.h"
#include "string.h"
#include "rm_referee.h"
#include "cmsis_os.h"
#include <float.h>

_Static_assert(sizeof(float) == 4, "referee protocol requires float32");

static Navigation_Ctrl_s navigation_ctrl[2];
static uint8_t navigation_init_flag = 0;

static USARTInstance *navigation_usart_instance;
static DaemonInstance *navigation_daemon_instance;

static uint8_t navigation_parse_buf[NAVIGATION_FRAME_SIZE];
static uint8_t navigation_parse_idx = 0;
static uint32_t navigation_frame_count = 0;
static uint32_t navigation_error_count = 0;

static void NavigationRefereeTxTask(void const *argument)
{
    Navigation_Referee_Status_s status;
    uint8_t frame[NAVIGATION_REFEREE_FRAME_SIZE];
    (void)argument;

    for (;;)
    {
        if (RefereeGetNavigationStatus(&status) && NavigationEncodeRefereeFrame(&status, frame))
            (void)HAL_UART_Transmit(navigation_usart_instance->usart_handle,
                                    frame, NAVIGATION_REFEREE_FRAME_SIZE, 10);
        osDelay(100); // 10 Hz; transmit from task context, never from the referee RX interrupt
    }
}

uint8_t NavigationEncodeRefereeFrame(const Navigation_Referee_Status_s *status,
                                     uint8_t frame[NAVIGATION_REFEREE_FRAME_SIZE])
{
    uint32_t hp_bits;

    if (status == NULL || frame == NULL || !(status->hp >= 0.0f && status->hp <= FLT_MAX))
        return 0;

    memset(frame, 0, NAVIGATION_REFEREE_FRAME_SIZE);
    frame[0] = NAVIGATION_REFEREE_FRAME_HEADER;
    frame[14] = status->is_recover != 0;
    frame[15] = status->self_status != 0;
    frame[16] = status->zone_status;
    frame[17] = status->is_defence != 0;
    memcpy(&hp_bits, &status->hp, sizeof(hp_bits));
    frame[18] = (uint8_t)hp_bits;
    frame[19] = (uint8_t)(hp_bits >> 8);
    frame[20] = (uint8_t)(hp_bits >> 16);
    frame[21] = (uint8_t)(hp_bits >> 24);
    return 1;
}


/**
 * @brief 按协议计算校验和: 前13字节逐字节累加为uint16_t
 *
 * @param packet 控制帧
 * @return uint16_t
 */
static uint16_t NavigationCalcChecksum(const uint8_t *packet)
{
    uint16_t checksum = 0;

    for (uint8_t i = 0; i < NAVIGATION_CHECKSUM_CALC_LEN; i++)
        checksum += packet[i];

    return checksum;
}

/**
 * @brief 按小端格式读取uint16_t
 *
 * @param data 指向低字节在前的2字节数据
 * @return uint16_t 解析后的16位无符号数
 */
static uint16_t NavigationReadU16LE(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

/**
 * @brief 按小端格式读取float32
 *
 * @note STM32和ROS端当前均按IEEE754 float32传输, 这里避免直接强转导致非对齐访问风险.
 *
 * @param data 指向低字节在前的4字节数据
 * @return float 解析后的浮点数
 */
static float NavigationReadFloatLE(const uint8_t *data)
{
    uint32_t raw = (uint32_t)data[0] |
                   ((uint32_t)data[1] << 8) |
                   ((uint32_t)data[2] << 16) |
                   ((uint32_t)data[3] << 24);
    float value;

    memcpy(&value, &raw, sizeof(value));
    return value;
}

/**
 * @brief 记录解析错误状态
 *
 * @note 错误帧不会更新vx/vy, 只更新状态和错误计数, 防止非法数据进入控制链路.
 */
static void NavigationSetError(Navigation_Status_e status)
{
    navigation_ctrl[NAVIGATION_TEMP].status = status;
    navigation_ctrl[NAVIGATION_TEMP].error_count = ++navigation_error_count;
}

/**
 * @brief 检查速度字段是否合法
 *
 * @note 协议中vx/vy范围为-2.5~2.5 m/s, vz为预留字段, 当前要求接近0.
 */
static uint8_t NavigationSpeedIsLegal(float vx, float vy, float vz)
{
    if (!(vx >= NAVIGATION_SPEED_MIN_MPS && vx <= NAVIGATION_SPEED_MAX_MPS))
        return 0;
    if (!(vy >= NAVIGATION_SPEED_MIN_MPS && vy <= NAVIGATION_SPEED_MAX_MPS))
        return 0;
    if (!(vz >= -NAVIGATION_RESERVED_VZ_ABS_LIMIT && vz <= NAVIGATION_RESERVED_VZ_ABS_LIMIT))
        return 0;

    return 1;
}

/**
 * @brief 重置流式解析器状态
 */
static void NavigationResetParser(void)
{
    navigation_parse_idx = 0;
}

/**
 * @brief 校验失败后重新同步帧头
 *
 * @note 当前buffer中可能包含下一帧的0xA5, 因此失败后不直接全部丢弃,
 *       而是从已收数据中查找下一个帧头, 提高抗粘包/错帧能力.
 */
static void NavigationResyncParser(void)
{
    for (uint8_t i = 1; i < NAVIGATION_FRAME_SIZE; i++)
    {
        if (navigation_parse_buf[i] == NAVIGATION_FRAME_HEADER)
        {
            uint8_t remain_len = NAVIGATION_FRAME_SIZE - i;

            memmove(navigation_parse_buf, &navigation_parse_buf[i], remain_len);
            navigation_parse_idx = remain_len;
            return;
        }
    }

    NavigationResetParser();
}

/**
 * @brief 接受一帧合法导航数据并更新对外数据缓存
 *
 * @note 只有完整通过帧头、checksum、速度范围检查的帧才会喂daemon.
 */
static void NavigationAcceptFrame(const uint8_t *packet, float vx, float vy, float vz, uint16_t checksum)
{
    navigation_ctrl[NAVIGATION_LAST] = navigation_ctrl[NAVIGATION_TEMP];

    navigation_ctrl[NAVIGATION_TEMP].vx = vx;
    navigation_ctrl[NAVIGATION_TEMP].vy = vy;
    navigation_ctrl[NAVIGATION_TEMP].vz = vz;
    navigation_ctrl[NAVIGATION_TEMP].checksum = checksum;
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_OK;
    navigation_ctrl[NAVIGATION_TEMP].frame_count = ++navigation_frame_count;
    navigation_ctrl[NAVIGATION_TEMP].error_count = navigation_error_count;

    (void)packet;
    DaemonReload(navigation_daemon_instance);
}

/**
 * @brief 解析一帧完整的导航控制帧
 *
 * @param packet ROS上位机发送的控制帧
 * @return uint8_t
 */
static uint8_t NavigationDecodeFrame(const uint8_t *packet)
{
    uint16_t checksum_calc;
    uint16_t checksum_recv;
    float vx;
    float vy;
    float vz;

    if (packet[0] != NAVIGATION_FRAME_HEADER)
    {
        NavigationSetError(NAVIGATION_STATUS_FRAME_ERROR);
        return 0;
    }

    checksum_calc = NavigationCalcChecksum(packet);
    checksum_recv = NavigationReadU16LE(&packet[13]);
    if (checksum_calc != checksum_recv)
    {
        NavigationSetError(NAVIGATION_STATUS_CHECKSUM_ERROR);
        return 0;
    }

    vx = NavigationReadFloatLE(&packet[1]);
    vy = NavigationReadFloatLE(&packet[5]);
    vz = NavigationReadFloatLE(&packet[9]);
    if (!NavigationSpeedIsLegal(vx, vy, vz))
    {
        NavigationSetError(NAVIGATION_STATUS_ILLEGAL_CMD);
        return 0;
    }

    NavigationAcceptFrame(packet, vx, vy, vz, checksum_recv);
    return 1;
}

/**
 * @brief 校验失败后重新同步帧头
 *
 * @note 当前buffer中可能包含下一帧的0xA5, 因此失败后不直接全部丢弃,
 *       而是从已收数据中查找下一个帧头, 提高抗粘包/错帧能力.
 */
static void NavigationParseByte(uint8_t data)
{
    if (navigation_parse_idx == 0)
    {
        if (data != NAVIGATION_FRAME_HEADER)
        {
            NavigationSetError(NAVIGATION_STATUS_FRAME_ERROR);
            return;
        }
    }

    navigation_parse_buf[navigation_parse_idx++] = data;

    if (navigation_parse_idx < NAVIGATION_FRAME_SIZE)
        return;

    if (NavigationDecodeFrame(navigation_parse_buf))
        NavigationResetParser();
    else
        NavigationResyncParser();
}

/**
 * @brief 导航串口接收回调
 *
 */
static void NavigationRxCallback(void)
{
    uint16_t recv_len = navigation_usart_instance->recv_len;

    if (recv_len == 0 || recv_len > NAVIGATION_RX_BUFFER_SIZE)
    {
        NavigationSetError(NAVIGATION_STATUS_LENGTH_ERROR);
        NavigationResetParser();
        return;
    }

    for (uint16_t i = 0; i < recv_len; i++)
        NavigationParseByte(navigation_usart_instance->recv_buff[i]);
}

/**
 * @brief 导航串口离线/超时回调函数
 *
 * @param id
 */
static void NavigationLostCallback(void *id)
{
    (void)id;
    memset(navigation_ctrl, 0, sizeof(navigation_ctrl));
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_TIMEOUT;
    navigation_ctrl[NAVIGATION_LAST].status = NAVIGATION_STATUS_TIMEOUT;
    NavigationResetParser();
    USARTServiceInit(navigation_usart_instance);
    LOGWARNING("[navigation] navigation usart lost");
}


/**
 * @brief 初始化导航USART模块并注册daemon
 *
 * @param navigation_usart_handle 导航通信使用的USART句柄, 当前为USART1
 * @return Navigation_Ctrl_s* 导航数据双缓冲指针
 */
Navigation_Ctrl_s *NavigationUSARTInit(UART_HandleTypeDef *navigation_usart_handle)
{
    USART_Init_Config_s conf;

    memset(navigation_ctrl, 0, sizeof(navigation_ctrl));
    navigation_ctrl[NAVIGATION_TEMP].status = NAVIGATION_STATUS_OFFLINE;
    navigation_ctrl[NAVIGATION_LAST].status = NAVIGATION_STATUS_OFFLINE;

    conf.module_callback = NavigationRxCallback;
    conf.usart_handle = navigation_usart_handle;
    conf.recv_buff_size = NAVIGATION_RX_BUFFER_SIZE;
    navigation_usart_instance = USARTRegister(&conf);

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = NAVIGATION_OFFLINE_RELOAD_COUNT,
        .callback = NavigationLostCallback,
        .owner_id = NULL,
    };
    navigation_daemon_instance = DaemonRegister(&daemon_conf);

    osThreadDef(nav_referee_tx, NavigationRefereeTxTask, osPriorityBelowNormal, 0, 256);
    (void)osThreadCreate(osThread(nav_referee_tx), NULL);

    navigation_init_flag = 1;
    return navigation_ctrl;
}

uint8_t NavigationUSARTIsOnline(void)
{
    if (navigation_init_flag)
        return DaemonIsOnline(navigation_daemon_instance);
    return 0;
}


/**
 * @brief 获取当前导航串口modules的状态
 *
 * @return Navigation_Status_e
 */
Navigation_Status_e NavigationUSARTGetStatus(void)
{
    return navigation_ctrl[NAVIGATION_TEMP].status;
}
#endif
