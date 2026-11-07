#include "navigation_usart.h"
#include "runtime_support.h"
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
    if(!navigation_usart_instance)return NULL;

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = NAVIGATION_OFFLINE_RELOAD_COUNT,
        .callback = NavigationLostCallback,
        .owner_id = NULL,
    };
    navigation_daemon_instance = DaemonRegister(&daemon_conf);

    osThreadDef(nav_referee_tx, NavigationRefereeTxTask, osPriorityBelowNormal, 0, 256);
    NSECheckTask(osThreadCreate(osThread(nav_referee_tx), NULL));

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
