/**
 * @file master_process.c
 * @brief Fixed-frame vision communication module.
 */
#include "master_process.h"
#include "vision_crc.h"
#include "daemon.h"
#include "bsp_log.h"
#include "general_def.h"
#include "ins_task.h"
#include "gimbal_frame.h"
#include "robot_def.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#if defined(VISION_USE_VCP)
#include "bsp_usb.h"
#endif

static Vision_Recv_Data_s vision_recv_data;
static Vision_Send_s vision_send_data;
#if defined(VISION_USE_UART)
static USARTInstance *vision_usart_instance;
static uint8_t vision_uart_tx_buffer[VISION_SEND_SIZE];
#endif
static DaemonInstance *vision_daemon_instance;

#if defined(VISION_USE_VCP)
static uint8_t *vision_usb_rx_buffer;
static uint8_t vision_usb_rx_frame[VISION_RECV_SIZE];
static uint16_t vision_usb_rx_frame_len;
static volatile uint8_t vision_usb_tx_busy;
/* USB OTG FS 以 4 字节字写 FIFO，43 字节会被向上取整成 44 字节读取；
 * 发送缓存补齐到 4 字节边界，避免 USB_WritePacket 越界读 1 字节。
 * 实际仍只发送 VISION_SEND_SIZE 字节，线协议不变。 */
#define VISION_USB_TX_BUF_SIZE ((VISION_SEND_SIZE + 3u) & ~3u)
static uint8_t vision_usb_tx_buffer[VISION_USB_TX_BUF_SIZE];
#endif

/*
 * 视觉接收数据由串口回调写入、控制任务读取，两者可能同时运行。
 * vision_data_seq 是一个“顺序锁”：
 *   偶数：当前没有写操作，数据可以读取；
 *   奇数：回调正在写入，读取方必须等待并重试。
 * vision_frame_id 每成功解析一帧加1，控制任务据此判断是不是新视觉帧。
 */
static volatile uint32_t vision_data_seq;
static volatile uint32_t vision_frame_id;
static Vision_Fire_Event_s vision_fire_event;
static volatile uint32_t vision_rx_tick_ms; /* eabc876：有效帧实际接收时的HAL tick。 */

volatile uint32_t vision_debug_rx_callback_cnt;
volatile uint32_t vision_debug_header_fail_cnt;
volatile uint32_t vision_debug_crc_fail_cnt;
volatile uint32_t vision_debug_mode_fail_cnt;
volatile uint32_t vision_debug_value_fail_cnt;
volatile uint32_t vision_debug_overflow_cnt;
volatile uint32_t vision_debug_parse_ok_cnt;
volatile uint8_t vision_debug_last_header;
volatile uint8_t vision_debug_last_flags;
volatile uint8_t vision_debug_last_mode;
volatile float vision_debug_last_x;
volatile float vision_debug_last_y;
volatile float vision_debug_last_z;
volatile float vision_debug_last_yaw;
volatile uint32_t vision_debug_tx_attempt_cnt;
volatile uint32_t vision_debug_tx_send_cnt;
volatile uint32_t vision_debug_tx_busy_skip_cnt;
volatile uint32_t vision_debug_tx_null_skip_cnt;

static float VisionWireAngleToDegree(float value)
{
    return VISION_SP_WIRE_ANGLE_IS_RAD ? value * RAD_2_DEGREE : value;
}

/* Packed wire floats may start at offsets 3, 7, ... . Copy byte-wise into an
 * aligned local before any FPU operation or return to control code. */
static float VisionReadPackedFloat(const void *address)
{
    float value;
    const volatile uint8_t *src = (const volatile uint8_t *)address;
    uint8_t *dst = (uint8_t *)&value;

    /* 线帧中的 float 可能从任意字节偏移开始；复制到本地对齐变量后，
     * 后续的角度换算才会使用安全的 FPU 访问。 */
    for (uint8_t i = 0u; i < sizeof(value); ++i)
        dst[i] = src[i];
    return value;
}

static uint8_t VisionAngleValueValid(float value)
{
    return (value == value && value > -1000.0f && value < 1000.0f) ? 1u : 0u;
}

/*
 * Vision_Send_s 是 1 字节紧凑排列的线协议结构体，q 位于偏移 3，
 * 不是 4 字节对齐地址。只能按字节写入 packed float，不能把它直接
 * 传给使用 VFP vstr 指令的 EularAngleToQuaternion()。
 */
static void VisionWritePackedFloat(void *address, float value)
{
    volatile uint8_t *dst = (volatile uint8_t *)address;
    const uint8_t *src = (const uint8_t *)&value;

    /* Vision_Send_s 使用 #pragma pack(1)，不能对 packed 成员做 float* 写入。
     * 逐字节写入保留 43 字节线协议布局，也不会触发 Cortex-M4 未对齐 HardFault。 */
    for (uint8_t i = 0u; i < sizeof(value); ++i)
        dst[i] = src[i];
}

static void VisionWritePackedU16(void *address, uint16_t value)
{
    volatile uint8_t *dst = (volatile uint8_t *)address;
    dst[0] = (uint8_t)(value & 0xffu);
    dst[1] = (uint8_t)(value >> 8);
}

static uint8_t VisionModeToWireMode(Work_Mode_e work_mode)
{
    switch (work_mode)
    {
    case VISION_MODE_AIM:
        return VISION_SP_MODE_AIM;
    case VISION_MODE_SMALL_BUFF:
        return VISION_SP_MODE_SMALL_BUFF;
    case VISION_MODE_BIG_BUFF:
        return VISION_SP_MODE_BIG_BUFF;
    default:
        return VISION_SP_MODE_IDLE;
    }
}

static void VisionCommitFrame(const uint8_t *data)
{
    Vision_Recv_Data_s parsed;

    parsed.mode = data[2];
    parsed.yaw = VisionReadPackedFloat(data + 3u);
    parsed.yaw_vel = VisionReadPackedFloat(data + 7u);
    parsed.yaw_acc = VisionReadPackedFloat(data + 11u);
    parsed.pitch = VisionReadPackedFloat(data + 15u);
    parsed.pitch_vel = VisionReadPackedFloat(data + 19u);
    parsed.pitch_acc = VisionReadPackedFloat(data + 23u);
    if (parsed.mode > VISION_RX_MODE_CONTROL_AND_FIRE)
    {
        vision_debug_mode_fail_cnt++;
        return;
    }
    if (!VisionAngleValueValid(parsed.yaw) || !VisionAngleValueValid(parsed.yaw_vel) ||
        !VisionAngleValueValid(parsed.yaw_acc) || !VisionAngleValueValid(parsed.pitch) ||
        !VisionAngleValueValid(parsed.pitch_vel) || !VisionAngleValueValid(parsed.pitch_acc))
    {
        vision_debug_value_fail_cnt++;
        return;
    }

    uint32_t rx_tick_ms = HAL_GetTick();
    vision_data_seq++;
    __DMB();
    /* 来源d27cb77只保留最新mode，单帧2会被1覆盖；现将上升沿与帧一起提交。
     * 非法帧在上方返回，既不触发事件，也不能把持续2重新武装。 */
    if (parsed.mode == VISION_RX_MODE_CONTROL_AND_FIRE &&
        vision_recv_data.mode != VISION_RX_MODE_CONTROL_AND_FIRE)
    {
        if (++vision_fire_event.sequence == 0u)
            ++vision_fire_event.sequence;
        vision_fire_event.rx_tick_ms = rx_tick_ms;
    }
    vision_recv_data.mode = parsed.mode;
    vision_recv_data.yaw = VisionWireAngleToDegree(parsed.yaw);
    vision_recv_data.yaw_vel = VisionWireAngleToDegree(parsed.yaw_vel);
    vision_recv_data.yaw_acc = VisionWireAngleToDegree(parsed.yaw_acc);
    vision_recv_data.pitch = VisionWireAngleToDegree(parsed.pitch);
    vision_recv_data.pitch_vel = VisionWireAngleToDegree(parsed.pitch_vel);
    vision_recv_data.pitch_acc = VisionWireAngleToDegree(parsed.pitch_acc);

    vision_debug_parse_ok_cnt++;
    vision_frame_id++;
    vision_rx_tick_ms = rx_tick_ms;
    vision_debug_last_mode = parsed.mode;
    vision_debug_last_x = vision_recv_data.yaw;
    vision_debug_last_y = vision_recv_data.pitch;
    vision_debug_last_z = vision_recv_data.yaw_vel;
    vision_debug_last_yaw = vision_recv_data.yaw;
    __DMB();
    vision_data_seq++;

    if (vision_daemon_instance != NULL)
        DaemonReload(vision_daemon_instance);
}

static void VisionDecodeFrame(uint8_t *data)
{
    vision_debug_rx_callback_cnt++;
    vision_debug_last_header = data[0];
    vision_debug_last_flags = data[1];

    if (data[0] != VISION_SP_HEAD_0 || data[1] != VISION_SP_HEAD_1)
    {
        vision_debug_header_fail_cnt++;
        return;
    }

    if (!Vision_Verify_CRC16_Check_Sum(data, sizeof(Vision_Recv_s)))
    {
        vision_debug_crc_fail_cnt++;
        return;
    }

    VisionCommitFrame(data);
}

#if defined(VISION_USE_UART)
static void VisionDecodeCallback(void)
{
    if (vision_usart_instance != NULL)
        VisionDecodeFrame(vision_usart_instance->recv_buff);
}
#endif

#if defined(VISION_USE_VCP)
static void VisionUSBResetCallback(void)
{
    /* 仅由CDC初始化/端点关闭后的释放回调调用，不能按视觉超时强清在途发送。 */
    vision_usb_tx_busy = 0u;
    vision_usb_rx_frame_len = 0u;
}

static void VisionUSBTransmitCallback(uint16_t sent_len)
{
    (void)sent_len;
    vision_usb_tx_busy = 0;
}

static void VisionUSBDecodeCallback(uint16_t recv_len)
{
    for (uint16_t i = 0u; i < recv_len; ++i)
    {
        uint8_t byte = vision_usb_rx_buffer[i];

        /* USB CDC是字节流，一次回调可能是半帧、整帧或多帧。 */
        if (vision_usb_rx_frame_len == 0u)
        {
            if (byte == VISION_SP_HEAD_0)
                vision_usb_rx_frame[vision_usb_rx_frame_len++] = byte;
            continue;
        }

        if (vision_usb_rx_frame_len == 1u && byte != VISION_SP_HEAD_1)
        {
            vision_usb_rx_frame_len = (byte == VISION_SP_HEAD_0) ? 1u : 0u;
            if (vision_usb_rx_frame_len == 1u)
                vision_usb_rx_frame[0] = byte;
            continue;
        }

        vision_usb_rx_frame[vision_usb_rx_frame_len++] = byte;
        if (vision_usb_rx_frame_len == VISION_RECV_SIZE)
        {
            VisionDecodeFrame(vision_usb_rx_frame);
            vision_usb_rx_frame_len = 0u;
        }
    }
}
#endif

static void VisionOfflineCallback(void *id)
{
    (void)id;
    /* 来源a61df64：原实现在Daemon任务上下文无锁递增vision_data_seq及清零vision_usb_rx_frame_len，
     * 与OTG_FS_IRQn(优先级5)内VisionCommitFrame/VisionUSBDecodeCallback构成双写者竞态，
     * 可使vision_data_seq卡死在奇数导致StartROBOTTASK永久自旋；当前使用临界区互斥，见#else。 */
#if 0
    // 清空数据也是一次写操作，同样使用顺序锁保护，避免控制任务复制到半清空的数据。
    vision_data_seq++;
    __DMB();
    memset(&vision_recv_data, 0, sizeof(vision_recv_data));
    __DMB();
    vision_data_seq++;

    #if defined(VISION_USE_UART)
    if (vision_usart_instance != NULL)
        USARTServiceInit(vision_usart_instance);
    #else
    vision_usb_rx_frame_len = 0u;
    #endif
#else
    taskENTER_CRITICAL();
    vision_data_seq++;
    __DMB();
    memset(&vision_recv_data, 0, sizeof(vision_recv_data));
    __DMB();
    vision_data_seq++;
    #if !defined(VISION_USE_UART)
    vision_usb_rx_frame_len = 0u;
    #endif
    taskEXIT_CRITICAL();

    #if defined(VISION_USE_UART)
    if (vision_usart_instance != NULL)
        USARTServiceInit(vision_usart_instance);
    #endif
#endif

    LOGWARNING("[vision] vision offline, restart communication.");
}

Vision_Recv_Data_s *VisionInit(void *comm_handle)
{
    memset(&vision_recv_data, 0, sizeof(vision_recv_data));
    memset(&vision_send_data, 0, sizeof(vision_send_data));
    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;

#if defined(VISION_USE_UART)
    USART_Init_Config_s conf;
    conf.module_callback = VisionDecodeCallback;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = (UART_HandleTypeDef *)comm_handle;
    vision_usart_instance = USARTRegister(&conf);
#elif defined(VISION_USE_VCP)
    USB_Init_Config_s conf = {
        .tx_cbk = VisionUSBTransmitCallback,
        .rx_cbk = VisionUSBDecodeCallback,
        .reset_cbk = VisionUSBResetCallback,
    };
    vision_usb_rx_frame_len = 0u;
    vision_usb_tx_busy = 0u;
    vision_usb_rx_buffer = USBInit(conf);
#else
#error "Define exactly one of VISION_USE_UART or VISION_USE_VCP"
#endif

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 30, // DaemonTask 100Hz: 300ms without valid frames means vision offline.
        .callback = VisionOfflineCallback,
#if defined(VISION_USE_UART)
        .owner_id = vision_usart_instance,
#else
        .owner_id = NULL,
#endif
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &vision_recv_data;
}

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, float bullet_speed)
{
    (void)enemy_color;

    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;
    vision_send_data.mode = VisionModeToWireMode(work_mode);
    if (!(bullet_speed >= 1.0f && bullet_speed <= 60.0f))
        bullet_speed = VISION_DEFAULT_BULLET_SPEED_MPS;
    VisionWritePackedFloat(&vision_send_data.bullet_speed, bullet_speed);

    /* 当前工程没有累计发弹计数，先发送0，待发射模块提供真实计数。 */
    VisionWritePackedU16(&vision_send_data.bullet_count, 0u);
}

static uint8_t VisionQuaternionValid(const float quaternion[4])
{
    float norm2 = 0.0f;

    if (quaternion == NULL)
        return 0u;
    /* 先拒绝 NaN/Inf 和明显失控的分量，再检查模长，避免垃圾姿态进入视觉。 */
    for (uint8_t i = 0u; i < 4u; ++i)
    {
        if (!(quaternion[i] == quaternion[i]) || quaternion[i] > 2.0f || quaternion[i] < -2.0f)
            return 0u;
        norm2 += quaternion[i] * quaternion[i];
    }
    return norm2 > 0.5f && norm2 < 1.5f;
}

/**
 * @brief 打印实际写入 43 字节上行帧的 q 字段。
 *
 * q 位于 packed 帧的偏移 3，不能直接把成员当作 float* 读取；这里使用
 * VisionReadPackedFloat() 从最终发送结构体逐字节读回，RTT 看到的就是
 * 即将复制到 USB/UART DMA 缓冲区的协议值。每 50 次调用打印一次，500 Hz 下约 10 Hz
 * （200 Hz 周期时为每 20 次，旧实现保留于下方 #if 0），
 * 避免日志输出阻塞 RobotCMDTask。浮点数统一经过 Float2Str() 转换。
 */
static void VisionDebugLogTxQuaternion(uint8_t source_valid)
{
    static uint8_t log_divider;
    static char q0_str[16], q1_str[16], q2_str[16], q3_str[16], norm2_str[16];
    static char yaw_str[16], pitch_str[16], yaw_vel_str[16], pitch_vel_str[16];
    float wire_q[4];
    float norm2 = 0.0f;

#if 0 /* 7e38d39 */
    if (++log_divider < 20u)
        return;
#else
    /* T6-gimbal-500hz：控制任务 500 Hz 下每 50 次打印一次维持约 10 Hz，避免 RTT 日志刷频挤占 2 ms 周期。 */
    if (++log_divider < 50u)
        return;
#endif
    log_divider = 0u;

    for (uint8_t i = 0u; i < 4u; ++i)
    {
        wire_q[i] = VisionReadPackedFloat(&vision_send_data.q[i]);
        norm2 += wire_q[i] * wire_q[i];
    }

    Float2Str(q0_str, wire_q[0]);
    Float2Str(q1_str, wire_q[1]);
    Float2Str(q2_str, wire_q[2]);
    Float2Str(q3_str, wire_q[3]);
    Float2Str(norm2_str, norm2);
    Float2Str(yaw_str, VisionReadPackedFloat(&vision_send_data.yaw));
    Float2Str(pitch_str, VisionReadPackedFloat(&vision_send_data.pitch));
    Float2Str(yaw_vel_str, VisionReadPackedFloat(&vision_send_data.yaw_vel));
    Float2Str(pitch_vel_str, VisionReadPackedFloat(&vision_send_data.pitch_vel));
    LOGINFO("[VISION_TX_Q] src_ok=%u q0=%s q1=%s q2=%s q3=%s norm2=%s "
            "yaw_rad=%s pitch_rad=%s yaw_vel_rad=%s pitch_vel_rad=%s",
            (unsigned int)source_valid,
            q0_str, q1_str, q2_str, q3_str, norm2_str,
            yaw_str, pitch_str, yaw_vel_str, pitch_vel_str);
}

void VisionSetAltitude(float yaw, float pitch, float roll, float yaw_vel,
                       float pitch_vel, const float quaternion[4])
{
    float safe_quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    uint8_t source_valid = VisionQuaternionValid(quaternion);

    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;

    /* roll 没有独立线帧字段，完整横滚姿态由云台体->视觉世界系 q 表示。 */
    (void)roll;

    if (!VisionAngleValueValid(yaw))
        yaw = 0.0f;
    if (!VisionAngleValueValid(pitch))
        pitch = 0.0f;
    if (!VisionAngleValueValid(yaw_vel))
        yaw_vel = 0.0f;
    if (!VisionAngleValueValid(pitch_vel))
        pitch_vel = 0.0f;

    /* q 的协议顺序是 w、x、y、z。调用者必须已完成安装坐标转换；
     * 归一化后视觉端收到的模长稳定接近 1。 */
    if (source_valid)
    {
        float norm2 = 0.0f;
        for (uint8_t i = 0u; i < 4u; ++i)
            norm2 += quaternion[i] * quaternion[i];
        float inv_norm = 1.0f / sqrtf(norm2);
        for (uint8_t i = 0u; i < 4u; ++i)
            safe_quaternion[i] = quaternion[i] * inv_norm;
    }

    for (uint8_t i = 0u; i < 4u; ++i)
        VisionWritePackedFloat(&vision_send_data.q[i], safe_quaternion[i]);
    VisionWritePackedFloat(&vision_send_data.yaw, yaw * DEGREE_2_RAD);
    VisionWritePackedFloat(&vision_send_data.pitch, pitch * DEGREE_2_RAD);
    VisionWritePackedFloat(&vision_send_data.yaw_vel, yaw_vel * DEGREE_2_RAD);
    VisionWritePackedFloat(&vision_send_data.pitch_vel, pitch_vel * DEGREE_2_RAD);
    // 所有字段写完才打印，保证 q、角度、速度对应同一次发送姿态。
    VisionDebugLogTxQuaternion(source_valid);
}

void VisionSetIMUAltitude(const float imu_quaternion[4], const float imu_gyro[3])
{
    /* 自然对齐的局部数组供 FPU 使用；最终 packed 帧由旧接口逐字节写入。
     * 4+3+2 个 float，共 36 字节，不使用动态内存或大尺寸矩阵。 */
    float quaternion[4], angles[3], rates[2];
    int valid = GimbalFrameFromIMU(imu_quaternion, imu_gyro, quaternion, angles, rates);
    VisionSetAltitude(angles[0] * RAD_2_DEGREE, angles[1] * RAD_2_DEGREE,
                      angles[2] * RAD_2_DEGREE, rates[0] * RAD_2_DEGREE,
                      rates[1] * RAD_2_DEGREE, valid ? quaternion : NULL);
}

void VisionSend(void)
{
    vision_debug_tx_attempt_cnt++;

#if defined(VISION_USE_UART)
    if (vision_usart_instance == NULL)
    {
        vision_debug_tx_null_skip_cnt++;
        return;
    }

    if (vision_usart_instance->usart_handle->gState != HAL_UART_STATE_READY)
    {
        vision_debug_tx_busy_skip_cnt++;
        return;
    }

    /* 先快照到专用发送缓存，再在缓存上计算 CRC 并交给 DMA 发送：
     * CRC 永远基于“最终发出去的那份字节”计算，即使 vision_send_data 被
     * 其它任务/中断并发改写，也不会出现“CRC 在旧快照上算、payload 却是新快照”。 */
    memcpy(vision_uart_tx_buffer, &vision_send_data, sizeof(vision_uart_tx_buffer));
    Vision_Append_CRC16_Check_Sum(vision_uart_tx_buffer, sizeof(vision_uart_tx_buffer));
    vision_debug_tx_send_cnt++;
    USARTSend(vision_usart_instance, vision_uart_tx_buffer, sizeof(vision_uart_tx_buffer), USART_TRANSFER_DMA);
#else
    /* 来源63ec93d旧USB分支没有临界区；CDC会话复位可在置忙与提交之间
     * 打断并清忙，导致下一周期覆盖在途缓存。当前短临界区覆盖检查到提交。 */
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (vision_usb_tx_busy)
    {
        vision_debug_tx_busy_skip_cnt++;
        __set_PRIMASK(irq_mask);
        return;
    }

    /* 同样先快照到专用发送缓存，再在缓存上计算 CRC 并发送，保证 CRC 与
     * 实际发出的 payload 来自同一份字节。发送长度固定为 VISION_SEND_SIZE，
     * 不使用 sizeof(vision_usb_tx_buffer)，因为缓存被补齐到了 4 字节边界。 */
    memcpy(vision_usb_tx_buffer, &vision_send_data, VISION_SEND_SIZE);
    Vision_Append_CRC16_Check_Sum(vision_usb_tx_buffer, VISION_SEND_SIZE);
    vision_usb_tx_busy = 1u;
    uint8_t status = USBTransmit(vision_usb_tx_buffer, VISION_SEND_SIZE);
    if (status != USBD_OK)
        vision_usb_tx_busy = 0u;
    __set_PRIMASK(irq_mask);
    if (status != USBD_OK)
    {
        /* 来源63ec93d：vision_usb_tx_busy = 0u; 现移至上方临界区内。 */
        if (status == USBD_BUSY)
            vision_debug_tx_busy_skip_cnt++;
        else
            vision_debug_tx_null_skip_cnt++;
        return;
    }

    vision_debug_tx_send_cnt++;
#endif
}

uint8_t VisionIsOnline(void)
{
    if (vision_daemon_instance == NULL)
        return 0;

    return DaemonIsOnline(vision_daemon_instance);
}

uint8_t VisionGetSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id)
{
    return VisionGetTimedSnapshot(snapshot, frame_id, NULL);
}

uint8_t VisionGetFireSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                            uint32_t *rx_tick_ms, Vision_Fire_Event_s *fire_event)
{
    uint32_t seq_begin;
    uint32_t seq_end;
    uint32_t snapshot_frame_id;
    uint32_t snapshot_tick_ms;
    Vision_Fire_Event_s snapshot_fire_event;

    if (snapshot == NULL)
        return 0;

    /*
     * 读取步骤：
     * 1. 记录复制前的顺序号，奇数说明回调正在写，立即重试；
     * 2. 把视觉结构体和帧编号复制到本地；
     * 3. 再读一次顺序号；
     * 4. 两次顺序号相同且为偶数，说明复制期间没有回调修改数据，本次快照有效。
     */
    for (;;)
    {
        seq_begin = vision_data_seq;
        if (seq_begin & 1u)
            continue; // 奇数：写入尚未完成，不能复制
        __DMB();
        memcpy(snapshot, &vision_recv_data, sizeof(*snapshot));
        snapshot_frame_id = vision_frame_id;
        snapshot_tick_ms = vision_rx_tick_ms;
        snapshot_fire_event = vision_fire_event;
        __DMB();
        seq_end = vision_data_seq;
        if (seq_begin == seq_end && !(seq_end & 1u))
            break; // 复制前后顺序号未改变，本地快照是一整帧一致的数据
    }

    if (frame_id != NULL)
        *frame_id = snapshot_frame_id;
    if (rx_tick_ms != NULL)
        *rx_tick_ms = snapshot_tick_ms;
    if (fire_event != NULL)
        *fire_event = snapshot_fire_event;
    return 1;
}

uint8_t VisionGetTimedSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                             uint32_t *rx_tick_ms)
{
    return VisionGetFireSnapshot(snapshot, frame_id, rx_tick_ms, NULL);
}

/* 来源d27cb77：旧快照不带开火事件。停用，当前接口见上方。 */
#if 0 /* NSE_VISION_TIMED_WITHOUT_FIRE_D27CB77 */
uint8_t VisionGetTimedSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id,
                             uint32_t *rx_tick_ms)
{
    uint32_t seq_begin;
    uint32_t seq_end;
    uint32_t snapshot_frame_id;
    uint32_t snapshot_tick_ms;

    if (snapshot == NULL)
        return 0;

    /*
     * 读取步骤：
     * 1. 记录复制前的顺序号，奇数说明回调正在写，立即重试；
     * 2. 把视觉结构体和帧编号复制到本地；
     * 3. 再读一次顺序号；
     * 4. 两次顺序号相同且为偶数，说明复制期间没有回调修改数据，本次快照有效。
     */
    for (;;)
    {
        seq_begin = vision_data_seq;
        if (seq_begin & 1u)
            continue; // 奇数：写入尚未完成，不能复制
        __DMB();
        memcpy(snapshot, &vision_recv_data, sizeof(*snapshot));
        snapshot_frame_id = vision_frame_id;
        snapshot_tick_ms = vision_rx_tick_ms;
        __DMB();
        seq_end = vision_data_seq;
        if (seq_begin == seq_end && !(seq_end & 1u))
            break; // 复制前后顺序号未改变，本地快照是一整帧一致的数据
    }

    if (frame_id != NULL)
        *frame_id = snapshot_frame_id;
    if (rx_tick_ms != NULL)
        *rx_tick_ms = snapshot_tick_ms;
    return 1;
}
#endif

/* 来源0cd590d：旧快照只复制数据和帧号，不提供接收年龄，CMD首次观察旧帧
 * 可能刷新控制超时。停用并保留对照；当前原接口包装与同帧时间戳实现见上方。 */
#if 0 /* NSE_VISION_SNAPSHOT_WITHOUT_TIME_0CD590D */
uint8_t VisionGetSnapshot(Vision_Recv_Data_s *snapshot, uint32_t *frame_id)
{
    uint32_t seq_begin;
    uint32_t seq_end;
    uint32_t snapshot_frame_id;
    if (snapshot == NULL)
        return 0;
    for (;;)
    {
        seq_begin = vision_data_seq;
        if (seq_begin & 1u)
            continue;
        __DMB();
        memcpy(snapshot, &vision_recv_data, sizeof(*snapshot));
        snapshot_frame_id = vision_frame_id;
        __DMB();
        seq_end = vision_data_seq;
        if (seq_begin == seq_end && !(seq_end & 1u))
            break;
    }
    if (frame_id != NULL)
        *frame_id = snapshot_frame_id;
    return 1;
}
#endif
