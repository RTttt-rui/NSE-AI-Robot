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
#include <string.h>

static Vision_Recv_s vision_recv_data;
static Vision_Send_s vision_send_data;
static USARTInstance *vision_usart_instance;
static DaemonInstance *vision_daemon_instance;

/*
 * 视觉接收数据由串口回调写入、控制任务读取，两者可能同时运行。
 * vision_data_seq 是一个“顺序锁”：
 *   偶数：当前没有写操作，数据可以读取；
 *   奇数：回调正在写入，读取方必须等待并重试。
 * vision_frame_id 每成功解析一帧加1，控制任务据此判断是不是新视觉帧。
 */
static volatile uint32_t vision_data_seq;
static volatile uint32_t vision_frame_id;

volatile uint32_t vision_debug_rx_callback_cnt;
volatile uint32_t vision_debug_header_fail_cnt;
volatile uint32_t vision_debug_crc_fail_cnt;
volatile uint32_t vision_debug_mode_fail_cnt;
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

/*
 * Vision_Send_s 是 1 字节紧凑排列的线协议结构体，q 位于偏移 3，
 * 不是 4 字节对齐地址。只能按字节写入 packed float，不能把它直接
 * 传给使用 VFP vstr 指令的 EularAngleToQuaternion()。
 */
static void VisionWritePackedFloat(void *address, float value)
{
    volatile uint8_t *dst = (volatile uint8_t *)address;
    const uint8_t *src = (const uint8_t *)&value;

    for (uint8_t i = 0u; i < sizeof(value); ++i)
        dst[i] = src[i];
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
    Vision_Recv_s parsed;

    memcpy(&parsed, data, sizeof(parsed));
    if (parsed.mode > VISION_RX_MODE_CONTROL_AND_FIRE)
    {
        vision_debug_mode_fail_cnt++;
        return;
    }

    vision_data_seq++;
    __DMB();
    vision_recv_data = parsed;
    vision_recv_data.yaw = VisionWireAngleToDegree(parsed.yaw);
    vision_recv_data.yaw_vel = VisionWireAngleToDegree(parsed.yaw_vel);
    vision_recv_data.yaw_acc = VisionWireAngleToDegree(parsed.yaw_acc);
    vision_recv_data.pitch = VisionWireAngleToDegree(parsed.pitch);
    vision_recv_data.pitch_vel = VisionWireAngleToDegree(parsed.pitch_vel);
    vision_recv_data.pitch_acc = VisionWireAngleToDegree(parsed.pitch_acc);

    vision_debug_parse_ok_cnt++;
    vision_frame_id++;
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

static void VisionDecodeCallback(void)
{
    uint8_t *data = vision_usart_instance->recv_buff;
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

static void VisionOfflineCallback(void *id)
{
    (void)id;
    // 清空数据也是一次写操作，同样使用顺序锁保护，避免控制任务复制到半清空的数据。
    vision_data_seq++;
    __DMB();
    memset(&vision_recv_data, 0, sizeof(vision_recv_data));
    __DMB();
    vision_data_seq++;

    if (vision_usart_instance != NULL)
        USARTServiceInit(vision_usart_instance);

    LOGWARNING("[vision] vision offline, restart communication.");
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;

    memset(&vision_recv_data, 0, sizeof(vision_recv_data));
    memset(&vision_send_data, 0, sizeof(vision_send_data));
    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;

    conf.module_callback = VisionDecodeCallback;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 30, // DaemonTask 100Hz: 300ms without valid frames means vision offline.
        .callback = VisionOfflineCallback,
        .owner_id = vision_usart_instance,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &vision_recv_data;
}

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    (void)enemy_color;

    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;
    vision_send_data.mode = VisionModeToWireMode(work_mode);
    VisionWritePackedFloat(&vision_send_data.bullet_speed, (float)bullet_speed);

    /* 当前工程没有累计发弹计数，先发送0，待发射模块提供真实计数。 */
    vision_send_data.bullet_count = 0;
}

void VisionSetAltitude(float yaw, float pitch, float roll, float yaw_vel, float pitch_vel)
{
    float quaternion[4];

    vision_send_data.header[0] = VISION_SP_HEAD_0;
    vision_send_data.header[1] = VISION_SP_HEAD_1;

    EularAngleToQuaternion(yaw, pitch, roll, quaternion);
    for (uint8_t i = 0u; i < 4u; ++i)
        VisionWritePackedFloat(&vision_send_data.q[i], quaternion[i]);
    VisionWritePackedFloat(&vision_send_data.yaw, yaw * DEGREE_2_RAD);
    VisionWritePackedFloat(&vision_send_data.pitch, pitch * DEGREE_2_RAD);
    VisionWritePackedFloat(&vision_send_data.yaw_vel, yaw_vel * DEGREE_2_RAD);
    VisionWritePackedFloat(&vision_send_data.pitch_vel, pitch_vel * DEGREE_2_RAD);
}

void VisionSend(void)
{
    vision_debug_tx_attempt_cnt++;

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

    Vision_Append_CRC16_Check_Sum((uint8_t *)&vision_send_data, sizeof(Vision_Send_s));
    vision_debug_tx_send_cnt++;
    USARTSend(vision_usart_instance, (uint8_t *)&vision_send_data, sizeof(Vision_Send_s), USART_TRANSFER_DMA);
}

uint8_t VisionIsOnline(void)
{
    if (vision_daemon_instance == NULL)
        return 0;

    return DaemonIsOnline(vision_daemon_instance);
}

uint8_t VisionGetSnapshot(Vision_Recv_s *snapshot, uint32_t *frame_id)
{
    uint32_t seq_begin;
    uint32_t seq_end;
    uint32_t snapshot_frame_id;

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
        __DMB();
        seq_end = vision_data_seq;
        if (seq_begin == seq_end && !(seq_end & 1u))
            break; // 复制前后顺序号未改变，本地快照是一整帧一致的数据
    }

    if (frame_id != NULL)
        *frame_id = snapshot_frame_id;
    return 1;
}
