/**
 * @file master_process.c
 * @brief Fixed-frame vision communication module.
 */
#include "master_process.h"
#include "vision_crc.h"
#include "daemon.h"
#include "bsp_log.h"
#include "general_def.h"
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
volatile uint32_t vision_debug_parse_ok_cnt;
volatile uint8_t vision_debug_last_header;
volatile uint8_t vision_debug_last_flags;
volatile float vision_debug_last_x;
volatile float vision_debug_last_y;
volatile float vision_debug_last_z;
volatile float vision_debug_last_yaw;
volatile uint32_t vision_debug_tx_attempt_cnt;
volatile uint32_t vision_debug_tx_send_cnt;
volatile uint32_t vision_debug_tx_busy_skip_cnt;
volatile uint32_t vision_debug_tx_null_skip_cnt;

static void VisionDecodeCallback(void)
{
    uint8_t *data = vision_usart_instance->recv_buff;

    vision_debug_rx_callback_cnt++;
    vision_debug_last_header = data[0];
    vision_debug_last_flags = data[1];

    if (data[0] != 0xA5)
    {
        vision_debug_header_fail_cnt++;
        return;
    }

    if (!Vision_Verify_CRC16_Check_Sum(data, sizeof(Vision_Recv_s)))
    {
        vision_debug_crc_fail_cnt++;
        return;
    }

    vision_data_seq++; // 变为奇数：通知控制任务“视觉数据正在更新”
    __DMB();           // 内存屏障：保证奇数标记先于后面的结构体写入生效
    memcpy(&vision_recv_data, data, sizeof(Vision_Recv_s));

    // 视觉发来的角度量使用弧度制；电机控制和 robot_cmd 内部统一使用角度制。
    // 必须先通过 CRC 校验再转换，避免改动参与 CRC 校验的原始接收字节。
    vision_recv_data.yaw *= RAD_2_DEGREE;
    vision_recv_data.v_yaw *= RAD_2_DEGREE;

    vision_debug_parse_ok_cnt++;
    vision_frame_id++; // 完整且CRC正确的新帧编号
    vision_debug_last_x = vision_recv_data.x;
    vision_debug_last_y = vision_recv_data.y;
    vision_debug_last_z = vision_recv_data.z;
    vision_debug_last_yaw = vision_recv_data.yaw;
    __DMB();           // 保证整帧数据和帧编号都写完后，才解除“正在更新”状态
    vision_data_seq++; // 变回偶数：控制任务现在可以安全复制这一帧

    if (vision_daemon_instance != NULL)
        DaemonReload(vision_daemon_instance);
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
    (void)work_mode;
    (void)bullet_speed;

    vision_send_data.detect_color = (enemy_color == COLOR_BLUE) ? 1u : 0u;
    vision_send_data.reset_tracker = 0;
    vision_send_data.reserved = 0;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    vision_send_data.header = 0x5A;

    // 发给视觉的姿态量使用弧度制；传入参数来自 IMU/电机控制链路，单位为角度。
    // 本单片机上的 roll 和 pitch 与视觉协议字段命名相反，这里只在发送边界对调，结构体不变。
    // CRC 在 VisionSend() 中对转换后的最终字节计算，避免视觉端 CRC 校验错误。
    vision_send_data.roll = pitch * DEGREE_2_RAD;
    vision_send_data.pitch = roll * DEGREE_2_RAD;
    vision_send_data.yaw = yaw * DEGREE_2_RAD;

    vision_send_data.aim_x = 0.0f;
    vision_send_data.aim_y = 0.0f;
    vision_send_data.aim_z = 0.0f;
}

void VisionSend(void)
{
    vision_debug_tx_attempt_cnt++;

    if (vision_usart_instance == NULL)
    {
        vision_debug_tx_null_skip_cnt++;
        return;
    }

    if (!USARTIsReady(vision_usart_instance))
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
