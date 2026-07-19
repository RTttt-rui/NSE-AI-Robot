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

    memcpy(&vision_recv_data, data, sizeof(Vision_Recv_s));

    // 视觉发来的角度量使用弧度制；电机控制和 robot_cmd 内部统一使用角度制。
    // 必须先通过 CRC 校验再转换，避免改动参与 CRC 校验的原始接收字节。
    vision_recv_data.yaw *= RAD_2_DEGREE;
    vision_recv_data.v_yaw *= RAD_2_DEGREE;

    vision_debug_parse_ok_cnt++;
    vision_debug_last_x = vision_recv_data.x;
    vision_debug_last_y = vision_recv_data.y;
    vision_debug_last_z = vision_recv_data.z;
    vision_debug_last_yaw = vision_recv_data.yaw;

    if (vision_daemon_instance != NULL)
        DaemonReload(vision_daemon_instance);
}

static void VisionOfflineCallback(void *id)
{
    (void)id;
    memset(&vision_recv_data, 0, sizeof(vision_recv_data));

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
