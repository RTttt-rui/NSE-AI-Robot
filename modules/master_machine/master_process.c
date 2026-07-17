/**
 * @file master_process.c
 * @brief Fixed-frame vision communication module.
 */
#include "master_process.h"
#include "vision_crc.h"
#include "daemon.h"
#include "bsp_log.h"
#include <string.h>

static Vision_Recv_s vision_recv_data;
static Vision_Send_s vision_send_data;
static USARTInstance *vision_usart_instance;
static DaemonInstance *vision_daemon_instance;

static void VisionDecodeCallback(void)
{
    uint8_t *data = vision_usart_instance->recv_buff;

    if (data[0] != 0xA5)
        return;

    if (!Vision_Verify_CRC16_Check_Sum(data, sizeof(Vision_Recv_s)))
        return;

    memcpy(&vision_recv_data, data, sizeof(Vision_Recv_s));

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
        .reload_count = 10,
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
    vision_send_data.roll = roll;
    vision_send_data.pitch = pitch;
    vision_send_data.yaw = yaw;
    vision_send_data.aim_x = 0.0f;
    vision_send_data.aim_y = 0.0f;
    vision_send_data.aim_z = 0.0f;
}

void VisionSend(void)
{
    if (vision_usart_instance == NULL || !USARTIsReady(vision_usart_instance))
        return;

    Vision_Append_CRC16_Check_Sum((uint8_t *)&vision_send_data, sizeof(Vision_Send_s));
    USARTSend(vision_usart_instance, (uint8_t *)&vision_send_data, sizeof(Vision_Send_s), USART_TRANSFER_IT);
}

uint8_t VisionIsOnline(void)
{
    if (vision_daemon_instance == NULL)
        return 0;

    return DaemonIsOnline(vision_daemon_instance);
}
