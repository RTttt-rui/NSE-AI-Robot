#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"

typedef enum
{
    COLOR_NONE = 0,
    COLOR_BLUE = 1,
    COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
    VISION_MODE_AIM = 0,
    VISION_MODE_SMALL_BUFF = 1,
    VISION_MODE_BIG_BUFF = 2,
} Work_Mode_e;

typedef enum
{
    BULLET_SPEED_NONE = 0,
    BIG_AMU_10 = 10,
    SMALL_AMU_15 = 15,
    BIG_AMU_16 = 16,
    SMALL_AMU_18 = 18,
    SMALL_AMU_30 = 30,
} Bullet_Speed_e;

#pragma pack(push, 1)

typedef struct
{
    uint8_t header;           // 0x5A
    uint8_t detect_color : 1; // 0=red, 1=blue
    uint8_t reset_tracker : 1;
    uint8_t reserved : 6;
    float roll;  // wire: rad; filled with internal pitch(deg) because MCU roll/pitch are opposite
    float pitch; // wire: rad; filled with internal roll(deg) because MCU roll/pitch are opposite
    float yaw;   // wire: rad; filled with internal yaw(deg)
    float aim_x;
    float aim_y;
    float aim_z;
    uint16_t checksum;
} Vision_Send_s;

typedef struct
{
    uint8_t header;       // 0xA5
    uint8_t tracking : 1; // 0=no target, 1=target locked
    uint8_t id : 3;
    uint8_t armors_num : 3;
    uint8_t reserved : 1;
    float x;
    float y;
    float z;
    float yaw; // wire: rad, converted to deg after decode; target self yaw/orientation in world frame
    float vx;
    float vy;
    float vz;
    float v_yaw; // wire: rad/s, converted to deg/s after decode; target self yaw rate
    float r1;
    float r2;
    float dz;
    uint16_t checksum;
} Vision_Recv_s;

#pragma pack(pop)

#define VISION_RECV_SIZE ((uint8_t)sizeof(Vision_Recv_s))
#define VISION_SEND_SIZE ((uint8_t)sizeof(Vision_Send_s))

extern volatile uint32_t vision_debug_rx_callback_cnt;
extern volatile uint32_t vision_debug_header_fail_cnt;
extern volatile uint32_t vision_debug_crc_fail_cnt;
extern volatile uint32_t vision_debug_parse_ok_cnt;
extern volatile uint8_t vision_debug_last_header;
extern volatile uint8_t vision_debug_last_flags;
extern volatile float vision_debug_last_x;
extern volatile float vision_debug_last_y;
extern volatile float vision_debug_last_z;
extern volatile float vision_debug_last_yaw;
extern volatile uint32_t vision_debug_tx_attempt_cnt;
extern volatile uint32_t vision_debug_tx_send_cnt;
extern volatile uint32_t vision_debug_tx_busy_skip_cnt;
extern volatile uint32_t vision_debug_tx_null_skip_cnt;

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);
void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed);
void VisionSetAltitude(float yaw, float pitch, float roll);
void VisionSend(void);
uint8_t VisionIsOnline(void);
/**
 * @brief 安全复制一帧完整视觉数据，避免控制任务读到串口回调正在改写的半帧数据
 * @param snapshot 输出的视觉数据副本
 * @param frame_id 输出的有效帧编号；每收到一帧CRC正确的数据加1，可传NULL
 * @return 1=复制成功，0=传入的snapshot为空
 */
uint8_t VisionGetSnapshot(Vision_Recv_s *snapshot, uint32_t *frame_id);

#endif
