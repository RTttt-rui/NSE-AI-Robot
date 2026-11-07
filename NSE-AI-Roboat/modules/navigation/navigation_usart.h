/**
 * @file navigation_usart.h
 * @brief 上位机导航速度指令接收模块
 */
#ifndef NAVIGATION_USART_H
#define NAVIGATION_USART_H

#include <stdint.h>
#include "main.h"
#include "usart.h"

#define NAVIGATION_TEMP 0u
#define NAVIGATION_LAST 1u

#define NAVIGATION_FRAME_HEADER 0xA5u
#define NAVIGATION_FRAME_SIZE 15u
#define NAVIGATION_CHECKSUM_CALC_LEN 13u
#define NAVIGATION_RX_BUFFER_SIZE 64u
#define NAVIGATION_OFFLINE_RELOAD_COUNT 10u

#define NAVIGATION_REFEREE_FRAME_SIZE 26u
#define NAVIGATION_REFEREE_FRAME_HEADER 0xFFu

// ROS协议速度范围,单位 m/s
#define NAVIGATION_SPEED_MIN_MPS (-2.5f)
#define NAVIGATION_SPEED_MAX_MPS 2.5f
#define NAVIGATION_RESERVED_VZ_ABS_LIMIT 0.001f

// 底盘控制量映射范围: -2.5~2.5 m/s -> 
#define NAVIGATION_CHASSIS_CMD_MIN (-6600.0f)
#define NAVIGATION_CHASSIS_CMD_MAX 6600.0f
#define NAVIGATION_MPS_TO_CHASSIS_CMD_SCALE (NAVIGATION_CHASSIS_CMD_MAX / NAVIGATION_SPEED_MAX_MPS)

typedef enum
{
    NAVIGATION_STATUS_OFFLINE = 0,
    NAVIGATION_STATUS_OK,
    NAVIGATION_STATUS_FRAME_ERROR,
    NAVIGATION_STATUS_LENGTH_ERROR,
    NAVIGATION_STATUS_CHECKSUM_ERROR,
    NAVIGATION_STATUS_ILLEGAL_CMD,
    NAVIGATION_STATUS_TIMEOUT,
} Navigation_Status_e;

typedef struct
{
    float vx; // ROS X轴线速度,单位 m/s,正方向为前
    float vy; // ROS Y轴线速度,单位 m/s,协议正方向为左
    float vz; // 预留字段,当前协议要求为0

    uint16_t checksum;
    Navigation_Status_e status;
    uint32_t frame_count;
    uint32_t error_count;
} Navigation_Ctrl_s;

typedef struct
{
    uint8_t is_recover;
    uint8_t self_status;
    uint8_t zone_status;
    uint8_t is_defence;
    float hp;
} Navigation_Referee_Status_s;

/** Encode the fixed 26-byte ROS referee status frame. Returns 0 for invalid HP. */
uint8_t NavigationEncodeRefereeFrame(const Navigation_Referee_Status_s *status,
                                     uint8_t frame[NAVIGATION_REFEREE_FRAME_SIZE]);

/**
 * @brief 初始化导航USART接收模块
 *
 * @attention C板当前使用USART1收发ROS导航数据和裁判状态,115200-8N1
 */
Navigation_Ctrl_s *NavigationUSARTInit(UART_HandleTypeDef *navigation_usart_handle);

/**
 * @brief 检查导航上位机是否在线
 *
 * @return uint8_t 1:在线 0:离线
 */
uint8_t NavigationUSARTIsOnline(void);

/**
 * @brief 获取当前导航通信状态
 */
Navigation_Status_e NavigationUSARTGetStatus(void);

#endif // NAVIGATION_USART_H
