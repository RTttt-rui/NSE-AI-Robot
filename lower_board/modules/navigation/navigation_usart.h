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
#define NAVIGATION_COMMAND_TIMEOUT_MS 100u // 30Hz输入约3帧；CMD以时间戳精确判断有效期

#define NAVIGATION_REFEREE_FRAME_SIZE 26u
#define NAVIGATION_REFEREE_FRAME_HEADER 0xFFu

// ROS协议速度范围,单位 m/s
#define NAVIGATION_SPEED_MIN_MPS (-2.5f)
#define NAVIGATION_SPEED_MAX_MPS 2.5f
/* 来源f48c3da：第三个float原为保留字段；现由NavigationSpeedIsLegal校验旋转速度。 */
#if 0
#define NAVIGATION_RESERVED_VZ_ABS_LIMIT 0.001f
#endif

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
    /* 来源f48c3da：float vz原为预留字段、要求为0；保留名称及15字节布局。 */
    float vz; // 现为ROS yaw角速度，rad/s，正值逆时针

    uint16_t checksum;
    Navigation_Status_e status;
    uint32_t frame_count;
    uint32_t error_count;
} Navigation_Ctrl_s;

typedef struct
{
    Navigation_Ctrl_s command; // 最后合法速度；status及计数是当前诊断状态
    uint32_t last_valid_ms, age_ms, interval_ms, timeout_count;
    uint8_t has_valid_frame, online;
} Navigation_Debug_s;

/* 任务上下文诊断快照；读取可锁存已发生的超时，但不喂狗、不延长速度有效期。 */
void NavigationUSARTGetDebug(Navigation_Debug_s *snapshot);
/* 一次复制完整合法命令；坏帧不更新它。返回1只代表年龄<100ms且曾收到合法帧。
 * 返回0时输出vx/vy/vz归零；任务上下文调用，不用parse status替代有效期。 */
uint8_t NavigationUSARTGetCommand(Navigation_Ctrl_s *command);

typedef struct
{
    uint8_t is_recover;
    uint8_t self_status;
    uint8_t zone_status;
    uint8_t is_defence;
    float hp;
} Navigation_Referee_Status_s;

/**
 * @brief CMD任务每周期更新假裁判触发状态，now_ms为HAL毫秒时钟。
 * @param active 遥控在线、右中且左下/左中时为1，退出/左上停止/失联时为0。
 * @note 仅0->1记录起点；持续为1不重启，96秒后等待先退出再进入。宏为0时为空操作。
 */
void NavigationSetRefereeSimulationActive(uint8_t active, uint32_t now_ms);

/**
 * @brief 取得仅用于雷达发送的状态：有效模拟覆盖三个字段，否则读取真实裁判。
 * @return 1=可以编码发送，0=空指针或真实数据无效且没有有效模拟。
 * @note 不写入裁判解析缓存；模拟时其余字段沿用真实数据，无真实数据则为0。
 */
uint8_t NavigationGetRefereeTxStatus(Navigation_Referee_Status_s *status);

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
