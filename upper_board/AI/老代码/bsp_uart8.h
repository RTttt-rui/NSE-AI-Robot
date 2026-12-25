#ifndef BSP_UART8_H
#define BSP_UART8_H

#include "stdint.h"
extern uint8_t check_in_flag;
extern uint8_t can_shoot_flag;   // 【新增】允许开火标志位
extern uint8_t uart8_rx_buf[16]; // 接收缓冲区
void BSP_UART8_Init(void);

#endif