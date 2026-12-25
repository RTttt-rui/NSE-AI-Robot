#include "bsp_uart8.h"
#include "usart.h"

uint8_t uart8_rx_buf[16];
uint8_t check_in_flag = 0; //
uint8_t can_shoot_flag = 1; // 【新增】默认为1，允许发弹

void BSP_UART8_Init(void) {
    // 开启 DMA 接收，假设已经在 CubeMX 中配置了 UART8 和对应的 DMA 通道
    __HAL_UART_ENABLE_IT(&huart8, UART_IT_IDLE); // 开启空闲中断
    HAL_UART_Receive_DMA(&huart8, uart8_rx_buf, sizeof(uart8_rx_buf));
}