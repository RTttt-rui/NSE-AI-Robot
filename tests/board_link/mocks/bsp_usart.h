#pragma once
#include <stdint.h>
typedef struct {int index;} UART_HandleTypeDef;
typedef struct {uint16_t recv_len;uint8_t recv_buff[256];} USARTInstance;
typedef struct {void(*module_callback)(void);UART_HandleTypeDef *usart_handle;uint16_t recv_buff_size;} USART_Init_Config_s;
#define USART_TRANSFER_DMA 1
USARTInstance *USARTRegister(USART_Init_Config_s*);
void USARTServiceInit(USARTInstance*);
void USARTSend(USARTInstance*,uint8_t*,uint16_t,int);
uint32_t HAL_GetTick(void);
