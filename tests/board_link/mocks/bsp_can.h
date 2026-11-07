#ifndef TEST_CAN_H
#define TEST_CAN_H
#include <stdint.h>
typedef struct { uint32_t ESR; } CAN_Type;
typedef struct { CAN_Type *Instance; } CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan2;
typedef struct CANInstance CANInstance;
struct CANInstance { uint8_t rx_len,rx_buff[8],tx_buff[8];uint32_t tx_mailbox;void(*can_module_callback)(CANInstance*); };
typedef struct {CAN_HandleTypeDef *can_handle;uint32_t tx_id,rx_id;void(*can_module_callback)(CANInstance*);} CAN_Init_Config_s;
#define CAN_ESR_BOFF 4u
#define CAN_TX_MAILBOX0 1u
#define CAN_TX_MAILBOX1 2u
#define CAN_TX_MAILBOX2 4u
#define CAN_IT_RX_FIFO0_MSG_PENDING 2u
#define CAN_IT_RX_FIFO1_MSG_PENDING 4u
typedef struct {uint32_t generation;} CANBusDiagnostics;
extern CANBusDiagnostics can_bus_diagnostics[2];
void CANServiceTask(void);
int CANBusReady(CAN_HandleTypeDef *);
#define HAL_OK 0
CANInstance *CANRegister(CAN_Init_Config_s *);
void CANSetDLC(CANInstance *,uint8_t);
uint8_t CANTransmit(CANInstance *,float);
uint32_t HAL_GetTick(void);
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*,uint32_t);
int HAL_CAN_Stop(CAN_HandleTypeDef*);
int HAL_CAN_Start(CAN_HandleTypeDef*);
int HAL_CAN_Init(CAN_HandleTypeDef*);
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef*,uint32_t);
#endif

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#ifndef TEST_CAN_H
#define TEST_CAN_H
#include <stdint.h>
typedef struct { uint32_t ESR; } CAN_Type;
typedef struct { CAN_Type *Instance; } CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan2;
typedef struct CANInstance CANInstance;
struct CANInstance { uint8_t rx_len,rx_buff[8],tx_buff[8];uint32_t tx_mailbox;void(*can_module_callback)(CANInstance*); };
typedef struct {CAN_HandleTypeDef *can_handle;uint32_t tx_id,rx_id;void(*can_module_callback)(CANInstance*);} CAN_Init_Config_s;
#define CAN_ESR_BOFF 4u
#define CAN_TX_MAILBOX0 1u
#define CAN_TX_MAILBOX1 2u
#define CAN_TX_MAILBOX2 4u
#define CAN_IT_RX_FIFO0_MSG_PENDING 2u
#define CAN_IT_RX_FIFO1_MSG_PENDING 4u
#define HAL_OK 0
CANInstance *CANRegister(CAN_Init_Config_s *);
void CANSetDLC(CANInstance *,uint8_t);
uint8_t CANTransmit(CANInstance *,float);
uint32_t HAL_GetTick(void);
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*,uint32_t);
int HAL_CAN_Stop(CAN_HandleTypeDef*);
int HAL_CAN_Start(CAN_HandleTypeDef*);
int HAL_CAN_Init(CAN_HandleTypeDef*);
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef*,uint32_t);
#endif
#endif
