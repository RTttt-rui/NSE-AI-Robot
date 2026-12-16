"""Compile the real CAN/UART/message/DWT implementations; only hardware registers are faked."""
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
MAIN=r'''
#ifndef MOCK_MAIN_H
#define MOCK_MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY} HAL_StatusTypeDef;
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline uint32_t __get_IPSR(void){return 0;}
static inline void __disable_irq(void){}
static inline void __set_PRIMASK(uint32_t p){(void)p;}
typedef struct {uint32_t CYCCNT,CTRL;} DWT_Type;
typedef struct {uint32_t DEMCR;} CoreDebug_Type;
extern DWT_Type fake_dwt;
extern CoreDebug_Type fake_debug;
#define DWT (&fake_dwt)
#define CoreDebug (&fake_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1u
#define DWT_CTRL_CYCCNTENA_Msk 1u
typedef struct {int unused;} DMA_HandleTypeDef;
typedef struct {uint32_t gState;DMA_HandleTypeDef *hdmarx;} UART_HandleTypeDef;
#define HAL_UART_STATE_READY 1u
#define DMA_IT_HT 1u
#define __HAL_DMA_DISABLE_IT(p,m) ((void)(p),(void)(m))
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef*,uint8_t*,uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef*);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*,uint8_t*,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef*,uint8_t*,uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef*,uint8_t*,uint16_t);
#endif
'''
CAN=r'''
#ifndef MOCK_CAN_H
#define MOCK_CAN_H
#include "main.h"
typedef struct {uint32_t ESR,RF0R,RF1R,pending;} CAN_Type;
typedef struct {CAN_Type *Instance;uint32_t State;} CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan1,hcan2;
typedef struct {uint32_t StdId,IDE,RTR,DLC;} CAN_TxHeaderTypeDef;
typedef struct {uint32_t StdId,IDE,RTR,DLC;} CAN_RxHeaderTypeDef;
typedef struct {uint32_t FilterMode,FilterScale,FilterFIFOAssignment,SlaveStartFilterBank,
 FilterBank,FilterActivation,FilterIdHigh,FilterIdLow,FilterMaskIdHigh,FilterMaskIdLow;} CAN_FilterTypeDef;
#define CAN_ID_STD 0u
#define CAN_RTR_DATA 0u
#define HAL_CAN_STATE_LISTENING 1u
#define CAN_ESR_BOFF 4u
#define CAN_FILTERMODE_IDLIST 1u
#define CAN_FILTERSCALE_16BIT 1u
#define CAN_RX_FIFO0 0u
#define CAN_RX_FIFO1 1u
#define CAN_FILTER_ENABLE 1u
#define CAN_IT_RX_FIFO0_MSG_PENDING 1u
#define CAN_IT_RX_FIFO1_MSG_PENDING 2u
#define CAN_TX_MAILBOX0 1u
#define CAN_TX_MAILBOX1 2u
#define CAN_TX_MAILBOX2 4u
#define CAN_RF0R_FOVR0 8u
#define CAN_RF1R_FOVR1 8u
#define CAN_FLAG_FOV0 1u
#define CAN_FLAG_FOV1 2u
#define __HAL_CAN_CLEAR_FLAG(h,f) ((h)->Instance->RF0R=0,(h)->Instance->RF1R=0,(void)(f))
uint32_t HAL_GetTick(void);
int HAL_CAN_Start(CAN_HandleTypeDef*);
int HAL_CAN_Stop(CAN_HandleTypeDef*);
int HAL_CAN_Init(CAN_HandleTypeDef*);
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef*,uint32_t);
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef*,CAN_FilterTypeDef*);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*);
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef*,CAN_TxHeaderTypeDef*,uint8_t*,uint32_t*);
int HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef*,uint32_t);
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*,uint32_t);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*,uint32_t);
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef*,uint32_t,CAN_RxHeaderTypeDef*,uint8_t*);
#endif
'''
CAN_TEST=r'''
#include "bsp_can.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static CAN_Type regs[2];CAN_HandleTypeDef hcan1={&regs[0],0},hcan2={&regs[1],0};
static uint32_t tick,rx_count,rx_dlc=8,callbacks,aborted;
uint32_t HAL_GetTick(void){return tick;}
uint64_t DWT_GetTimeline_us(void){static uint64_t us;return ++us;}
int HAL_CAN_Start(CAN_HandleTypeDef*h){h->State=1;h->Instance->ESR=0;return 0;}
int HAL_CAN_Stop(CAN_HandleTypeDef*h){h->State=0;return 0;}
int HAL_CAN_Init(CAN_HandleTypeDef*h){(void)h;return 0;}
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef*h,uint32_t m){(void)h;(void)m;return 0;}
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef*h,CAN_FilterTypeDef*f){
 (void)h;assert(f->FilterIdLow==f->FilterIdHigh&&f->FilterMaskIdHigh==f->FilterIdLow&&f->FilterMaskIdLow==f->FilterIdLow);return 0;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*h){return 3-__builtin_popcount(h->Instance->pending);}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef*h,CAN_TxHeaderTypeDef*c,uint8_t*d,uint32_t*m){
 (void)c;(void)d;for(unsigned i=0;i<3;i++)if(!(h->Instance->pending&(1u<<i))){*m=1u<<i;h->Instance->pending|=*m;return 0;}return 1;}
int HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef*h,uint32_t m){return (h->Instance->pending&m)!=0;}
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*h,uint32_t m){aborted|=m;h->Instance->pending&=~m;return 0;}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*h,uint32_t f){(void)h;(void)f;return rx_count;}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef*h,uint32_t f,CAN_RxHeaderTypeDef*c,uint8_t*d){
 (void)h;(void)f;memset(c,0,sizeof(*c));c->StdId=0x206;c->DLC=rx_dlc;memset(d,0,8);rx_count--;return 0;}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef*);
static void receive(CANInstance*p){assert(p->rx_len==8);callbacks++;}
int main(void){
 CAN_Init_Config_s cfg={.can_handle=&hcan1,.tx_id=0x1ff,.rx_id=0x206,.can_module_callback=receive};
 CANInstance*p=CANRegister(&cfg);assert(p);assert(!CANRegister(&cfg));
 cfg.can_handle=&hcan2;CANInstance*q=CANRegister(&cfg);assert(q);
 assert(CANTryTransmit(NULL)==CAN_TX_INVALID);CANSetDLC(p,9);assert(CANTryTransmit(p)==CAN_TX_INVALID);CANSetDLC(p,8);
 assert(CANTryTransmit(p)==CAN_TX_OK);tick=10;assert(CANTryTransmit(q)==CAN_TX_OK);
 tick=21;CANServiceTask();assert(aborted==1&&regs[0].pending==0&&regs[1].pending==1);
 assert(CANTryTransmit(p)==CAN_TX_OK);assert(CANTryTransmit(p)==CAN_TX_OK);assert(CANTryTransmit(p)==CAN_TX_OK);
 assert(!CANTransmit(p,.01f));regs[0].ESR=4;CANServiceTask();assert(!CANBusReady(&hcan1));
 tick=121;CANServiceTask();assert(CANBusReady(&hcan1)&&can_bus_diagnostics[0].recoveries==1);
 rx_count=20;HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(callbacks==16&&rx_count==4);
 HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(callbacks==20);rx_dlc=9;rx_count=1;
 HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(callbacks==20&&can_bus_diagnostics[0].rx_errors);
 puts("PASS: production CAN registration/filter, mailbox ownership, full budget, CAN1 recovery and bounded RX");
}
'''
UART_TEST=r'''
#include "bsp_usart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t*last_tx;static unsigned received;
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef*h,uint8_t*d,uint16_t n){(void)h;(void)d;(void)n;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef*h){(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef*h,uint8_t*d,uint16_t n){(void)n;last_tx=d;h->gState=2;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef*h,uint8_t*d,uint16_t n){return HAL_UART_Transmit_DMA(h,d,n);}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*h,uint8_t*d,uint16_t n,uint32_t t){(void)t;return HAL_UART_Transmit_DMA(h,d,n);}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef*,uint16_t);
static void callback(void){received++;}
int main(void){DMA_HandleTypeDef dma={0};UART_HandleTypeDef h={1,&dma};
 USART_Init_Config_s cfg={.recv_buff_size=256,.usart_handle=&h,.module_callback=callback};
 USARTInstance*p=USARTRegister(&cfg);assert(p&&USARTIsReady(p)&&!USARTRegister(&cfg));
 uint8_t source[2]={7,8};assert(USARTTrySend(p,source,2,USART_TRANSFER_DMA)==HAL_OK);
 source[0]=9;assert(last_tx!=source&&last_tx[0]==7&&!USARTIsReady(p));
 assert(USARTTrySend(p,source,2,USART_TRANSFER_DMA)==HAL_BUSY&&last_tx[0]==7);
 HAL_UARTEx_RxEventCallback(&h,257);assert(!received&&p->rx_errors);
 HAL_UARTEx_RxEventCallback(&h,256);assert(received==1&&p->recv_len==256);
 puts("PASS: production UART ready predicate, persistent DMA buffer and RX bounds");}
'''
MESSAGE_TEST=r'''
#include "message_center.h"
#include <assert.h>
#include <stdio.h>
int main(void){
 Publisher_t*p=PubRegister("a",sizeof(int));Subscriber_t*s=SubRegister("a",sizeof(int));
 assert(p&&s&&p->pub_registered_flag);assert(!SubGetMessage(s,NULL));assert(!PubRegister("a",1));
 for(int i=0;i<10;i++)assert(PubPushMessage(p,&i)==1);
 int v=-1;for(int i=0;i<QUEUE_SIZE;i++){assert(SubGetMessage(s,&v));assert(v==10-QUEUE_SIZE+i);}
 assert(!SubGetMessage(s,&v));
 puts("PASS: production message latest/FIFO wrap and invalid topic handling");}
'''
TIME_TEST=r'''
#include "bsp_dwt.h"
#include <assert.h>
#include <stdio.h>
DWT_Type fake_dwt;CoreDebug_Type fake_debug;
int main(void){DWT_Init(1);for(unsigned i=1;i<=5;i++){fake_dwt.CYCCNT=(uint32_t)((uint64_t)i*1000000000ULL);
 assert(DWT_GetTimeline_us()==(uint64_t)i*1000000000ULL);}
 uint32_t last=0xfffffff0u;fake_dwt.CYCCNT=16;assert(DWT_GetDeltaT(&last)>0&&last==16);
 puts("PASS: production DWT wrap and 5000-second 64-bit conversion");}
'''
with tempfile.TemporaryDirectory(prefix="nse_real_bsp_") as directory:
    d=Path(directory)
    (d/"main.h").write_text(MAIN,encoding="utf-8")
    (d/"can.h").write_text(CAN,encoding="utf-8")
    (d/"bsp_log.h").write_text('#define LOGINFO(...) ((void)0)\n',encoding="utf-8")
    (d/"bsp_dwt.h").write_text('#include <stdint.h>\nuint64_t DWT_GetTimeline_us(void);\n',encoding="utf-8")
    for name,body,module,extra in (
        ("can",CAN_TEST,"bsp/can/bsp_can",[]),
        ("uart",UART_TEST,"bsp/usart/bsp_usart",[]),
        ("message1",MESSAGE_TEST,"modules/message_center/message_center",[]),
        ("message3",MESSAGE_TEST,"modules/message_center/message_center",["-DQUEUE_SIZE=3"]),
        ("time",TIME_TEST,"bsp/dwt/bsp_dwt",[])):
        folder=ROOT/"NSE-AI-Roboat"/module
        c=d/(name+"_test.c");exe=d/(name+".exe")
        c.write_text(body,encoding="utf-8")
        if name=="time":(d/"bsp_dwt.h").unlink()
        subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror",*extra,
            "-I"+str(d),"-I"+str(folder.parent),str(c),str(folder)+".c","-lm","-o",str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
