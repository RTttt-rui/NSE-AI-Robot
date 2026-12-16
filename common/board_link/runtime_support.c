#include "runtime_support.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
volatile NSEFaultRecord nse_fault_record;
NSETaskMetrics nse_task_metrics[4];
volatile uint32_t nse_heap_free,nse_heap_min;
/* 不解引用可能损坏的TCB，也不在异常里打印、分配或访问CAN。 */
extern void * volatile pxCurrentTCB;
void NSEFaultCapture(uint32_t *stack,uint32_t exc_return,uint32_t kind) {
    __disable_irq();
    nse_fault_record.magic=0;
    nse_fault_record.fault_kind=kind;nse_fault_record.exc_return=exc_return;
    nse_fault_record.stack_pointer=(uint32_t)stack;nse_fault_record.task_pointer=(uint32_t)pxCurrentTCB;
    nse_fault_record.cfsr=SCB->CFSR;nse_fault_record.hfsr=SCB->HFSR;
    nse_fault_record.bfar=SCB->BFAR;nse_fault_record.mmfar=SCB->MMFAR;nse_fault_record.icsr=SCB->ICSR;
    nse_fault_record.frame_valid=0;
    uintptr_t address=(uintptr_t)stack;
    /* 来源a61df64：原实现在EXC_RETURN bit4=0时向高地址跳过18字。
     * 停用原因：ARMv7E-M异常压栈时基本帧R0..xPSR始终位于低地址SP[0..7]，
     * FPU扩展帧S0..S15/FPSCR位于高地址SP[8..25]，原偏移导致故障寄存器错位；当前直接读SP[0..7]。 */
#if 0
    /* EXC_RETURN bit4=0时先跳过S0-S15/FPSCR/保留字共18字，再读取通用寄存器。 */
    if(!(exc_return&16u))address+=18u*sizeof(uint32_t);
#endif
    if(kind==1u && !(SCB->CFSR&0x3838u) && !(address&3u) &&
       ((address>=0x20000000u && address<=0x20020000u-32u)||
        (address>=0x10000000u && address<=0x10010000u-32u))) {
        const uint32_t *p=(const uint32_t *)address;
        nse_fault_record.r0=p[0];nse_fault_record.r1=p[1];nse_fault_record.r2=p[2];nse_fault_record.r3=p[3];
        nse_fault_record.r12=p[4];nse_fault_record.lr=p[5];nse_fault_record.pc=p[6];nse_fault_record.xpsr=p[7];
        nse_fault_record.frame_valid=1;
    }
    __DMB();nse_fault_record.magic=0x4e534546u;
    if(CoreDebug->DHCSR&CoreDebug_DHCSR_C_DEBUGEN_Msk)__BKPT(0);
    for(;;)__WFI(); // 禁止返回故障指令；不自动重启，避免重新使能运动。
}
void vApplicationStackOverflowHook(TaskHandle_t task,char *name) {
    (void)task;(void)name;NSEFaultCapture(0,0,2);
}
void vApplicationMallocFailedHook(void) {NSEFaultCapture(0,0,3);}
void NSECheckTask(void *task) {if(!task)NSEFaultCapture(0,0,4);}
void NSETaskBegin(unsigned slot) {
    if(slot>=4)return;
    NSETaskMetrics *s=&nse_task_metrics[slot];uint64_t now=DWT_GetTimeline_us();
    s->period_us=s->last_started?(uint32_t)(now-s->last_started):0;
    if(s->period_us>s->max_period_us)s->max_period_us=s->period_us;
    s->started=s->last_started=now;
}
void NSETaskEnd(unsigned slot,uint32_t budget_us) {
    if(slot>=4)return;
    NSETaskMetrics *s=&nse_task_metrics[slot];
    s->execution_us=(uint32_t)(DWT_GetTimeline_us()-s->started);
    if(s->execution_us>s->max_execution_us)s->max_execution_us=s->execution_us;
    if(s->execution_us>budget_us)s->overruns++;
    /* 栈填充扫描和堆统计降至约1Hz，避免测量本身影响1kHz电机环。 */
    static uint32_t checked[4];uint32_t now=HAL_GetTick();
    if(now-checked[slot]>=1000u){checked[slot]=now;s->stack_free_words=uxTaskGetStackHighWaterMark(NULL);
        nse_heap_free=xPortGetFreeHeapSize();nse_heap_min=xPortGetMinimumEverFreeHeapSize();}
}
