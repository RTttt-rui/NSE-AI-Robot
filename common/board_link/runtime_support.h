#ifndef NSE_RUNTIME_SUPPORT_H
#define NSE_RUNTIME_SUPPORT_H
#include <stdint.h>
/* 只存RAM，复位后不保证保留。fault_kind: 1硬异常、2栈溢出、3堆失败、4初始化失败。 */
typedef struct {
    uint32_t magic, fault_kind, exc_return, stack_pointer, task_pointer;
    uint32_t cfsr,hfsr,bfar,mmfar,icsr;
    uint32_t r0,r1,r2,r3,r12,lr,pc,xpsr,frame_valid;
} NSEFaultRecord;
extern volatile NSEFaultRecord nse_fault_record;
void NSEFaultCapture(uint32_t *stack,uint32_t exc_return,uint32_t kind) __attribute__((noreturn));
typedef struct {
    uint32_t execution_us,max_execution_us,period_us,max_period_us,overruns,stack_free_words;
    uint64_t started,last_started;
} NSETaskMetrics;
extern NSETaskMetrics nse_task_metrics[4]; /* INS、Motor、Daemon、Robot */
extern volatile uint32_t nse_heap_free,nse_heap_min;
void NSETaskBegin(unsigned slot);
void NSETaskEnd(unsigned slot,uint32_t budget_us);
void NSECheckTask(void *task);
#endif
