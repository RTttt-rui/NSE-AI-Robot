/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "robot_def.h"
#include "ins_task.h"
#include "motor_task.h"
#include "referee_task.h"
#include "master_process.h"
#include "daemon.h"
#include "board_link.h"
#include "runtime_support.h"
#include "nse_board_config.h"
#include "HT04.h"
#include "buzzer.h"

#include "bsp_log.h"

osThreadId insTaskHandle;
osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId daemonTaskHandle;
osThreadId uiTaskHandle;

void StartINSTASK(void const *argument);
void StartMOTORTASK(void const *argument);
void StartDAEMONTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartUITASK(void const *argument);

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
    osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
    insTaskHandle = osThreadCreate(osThread(instask), NULL);
    NSECheckTask(insTaskHandle); // 由于是阻塞读取传感器,为姿态解算设置较高优先级,确保以1khz的频率执行
    // // 后续修改为读取传感器数据准备好的中断处理,

    osThreadDef(motortask, StartMOTORTASK, osPriorityNormal, 0, 256);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);
    NSECheckTask(motorTaskHandle);

    /* 来源a61df64：原daemontask栈仅128 words(512B)，开启FPU与RTT日志回调下存在栈溢出风险；当前扩容至256 words。 */
#if 0
    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 128);
#else
    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 256);
#endif
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);
    NSECheckTask(daemonTaskHandle);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);
    NSECheckTask(robotTaskHandle);

    /* 来源8ce5853：原下板默认创建UI。用户确认实机无UI，旧分支默认关闭保留，
     * 当前创建与句柄检查由下方两板共用的NSE_UI_TASK_ENABLE一起控制。 */
#if 0 /* NSE_LOWER_UI_DEFAULT_8CE5853 */
#if !defined(NAVIGATION_USE_USART6)
    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);
    NSECheckTask(uiTaskHandle);
#endif
#endif

#if NSE_UI_TASK_ENABLE && !defined(NAVIGATION_USE_USART6)
    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);
    NSECheckTask(uiTaskHandle);
#endif

    HTMotorControlInit(); // 没有注册HT电机则不会执行
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
    static float ins_start;
    static float ins_dt;
    INS_Init(); // 确保BMI088被正确初始化.
    LOGINFO("[freeRTOS] INS Task Start");
    TickType_t wake=xTaskGetTickCount();
    for (;;)
    {
        NSETaskBegin(0);
        // 1kHz
        ins_start = DWT_GetTimeline_ms();
        INS_Task();
        ins_dt = DWT_GetTimeline_ms() - ins_start;
        if (ins_dt > 1)
            (void)ins_dt; // 超期计数见nse_task_metrics[0]。
        VisionSend(); // 解算完成后发送视觉数据,但是当前的实现不太优雅,后续若添加硬件触发需要重新考虑结构的组织
        NSETaskEnd(0,1000);
        /* 超期后不忙等追赶历史周期，恢复下一固定唤醒基准。 */
        if((TickType_t)(xTaskGetTickCount()-wake)>pdMS_TO_TICKS(1))wake=xTaskGetTickCount();
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(1));
    }
}

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    static float motor_dt;
    static float motor_start;
    LOGINFO("[freeRTOS] MOTOR Task Start");
    TickType_t wake=xTaskGetTickCount();
    for (;;)
    {
        NSETaskBegin(1);
        motor_start = DWT_GetTimeline_ms();
        MotorControlTask();
        motor_dt = DWT_GetTimeline_ms() - motor_start;
        if (motor_dt > 1)
            (void)motor_dt; // 超期计数见nse_task_metrics[1]。
        NSETaskEnd(1,1000);
        /* 超期后不忙等追赶历史周期，恢复下一固定唤醒基准。 */
        if((TickType_t)(xTaskGetTickCount()-wake)>pdMS_TO_TICKS(1))wake=xTaskGetTickCount();
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(1));
    }
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    static float daemon_dt;
    static float daemon_start;
    BuzzerInit();
    LOGINFO("[freeRTOS] Daemon Task Start");
    TickType_t wake=xTaskGetTickCount();
    for (;;)
    {
        NSETaskBegin(2);
        // 100Hz
        daemon_start = DWT_GetTimeline_ms();
        BoardLinkService(); // 任务上下文恢复CAN2；禁止在接收ISR等待Stop/Start。
        DaemonTask();
        BuzzerTask();
        daemon_dt = DWT_GetTimeline_ms() - daemon_start;
        if (daemon_dt > 10)
            (void)daemon_dt; // 超期计数见nse_task_metrics[2]。
        NSETaskEnd(2,10000);
        /* 超期后不忙等追赶历史周期，恢复下一固定唤醒基准。 */
        if((TickType_t)(xTaskGetTickCount()-wake)>pdMS_TO_TICKS(10))wake=xTaskGetTickCount();
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(10));
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    static float robot_dt;
    static float robot_start;
    LOGINFO("[freeRTOS] ROBOT core Task Start");
    // 200Hz-500Hz,若有额外的控制任务如平衡步兵可能需要提升至1kHz
    TickType_t wake=xTaskGetTickCount();
    for (;;)
    {
        NSETaskBegin(3);
        robot_start = DWT_GetTimeline_ms();
        RobotTask();
        robot_dt = DWT_GetTimeline_ms() - robot_start;
#if 0 /* 7e38d39 */
        if (robot_dt > 5)
            (void)robot_dt; // 超期计数见nse_task_metrics[3]。
        NSETaskEnd(3,5000);
        /* 超期后不忙等追赶历史周期，恢复下一固定唤醒基准。 */
        if((TickType_t)(xTaskGetTickCount()-wake)>pdMS_TO_TICKS(5))wake=xTaskGetTickCount();
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(5));
#else
        /* T6-gimbal-500hz：核心控制任务周期由 5 ms(200 Hz) 提升至 2 ms(500 Hz)。 */
        if (robot_dt > 2)
            (void)robot_dt; // 超期计数见nse_task_metrics[3]。
        NSETaskEnd(3,2000);
        /* 超期后不忙等追赶历史周期，恢复下一固定唤醒基准。 */
        if((TickType_t)(xTaskGetTickCount()-wake)>pdMS_TO_TICKS(2))wake=xTaskGetTickCount();
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(2));
#endif
    }
}

__attribute__((noreturn)) void StartUITASK(void const *argument)
{
    LOGINFO("[freeRTOS] UI Task Start");
    MyUIInit();
    LOGINFO("[freeRTOS] UI Init Done, communication with ref has established");
    for (;;)
    {
        // 每给裁判系统发送一包数据会挂起一次,详见UITask函数的refereeSend()
        UITask();
        osDelay(1); // 即使没有任何UI需要刷新,也挂起一次,防止卡在UITask中无法切换
    }
}

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "robot_def.h"
#include "ins_task.h"
#include "motor_task.h"
#include "referee_task.h"
#include "master_process.h"
#include "daemon.h"
#include "board_link.h"
#include "HT04.h"
#include "buzzer.h"

#include "bsp_log.h"

osThreadId insTaskHandle;
osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId daemonTaskHandle;
osThreadId uiTaskHandle;

void StartINSTASK(void const *argument);
void StartMOTORTASK(void const *argument);
void StartDAEMONTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartUITASK(void const *argument);

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
    osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
    insTaskHandle = osThreadCreate(osThread(instask), NULL); // 由于是阻塞读取传感器,为姿态解算设置较高优先级,确保以1khz的频率执行
    // // 后续修改为读取传感器数据准备好的中断处理,

    osThreadDef(motortask, StartMOTORTASK, osPriorityNormal, 0, 256);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);

    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 128);
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);

#if !defined(NAVIGATION_USE_USART6)
    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);
#endif

    HTMotorControlInit(); // 没有注册HT电机则不会执行
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
    static float ins_start;
    static float ins_dt;
    INS_Init(); // 确保BMI088被正确初始化.
    LOGINFO("[freeRTOS] INS Task Start");
    for (;;)
    {
        // 1kHz
        ins_start = DWT_GetTimeline_ms();
        INS_Task();
        ins_dt = DWT_GetTimeline_ms() - ins_start;
        if (ins_dt > 1)
            LOGERROR("[freeRTOS] INS Task is being DELAY! dt = [%f]", &ins_dt);
        VisionSend(); // 解算完成后发送视觉数据,但是当前的实现不太优雅,后续若添加硬件触发需要重新考虑结构的组织
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    static float motor_dt;
    static float motor_start;
    LOGINFO("[freeRTOS] MOTOR Task Start");
    for (;;)
    {
        motor_start = DWT_GetTimeline_ms();
        MotorControlTask();
        motor_dt = DWT_GetTimeline_ms() - motor_start;
        if (motor_dt > 1)
            LOGERROR("[freeRTOS] MOTOR Task is being DELAY! dt = [%f]", &motor_dt);
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    static float daemon_dt;
    static float daemon_start;
    BuzzerInit();
    LOGINFO("[freeRTOS] Daemon Task Start");
    for (;;)
    {
        // 100Hz
        daemon_start = DWT_GetTimeline_ms();
        BoardLinkService(); // 任务上下文恢复CAN2；禁止在接收ISR等待Stop/Start。
        DaemonTask();
        BuzzerTask();
        daemon_dt = DWT_GetTimeline_ms() - daemon_start;
        if (daemon_dt > 10)
            LOGERROR("[freeRTOS] Daemon Task is being DELAY! dt = [%f]", &daemon_dt);
        osDelay(10);
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    static float robot_dt;
    static float robot_start;
    LOGINFO("[freeRTOS] ROBOT core Task Start");
    // 200Hz-500Hz,若有额外的控制任务如平衡步兵可能需要提升至1kHz
    for (;;)
    {
        robot_start = DWT_GetTimeline_ms();
        RobotTask();
        robot_dt = DWT_GetTimeline_ms() - robot_start;
        if (robot_dt > 5)
            LOGERROR("[freeRTOS] ROBOT core Task is being DELAY! dt = [%f]", &robot_dt);
        osDelay(5);
    }
}

__attribute__((noreturn)) void StartUITASK(void const *argument)
{
    LOGINFO("[freeRTOS] UI Task Start");
    MyUIInit();
    LOGINFO("[freeRTOS] UI Init Done, communication with ref has established");
    for (;;)
    {
        // 每给裁判系统发送一包数据会挂起一次,详见UITask函数的refereeSend()
        UITask();
        osDelay(1); // 即使没有任何UI需要刷新,也挂起一次,防止卡在UITask中无法切换
    }
}
#endif
