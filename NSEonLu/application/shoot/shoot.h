#include <stdint.h>
#ifndef SHOOT_H
#define SHOOT_H

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

uint8_t ShootFeedbackOnline(void);
uint8_t ShootCanAccept(void);
uint16_t ShootFault(void);
uint32_t ShootCompletedCycles(void);
void ShootJScopeSendLoader(void);
#endif // SHOOT_H
