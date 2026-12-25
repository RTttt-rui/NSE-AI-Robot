#ifndef CHASSIS_JSCOPE_H
#define CHASSIS_JSCOPE_H

#include <stdint.h>
#include "rtt_monitor_config.h"

typedef struct
{
    float vx_mm_s, vy_mm_s;
    uint8_t zero_force, navigation_selected, remote_online, local_enabled, yaw_ready;
} ChassisJScopeCommand_s;

/* 只发布观测副本，不修改命令、超时、授权、功率与PID。 */
void ChassisJScopeUpdateCommand(const ChassisJScopeCommand_s *command);
/* 唯一发送点：MotorControlTask中CAN发送后调用，内部按divider降采样。 */
void ChassisJScopeSample(void);

#endif
