#include "motor_task.h"
#include "LK9025.h"
#include "HT04.h"
#include "dji_motor.h"
#include "step_motor.h"
#include "servo_motor.h"

#include "chassis_power_adapter.h"
#include "chassis_jscope.h"

extern DJIMotorInstance *motor_lf;

void MotorControlTask()
{
    // static uint8_t cnt = 0; 设定不同电机的任务频率
    // if(cnt%5==0) //200hz
    // if(cnt%10==0) //100hz

    // ① PID计算,结果存入每个电机的output_current
    DJIMotorControl();

    // ② 底盘功率适配层限幅（修改底盘电机的output_current）
    ChassisPowerAdapter_LimitCurrent();

    // ②-bis 单电机功率控制：motor_lf 独立预算 30W
    // SingleMotorPower_Limit(motor_lf, 0, 20.0f);

    // ③ 将限幅后的output_current填入tx_buff并发送CAN
    DJIMotorTransmit();
#if CHASSIS_JSCOPE_ENABLE
    ChassisJScopeSample(); // 默认200Hz，只观测；在功率限制及CAN输出之后发送。
#endif

    /* LK MF9025V2 YAW：独立发送0x141/0xA1，不占用DJI的0x200/0x1FF分组报文。 */
    LKMotorControl();

    // legacy support
    // 由于ht04电机的反馈方式为接收到一帧消息后立刻回传,以此方式连续发送可能导致总线拥塞
    // 为了保证高频率控制,HTMotor中提供了以任务方式启动控制的接口,可通过宏定义切换
    // HTMotorControl();
    // 将所有的CAN设备集中在一处发送,最高反馈频率仅能达到500Hz,为了更好的控制效果,应使用新的HTMotorControlInit()接口

    // StepMotorControl();
}
