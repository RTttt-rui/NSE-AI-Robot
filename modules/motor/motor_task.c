#include "motor_task.h"
#include "LK9025.h"
#include "HT04.h"
#include "dji_motor.h"
#include "step_motor.h"
#include "servo_motor.h"
#include "power_control.h"
#include "bsp_jscope.h"

// 由具体应用注册需要调参的电机；默认不发送，避免不同任务混发 J-Scope 数据。
static DJIMotorInstance *jscope_motor;
static void (*jscope_callback)(void);

void MotorTaskSetJScopeCallback(void (*callback)(void))
{
    jscope_callback = callback;
}

void MotorTaskSetJScopeMotor(DJIMotorInstance *motor)
{
    jscope_motor = motor;
}

void MotorControlTask()
{
    // static uint8_t cnt = 0; 设定不同电机的任务频率
    // if(cnt%5==0) //200hz
    // if(cnt%10==0) //100hz
    DJIMotorControl();

    // 必须放在 DJIMotorControl() 之后，此时 PID 的 Ref/Measure 已是本周期最新值。
    if (jscope_callback != NULL)
    {
        jscope_callback(); // 应用选择的yaw/pitch采样函数，只发送一组四通道。
    }
    else if (jscope_motor != NULL)
    {
        /*
         * J-Scope 四通道定义（当前由 GimbalInit 注册 yaw_motor）：
         *   signal0：角度环目标值，yaw 为 IMU 多圈角度，单位 deg；
         *   signal1：角度环反馈值，yaw 为 IMU 多圈角度，单位 deg；
         *   signal2：角度环输出，同时也是速度环目标值；
         *   signal3：速度环实际反馈值，yaw 对应 IMU Gyro[2]。
         * 调试其他 DJI 电机时无需修改这里，只需更换注册的电机实例。
         */
        JScopeSend4(jscope_motor->motor_controller.angle_PID.Ref,
                    jscope_motor->motor_controller.angle_PID.Measure,
                    jscope_motor->motor_controller.speed_PID.Ref,
                    jscope_motor->motor_controller.speed_PID.Measure);
    }

    //PowerControl();
    /* 如果有对应的电机则取消注释,可以加入条件编译或者register对应的idx判断是否注册了电机 */
    LKMotorControl();

    // legacy support
    // 由于ht04电机的反馈方式为接收到一帧消息后立刻回传,以此方式连续发送可能导致总线拥塞
    // 为了保证高频率控制,HTMotor中提供了以任务方式启动控制的接口,可通过宏定义切换
    // HTMotorControl();
    // 将所有的CAN设备集中在一处发送,最高反馈频率仅能达到500Hz,为了更好的控制效果,应使用新的HTMotorControlInit()接口

    // StepMotorControl();
}
