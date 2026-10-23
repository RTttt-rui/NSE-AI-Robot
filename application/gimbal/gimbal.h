#ifndef GIMBAL_H
#define GIMBAL_H

/* JScope只有一组四通道：一次选择一个轴，不可同时调用两个发送函数。
 * 0=关闭电机PID波形(恢复CMD原视觉波形)，1=pitch，2=yaw。
 * 修改后重新编译；两个轴均输出：位置目标deg、位置反馈deg、
 * 速度目标rad/s、速度反馈rad/s。默认调试pitch。 */
#define GIMBAL_JSCOPE_OFF   0
#define GIMBAL_JSCOPE_PITCH 1
#define GIMBAL_JSCOPE_YAW   2
#define GIMBAL_JSCOPE_AXIS GIMBAL_JSCOPE_YAW

#if GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_OFF && \
    GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_PITCH && \
    GIMBAL_JSCOPE_AXIS != GIMBAL_JSCOPE_YAW
#error Invalid GIMBAL_JSCOPE_AXIS
#endif

/* 供电机任务在DJIMotorControl之后调用，读取最近计算的PID Ref/Measure。
 * GimbalInit按GIMBAL_JSCOPE_AXIS注册其中一个，其他任务不要重复调用。 */
void GimbalJScopeSendPitch(void);
void GimbalJScopeSendYaw(void);

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();

#endif // GIMBAL_H
