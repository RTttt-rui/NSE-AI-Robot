/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @author  annotation and modification by NeoZeng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention INS任务的初始化不要放入实时系统!应该由application拥有实例,随后在
 *            应用层调用初始化函数.
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"

#define X 0
#define Y 1
#define Z 2

#define INS_TASK_PERIOD 1

typedef enum
{
    INS_REZERO_IDLE = 0,
    INS_REZERO_SAMPLING,
    INS_REZERO_PREPARED,
    INS_REZERO_DONE,
    INS_REZERO_FAILED, /* 历史兼容值；当前失败由INSRezeroTakeFailure按事务号单次读取。 */
} INSRezeroState;

typedef struct
{
    float Gyro[3];  // IMU机体系绕X/Y/Z角速度，rad/s；有效下标0/1/2
    float Accel[3]; // IMU机体系比力，m/s²；含静止支撑力，+Z朝上时Az约+9.81
    float Roll;    // 历史名称：实际为绕Y的ZYX俯仰角(deg)，本车抬枪正
    float Pitch;   // 历史名称：实际为绕X的ZYX横滚角(deg)
    float Yaw;     // 绕Z的偏航角(deg)，左正右负，单圈有界
    float YawTotalAngle;
} attitude_t; // 最终解算得到的角度,以及yaw转动的总角度(方便多圈控制)

typedef struct
{
    float q[4]; // 原始 IMU体->INS世界 q(wxyz)，不含云台安装转换

    float MotionAccel_b[3]; // 机体坐标加速度
    float MotionAccel_n[3]; // 绝对系加速度

    float AccelLPF; // 加速度低通滤波系数

    // bodyframe在绝对系的向量表示
    float xn[3];
    float yn[3];
    float zn[3];

    // 加速度在机体系和XY两轴的夹角
    // float atanxz;
    // float atanyz;

    // IMU量测值
    float Gyro[3];  // IMU机体系角速度，rad/s
    float Accel[3]; // IMU机体系比力，m/s²
    // 位姿
    float Roll;    // 历史名称：实际绕Y俯仰(deg)
    float Pitch;   // 历史名称：实际绕X横滚(deg)
    float Yaw;
    float YawTotalAngle;

    uint8_t init;
} INS_t;

/* 用于修正安装误差的参数 */
typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

/**
 * @brief 初始化惯导解算系统
 *
 */
attitude_t *INS_Init(void);

/**
 * @brief 此函数放入实时系统中,以1kHz频率运行
 *        p.s. osDelay(1);
 *
 */
void INS_Task(void);

/* 仅在成功提交的新q/Gyro/角度全部发布后递增；取消事务不清除，供控制器重建零位。 */
uint32_t INSRezeroGetGeneration(void);
int INS_IsValid(void);
void INSRezeroRequest(uint32_t reset_id);
void INSRezeroCommit(uint32_t reset_id);
INSRezeroState INSRezeroGetState(uint32_t reset_id);
/* Calibration errors are one-shot events. Reading one clears the event and never latches INS state. */
int INSRezeroTakeFailure(uint32_t reset_id);
void INSRezeroCancel(uint32_t reset_id);
int INS_TryGetSnapshot(float quaternion[4],float gyro[3]);

/**
 * @brief 四元数更新函数,即实现dq/dt=0.5Ωq
 *
 * @param q  四元数
 * @param gx
 * @param gy
 * @param gz
 * @param dt 距离上次调用的时间间隔
 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);

/**
 * @brief 四元数转换成欧拉角 ZYX(度)，参数历史命名 Pitch=绕X、Roll=绕Y
 *
 * @param q
 * @param Yaw
 * @param Pitch
 * @param Roll
 */
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);
void INS_GetQuaternion(float quaternion[4]);
/* 自然对齐的原始 q/gyro 同次更新快照；gyro 可传 NULL。仅供低优先级任务
 * 调用，不可在能抢占 INS 写入的中断内自旋读取。原 INS/EKF 坐标不改变。 */
void INS_GetSnapshot(float quaternion[4], float gyro[3]);

/**
 * @brief ZYX欧拉角(度)转换为四元数，参数历史命名 Pitch=绕X、Roll=绕Y
 *
 * @param Yaw
 * @param Pitch
 * @param Roll
 * @param q
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);

/**
 * @brief 机体系到惯性系的变换函数
 *
 * @param vecBF body frame
 * @param vecEF earth frame
 * @param q
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);

/**
 * @brief 惯性系转换到机体系
 *
 * @param vecEF
 * @param vecBF
 * @param q
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @author  annotation and modification by NeoZeng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention INS任务的初始化不要放入实时系统!应该由application拥有实例,随后在
 *            应用层调用初始化函数.
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"

#define X 0
#define Y 1
#define Z 2

#define INS_TASK_PERIOD 1

typedef struct
{
    float Gyro[3];  // IMU机体系绕X/Y/Z角速度，rad/s；有效下标0/1/2
    float Accel[3]; // IMU机体系比力，m/s²；含静止支撑力，+Z朝上时Az约+9.81
    float Roll;    // 历史名称：实际为绕Y的ZYX俯仰角(deg)，本车抬枪正
    float Pitch;   // 历史名称：实际为绕X的ZYX横滚角(deg)
    float Yaw;     // 绕Z的偏航角(deg)，左正右负，单圈有界
    float YawTotalAngle;
} attitude_t; // 最终解算得到的角度,以及yaw转动的总角度(方便多圈控制)

typedef struct
{
    float q[4]; // 原始 IMU体->INS世界 q(wxyz)，不含云台安装转换

    float MotionAccel_b[3]; // 机体坐标加速度
    float MotionAccel_n[3]; // 绝对系加速度

    float AccelLPF; // 加速度低通滤波系数

    // bodyframe在绝对系的向量表示
    float xn[3];
    float yn[3];
    float zn[3];

    // 加速度在机体系和XY两轴的夹角
    // float atanxz;
    // float atanyz;

    // IMU量测值
    float Gyro[3];  // IMU机体系角速度，rad/s
    float Accel[3]; // IMU机体系比力，m/s²
    // 位姿
    float Roll;    // 历史名称：实际绕Y俯仰(deg)
    float Pitch;   // 历史名称：实际绕X横滚(deg)
    float Yaw;
    float YawTotalAngle;

    uint8_t init;
} INS_t;

/* 用于修正安装误差的参数 */
typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

/**
 * @brief 初始化惯导解算系统
 *
 */
attitude_t *INS_Init(void);

/**
 * @brief 此函数放入实时系统中,以1kHz频率运行
 *        p.s. osDelay(1);
 *
 */
void INS_Task(void);

/**
 * @brief 四元数更新函数,即实现dq/dt=0.5Ωq
 *
 * @param q  四元数
 * @param gx
 * @param gy
 * @param gz
 * @param dt 距离上次调用的时间间隔
 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);

/**
 * @brief 四元数转换成欧拉角 ZYX(度)，参数历史命名 Pitch=绕X、Roll=绕Y
 *
 * @param q
 * @param Yaw
 * @param Pitch
 * @param Roll
 */
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);
void INS_GetQuaternion(float quaternion[4]);
/* 自然对齐的原始 q/gyro 同次更新快照；gyro 可传 NULL。仅供低优先级任务
 * 调用，不可在能抢占 INS 写入的中断内自旋读取。原 INS/EKF 坐标不改变。 */
void INS_GetSnapshot(float quaternion[4], float gyro[3]);

/**
 * @brief ZYX欧拉角(度)转换为四元数，参数历史命名 Pitch=绕X、Roll=绕Y
 *
 * @param Yaw
 * @param Pitch
 * @param Roll
 * @param q
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);

/**
 * @brief 机体系到惯性系的变换函数
 *
 * @param vecBF body frame
 * @param vecEF earth frame
 * @param q
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);

/**
 * @brief 惯性系转换到机体系
 *
 * @param vecEF
 * @param vecBF
 * @param q
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif
#endif
