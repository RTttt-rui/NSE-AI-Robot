#pragma once
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

// 板级模式选择：三者只能启用一个。
// ONE_BOARD 表示云台、底盘、发射、命令解析都运行在同一块控制板上。
// 双板模式下，CHASSIS_BOARD 只运行底盘应用，GIMBAL_BOARD 运行命令/云台/发射应用，
// 两块板通过 CANComm 传递 Chassis_Ctrl_Cmd_s 和 Chassis_Upload_Data_s。
/* NSE_LOWER_BOARD是整车职责；旧板型宏仅兼容本板应用编译/消息中心。
 * 下板虽保留ONE_BOARD本地发布订阅，整车已是CAN2双板，绝非切掉CMD/LK的旧CHASSIS_BOARD。 */
#define NSE_LOWER_BOARD 1
#define ONE_BOARD  // 单板控制整车
// #define CHASSIS_BOARD  // 底盘板（双板模式）
// #define GIMBAL_BOARD   // 云台板（双板模式）

// 视觉通信接口选择：VCP 表示 USB 虚拟串口；UART 表示普通硬件串口。
#define VISION_USE_VCP  // 视觉数据通过VCP传输
// #define VISION_USE_UART  // 视觉数据通过普通硬件串口传输

// 导航通信接口选择。
// NAVIGATION_USE_USART6 沿用旧名称作为导航模式开关：USART1连接ROS雷达/导航，USART6连接裁判系统。
// 底盘不会再次注册USART6或启动UI任务；功率上限暂用下面的默认值。
#define NAVIGATION_USE_USART6  // 导航模式：USART1导航，USART6裁判系统
/* 来源7938118：原默认80W；用户2026-11-15要求本轮固定100W，当前由ChassisSetPowerLimit使用。 */
#if 0
#define NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT 80u
#else
#define NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT 100u // 当前四轮总功率上限，单位W
#endif

/* 雷达联调专用：1=导航档回传假裁判数据，0=完全沿用真实裁判回传。
 * 默认开启；允许编译命令用-DNAVIGATION_FAKE_REFEREE_ENABLE=0覆盖，勿在历史快照内修改。
 * 只覆盖USART1发给雷达的hp/is_recover/self_status，不修改内部裁判状态或运动授权。
 * 有效导航档进入时从0秒计时，96秒起恢复真实数据；退出/停止/遥控失联后重新拨入重启。 */
#ifndef NAVIGATION_FAKE_REFEREE_ENABLE
#define NAVIGATION_FAKE_REFEREE_ENABLE 1
#endif
#if NAVIGATION_FAKE_REFEREE_ENABLE != 0 && NAVIGATION_FAKE_REFEREE_ENABLE != 1
#error NAVIGATION_FAKE_REFEREE_ENABLE must be 0 or 1
#endif

// LK YAW 固定机械零位和随动上电保护。
// 按厂家示例和V2.36的16 bit反馈处理；固定零位23200来自本车机械标定，
// 不是LK协议规定的通用值。只有反馈连续稳定且从零位附近启动，才允许底盘随动。
#define YAW_CHASSIS_ALIGN_ECD 13100U
#define YAW_ENCODER_COUNTS_PER_REV 65536L
#define YAW_ENCODER_HALF_RANGE 32768L
#define YAW_ENCODER_DEG_PER_COUNT (360.0f / (float)YAW_ENCODER_COUNTS_PER_REV)
#define YAW_ENCODER_MAX_STEP_COUNTS 4096L  // 相邻反馈最大合理跳变，约22.5deg
#define YAW_FOLLOW_FEEDBACK_SETTLE_MS 500.0f  // LK连续在线后等待时间
#define YAW_STARTUP_HOME_ENABLE 1U  // 上电先让YAW回到下面的编码器目标
#define YAW_STARTUP_HOME_TOLERANCE_COUNTS 128L  // 回零完成容差，约0.7deg
#define YAW_STARTUP_HOME_SPEED_RAD_S 2.0f  // 直接采用6e96341已验证的YAW转速，约115deg/s
#define YAW_STARTUP_HOME_TIMEOUT_MS 6000.0f  // 2rad/s走完最远半圈约1.6s，留余量后超时锁止
#define YAW_STARTUP_HOME_MAX_TRAVEL_COUNTS 40000L  // 单次回零最大累计行程，防方向/反馈错误
#define YAW_ENCODER_HOLD_DEADBAND_COUNTS 100L  // 回中机械保持死区：容忍约100个编码器静态误差
#define YAW_ENCODER_HOLD_DEADBAND_DEG ((float)YAW_ENCODER_HOLD_DEADBAND_COUNTS * YAW_ENCODER_DEG_PER_COUNT)
#define YAW_ENCODER_HOLD_MAX_SPEED_RAD_S 1.0f  // 回中纠偏限速；上电回零仍使用上面的2rad/s
/* 退出小陀螺/导航并进入右上随动档时，单独提高本次机械回中上限。
 * 远处最多1.5rad/s（约86deg/s）；2~10deg内逐步退回原1rad/s，
 * 近零位保持原控制行为。未提高PID、400驱动限幅或放宽到位容差。 */
#define YAW_MODE_RETURN_MAX_SPEED_RAD_S 1.5f
#define YAW_MODE_RETURN_SLOW_ZONE_DEG 10.0f
#define YAW_MODE_RETURN_BASE_ZONE_DEG 2.0f
#define YAW_FOLLOW_REMOTE_INPUT_MAX 660.0f
#define YAW_FOLLOW_REMOTE_DEADBAND 30.0f
#define YAW_FOLLOW_MAX_SPEED_RAD_S 2.0f  // 参考6e96341，随动时云台/底盘共同目标角速度上限
#define YAW_FOLLOW_MAX_SPEED_DEG_S (YAW_FOLLOW_MAX_SPEED_RAD_S * 57.2957795f)

/* 下板大Yaw视觉协同：小Yaw偏差超过25°柔和跟随，回拉至±8°内停止；无目标300ms后按1圈/2s扫描。 */
#define YAW_VISION_ASSIST_OFF    0U
#define YAW_VISION_ASSIST_FOLLOW 1U
#define YAW_VISION_ASSIST_SCAN   2U

#define YAW_VISION_FOLLOW_ENTER_DEG 25.0f
#if 0 /* bb4dc53 */
#define YAW_VISION_FOLLOW_EXIT_DEG 5.0f
#define YAW_VISION_FOLLOW_KP 0.025f
#define YAW_VISION_FOLLOW_MIN_SPEED_RAD_S 0.15f
#define YAW_VISION_FOLLOW_MAX_SPEED_RAD_S 0.80f
#else
#define YAW_VISION_FOLLOW_EXIT_DEG 8.0f
#define YAW_VISION_FOLLOW_KP 0.030f
#define YAW_VISION_FOLLOW_MIN_SPEED_RAD_S 0.40f
#define YAW_VISION_FOLLOW_MAX_SPEED_RAD_S 0.90f
#endif
#define YAW_VISION_FOLLOW_DIR (1.0f)
#define YAW_VISION_SCAN_PERIOD_S 2.0f
#define YAW_VISION_SCAN_SPEED_RAD_S (6.2831853f / YAW_VISION_SCAN_PERIOD_S)
#define YAW_VISION_SCAN_DIR (1.0f)
#define YAW_VISION_SCAN_DELAY_MS 300u
#define YAW_VISION_SMALL_YAW_MAX_VALID_DEG 180.0f

// 以下参数仅保留给旧DJI云台代码参考。
#define YAW_CHASSIS_ALIGN_ANGLE_DEG 0.0f
#define YAW_ECD_GREATER_THAN_4096 0
#define PITCH_HORIZON_ECD 3412  // pitch 水平时的编码器值
#define PITCH_MAX_ANGLE 0  // pitch 最大角度限制，单位 deg；当前为 0 表示未配置
#define PITCH_MIN_ANGLE 0  // pitch 最小角度限制，单位 deg；当前为 0 表示未配置

// 发射机构参数。
#define ONE_BULLET_DELTA_ANGLE 36  // 拨一发弹丸时拨盘输出轴需要转过的角度，单位 deg
#define REDUCTION_RATIO_LOADER 19.0f  // 拨弹电机减速比，用于电机角度和拨盘角度换算
#define NUM_PER_CIRCLE 10  // 拨盘一圈对应的弹丸数量

// 底盘几何参数，单位 mm。
#define WHEEL_BASE 350  // 前后轮中心距，单位 mm
#define TRACK_WIDTH 300  // 左右轮中心距，单位 mm
#define CENTER_GIMBAL_OFFSET_X 0  // 云台旋转中心相对底盘几何中心的 x 向偏移，单位 mm
#define CENTER_GIMBAL_OFFSET_Y 0  // 云台旋转中心相对底盘几何中心的 y 向偏移，单位 mm
#define RADIUS_WHEEL 75  // 轮半径，若做严格 m/s 到电机角速度换算会用到
#define REDUCTION_RATIO_WHEEL 19.0f  // 底盘 M3508 减速比，常见 C620+M3508 为 19:1
// 轮缘线速度 mm/s -> M3508 电机转子角速度 deg/s
// 180 / pi ≈ 57.2957795
#define CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS  (REDUCTION_RATIO_WHEEL * 57.2957795f / RADIUS_WHEEL)
/* 2026-11-15用户确认：相对平行轮平面垂直间距465mm；与旧麦轮轴距/轮距分离。 */
#define CHASSIS_OMNI_PARALLEL_SPACING_MM 465.0f
#define CHASSIS_OMNI_LEVER_MM (CHASSIS_OMNI_PARALLEL_SPACING_MM / 2.0f)
/* 仅四轮M3508速度/电流PID输出限幅；16384为C620的20A协议命令端点。
 * 来源e4bc9eb旧值：CHASSIS_MOTOR_CURRENT_LIMIT_RAW 16384.0f（更早7938118为15000）。
 * 2026-11-18因运动时触发供电保护，降至10000（约12.2A）以降低峰值力矩；
 * 当前生效值见下方，两环共用，真实输出仍受总功率限制。 */
#define CHASSIS_MOTOR_CURRENT_LIMIT_RAW 10000.0f


// IMU 坐标轴到云台坐标轴的方向系数。
// 若某轴反馈方向与控制正方向相反，将对应值改为 -1。
#define GYRO2GIMBAL_DIR_YAW 1  // yaw 轴方向系数，1=同向，-1=反向
#define GYRO2GIMBAL_DIR_PITCH 1  // pitch 轴方向系数，1=同向，-1=反向
#define GYRO2GIMBAL_DIR_ROLL 1  // roll 轴方向系数，1=同向，-1=反向

// 底盘实际 yaw 角速度，单位 deg/s。
// chassis.c 通过 offset_angle 微分估算，供云台 yaw 前馈使用。
extern float chassis_wz_for_gimbal;  // 底盘实际 yaw 角速度，单位 deg/s，由 chassis.c 更新

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

// 底盘电机 CAN ID，对应 C620/M3508 电调拨码。
// LF/RF/LB/RB 分别表示左前、右前、左后、右后。
#define CHASSIS_MOTOR_LF_ID 4  // 左前底盘电机 CAN ID
#define CHASSIS_MOTOR_RF_ID 1  // 右前底盘电机 CAN ID
#define CHASSIS_MOTOR_LB_ID 3  // 左后底盘电机 CAN ID
#define CHASSIS_MOTOR_RB_ID 2  // 右后底盘电机 CAN ID

// 底盘电机输出方向反转标志：0=不反转，1=反转。
// 该标志会在 DJI 电机 PID 输出阶段对参考值取反，用于适配安装方向。
#define CHASSIS_MOTOR_LF_REVERSE 1  // 左前底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_RF_REVERSE 1  // 右前底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_LB_REVERSE 1  // 左后底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_RB_REVERSE 1  // 右后底盘电机是否反转，0=不反转，1=反转

// 底盘运动学类型和命令方向修正。
// 只需修改 CHASSIS_DRIVE_TYPE，即可在 chassis.c 中切换对应的运动学解算：
//   CHASSIS_DRIVE_MECANUM：麦克纳姆轮，使用 MecanumCalculate()
//   CHASSIS_DRIVE_OMNI_X ：X 型四全向轮，使用 OmniCalculate()
#define CHASSIS_DRIVE_MECANUM 0  // 麦克纳姆轮
#define CHASSIS_DRIVE_OMNI_X 1  // X 型四全向轮
#define CHASSIS_DRIVE_TYPE CHASSIS_DRIVE_OMNI_X  // 当前底盘运动学类型

#if (CHASSIS_DRIVE_TYPE != CHASSIS_DRIVE_MECANUM) && \
    (CHASSIS_DRIVE_TYPE != CHASSIS_DRIVE_OMNI_X)
#error Invalid CHASSIS_DRIVE_TYPE! Select CHASSIS_DRIVE_MECANUM or CHASSIS_DRIVE_OMNI_X.
#endif
#define CHASSIS_CMD_DIR_TRIM_DEG 0.0f  // 平动命令方向零偏修正，单位 deg

// 底盘随云台YAW的外环参数。目标offset_angle=0，即LK编码器回到23900。
// 左摇杆目标角速度作前馈，编码器PD只消除剩余相对偏差；3508自身仍使用速度/电流内环。
// 底盘随动死区（带迟滞）：|offset_angle| 小于死区下限时底盘不输出纠偏，让云台电机
// 自己用编码器角度环精对中；底盘只在误差明显时才追一次，避免两套回路围绕机械齿隙
// 反复对顶、导致云台电机来回微振并加速磨损。上限必须大于下限，防止边界附近抖振。
#define CHASSIS_FOLLOW_DEADBAND_DEG 1.0f  // 死区下限：进入该范围立即停止纠偏，约182个16bit计数
#define CHASSIS_FOLLOW_RESUME_ERROR_DEG 1.8f  // 死区上限：超过该范围才恢复纠偏
#define CHASSIS_FOLLOW_KP 1.2f  // 角度误差到旋转速度的比例，单位(deg/s)/deg
#define CHASSIS_FOLLOW_KD 0.10f  // 相对角速度阻尼，单位s
#define CHASSIS_FOLLOW_D_FILTER 0.15f  // 误差微分一阶滤波中新样本权重
#define CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S 360.0f  // 微分限幅，隔离单帧噪声
#define CHASSIS_FOLLOW_MAX_WZ_DEG_S 130.0f  // 必须覆盖2rad/s云台命令，单位deg/s
#define CHASSIS_FOLLOW_MAX_ACCEL_DEG_S2 300.0f  // 加速斜坡，单位deg/s^2
#define CHASSIS_FOLLOW_MAX_DECEL_DEG_S2 500.0f  // 减速/反向斜坡，单位deg/s^2
#define CHASSIS_FOLLOW_ABORT_ERROR_DEG 90.0f  // 大角度才判异常，避免2rad/s正常跟随误触发
#define CHASSIS_FOLLOW_FAULT_RECOVER_ERROR_DEG 5.0f  // 云台回中后自动解除随动锁止
#define CHASSIS_FOLLOW_DIRECTION (-1.0f)  // 跟随方向；若误差越转越大，实机确认后改为1.0f
#define CHASSIS_FOLLOW_FEEDFORWARD_DIRECTION 1.0f  // 左摇杆正YAW速度到底盘wz的方向映射

// 小陀螺自旋目标，单位 deg/s。底盘按此转速自旋，云台反向转到锁住世界方向；
// 该值必须小于云台电机的实际最大反旋转速，否则云台跟不上。实机若跟不上就调低。
/* 2026-11-08用户确认原小陀螺效果良好：默认恢复e563b96相对角差分+PI。
 * 为0时才使用稳定性分支的限幅斜坡方案，旧方案留存供对照。
 * PI目标由下方CHASSIS_ROTATE_TARGET_WZ_DEG_S设置，不是最终运动命令的硬上限。 */
#define CHASSIS_ROTATE_USE_RELATIVE_PI 1U
/* 以下三个参数只供USE_RELATIVE_PI=0的备用斜坡分支使用。 */
#define CHASSIS_ROTATE_MAX_WZ_DEG_S 1000.0f
#define CHASSIS_ROTATE_ACCEL_DEG_S2 300.0f
#define CHASSIS_ROTATE_DECEL_DEG_S2 500.0f
/* 来源e4bc9eb旧值：CHASSIS_ROTATE_TARGET_WZ_DEG_S 1000.0f；
 * 2026-11-18按用户要求减半，当前生效值见下方，原PI及备用斜坡参数保持。 */
#define CHASSIS_ROTATE_TARGET_WZ_DEG_S 500.0f
/* 小陀螺估算底盘世界角速度时扣除大Yaw自身IMU世界角速度的方向系数（与offset_angle同向为+1.0f）。 */
#define CHASSIS_ROTATE_GIMBAL_WZ_DIR (1.0f)

// 单轮测试模式。
// 启用后 ChassisTask 会忽略正常 vx/vy/wz，仅让 CHASSIS_WHEEL_TEST_TARGET 指定的轮子
// 以 CHASSIS_WHEEL_TEST_SPEED 运行，便于检查电机 ID、方向和安装位置。
#define CHASSIS_WHEEL_TEST_DISABLE 0  // 关闭单轮测试
#define CHASSIS_WHEEL_TEST_ENABLE 1  // 开启单轮测试
#define CHASSIS_WHEEL_TEST_MODE CHASSIS_WHEEL_TEST_DISABLE  // 当前单轮测试开关
#define CHASSIS_WHEEL_TEST_LF 0  // 左前轮测试编号
#define CHASSIS_WHEEL_TEST_RF 1  // 右前轮测试编号
#define CHASSIS_WHEEL_TEST_LB 2  // 左后轮测试编号
#define CHASSIS_WHEEL_TEST_RB 3  // 右后轮测试编号
#define CHASSIS_WHEEL_TEST_TARGET CHASSIS_WHEEL_TEST_LF  // 单轮测试目标轮
#define CHASSIS_WHEEL_TEST_SPEED 1500.0f  // 单轮测试速度命令，单位 deg/s

#pragma pack(1)

typedef enum
{
    ROBOT_STOP = 0,  // 机器人急停/失能，命令层会让各应用进入零力或关闭状态
    ROBOT_READY,  // 机器人正常工作，命令层按输入源生成控制量
} Robot_Status_e;

typedef enum
{
    APP_OFFLINE = 0,  // 应用或模块离线
    APP_ONLINE,  // 应用或模块在线
    APP_ERROR,  // 应用或模块在线但状态异常
} App_Status_e;

typedef enum
{
    CHASSIS_ZERO_FORCE = 0,  // 零力/急停模式，底盘电机输出电流为 0
    CHASSIS_ROTATE,  // 小陀螺模式，底盘自旋同时保留平动能力
    CHASSIS_NO_FOLLOW,  // 不跟随云台，保留上层 wz，平动方向按底盘坐标系解释
    CHASSIS_FOLLOW_GIMBAL_YAW,  // 跟随云台 yaw，根据 offset_angle 生成旋转速度
} chassis_mode_e;

typedef enum
{
    GIMBAL_ZERO_FORCE = 0,  // 云台零力/急停
    GIMBAL_FREE_MODE,  // 随动档按电机编码器闭环，机械对齐目标为YAW_CHASSIS_ALIGN_ECD
    GIMBAL_GYRO_MODE,  // 云台按 IMU 姿态闭环，常用于正常射击/导航
    GIMBAL_REZERO_MODE = 4, // 仅人工复位事务可申请的大小Yaw机械回中与保持
} gimbal_mode_e;

typedef enum
{
    SHOOT_OFF = 0,  // 发射机构关闭
    SHOOT_ON,  // 发射机构允许工作
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0,  // 摩擦轮关闭
    FRICTION_ON,  // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0,  // 弹舱盖打开
    LID_CLOSE,  // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 拨弹停止
    LOAD_REVERSE,  // 反转退弹/解堵
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三连发
    LOAD_BURSTFIRE,  // 连发
} loader_mode_e;

typedef struct
{
    float chassis_power_mx;  // 底盘功率上限或功率相关数据，保留给功率管理扩展
} Chassis_Power_Data_s;

typedef struct
{
    float vx;  // 平动 x 方向速度命令；底盘坐标系下 x 正方向为车头向前
    float vy;  // 平动 y 方向速度命令；底盘坐标系下 y 正方向为车体右侧
    float wz;  // 旋转速度命令，单位 deg/s；部分模式会在 chassis.c 中重写
    float offset_angle;  // 云台正方向相对底盘正方向的夹角，单位 deg
    float follow_wz_feedforward;  // 随动模式共同YAW角速度前馈，单位deg/s
    uint8_t gimbal_yaw_follow_ready;  // LK反馈通过上电安全检查后为1，否则底盘随动必须保持0
    chassis_mode_e chassis_mode;  // 底盘控制模式
    int chassis_speed_buff;  // 速度/功率档位预留字段，当前主要由键鼠模式赋值
    float gimbal_wz_deg_s; // 大Yaw平台自身IMU世界角速度，deg/s，供小陀螺扣除大Yaw扫描/跟随耦合
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float yaw;  // yaw 目标角或增量，具体含义由云台模式决定
    float yaw_speed_cmd;  // LK yaw实时速度输入，直接来自遥控/鼠标原始控制量，云台任务内做死区和限幅
    float pitch;  // pitch 目标角或增量，具体含义由云台模式决定
    float chassis_rotate_wz;  // 底盘旋转角速度前馈/协同控制量，预留给云台使用
    uint8_t chassis_follow_active;  // 为1时FREE模式锁定编码器YAW_CHASSIS_ALIGN_ECD，不启用IMU自稳
    uint32_t reset_id; // 本地CMD到云台任务的幂等复位事务号
    uint8_t reset_phase; // NSERezeroPhase；复位权限与普通工作授权分离
    gimbal_mode_e gimbal_mode;  // 云台控制模式
    float vision_yaw_speed_rad_s;  // 大Yaw视觉协同角速度命令，rad/s
    uint8_t vision_yaw_assist_active;  // YAW_VISION_ASSIST_*
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    shoot_mode_e shoot_mode;  // 发射总开关
    loader_mode_e load_mode;  // 拨弹模式
    lid_mode_e lid_mode;  // 弹舱盖模式
    friction_mode_e friction_mode;  // 摩擦轮模式
    Bullet_Speed_e bullet_speed;  // 目标弹速档位/裁判系统弹速上限
    uint8_t rest_heat;  // 剩余热量，来自裁判系统反馈
    float shoot_rate;  // 期望射频，单位发/s
} Shoot_Ctrl_Cmd_s;

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)
    // attitude_t chassis_imu_data;
#endif
    uint8_t rest_heat;  // 底盘侧转发的剩余热量
    Bullet_Speed_e bullet_speed;  // 底盘侧转发的弹速限制
    Enemy_Color_e enemy_color;  // 敌方颜色，用于视觉识别
} Chassis_Upload_Data_s;

typedef struct
{
    attitude_t gimbal_imu_data;  // 云台 IMU 姿态数据
    float yaw_motor_single_round_angle;  // LK YAW原始单圈机械角度，单位 deg
    float yaw_encoder_relative_angle;  // 当前编码器相对固定YAW_CHASSIS_ALIGN_ECD的最短角差，范围[-180, 180)
    float yaw_imu_control_angle;  // IMU原始YawTotalAngle，不再减去上电软件零位
    int32_t yaw_encoder_error_count;  // 当前编码器值减YAW_CHASSIS_ALIGN_ECD后的16bit环绕计数差
    uint16_t yaw_encoder_ecd;  // LK回复帧DATA[6:7]的原始编码器值
    uint8_t yaw_follow_ready;  // LK反馈稳定且上电回零完成后为1
    float yaw_speed_rad_s; // LK反馈角速度，复位事务用于静止确认
    uint8_t yaw_feedback_online; // LK和反馈daemon在线，允许进入人工复位流程
    uint32_t rezero_home_id; // 仅该复位事务实际回到编码器中心后发布
    uint8_t rezero_fault; // 本次人工回中故障脉冲，CMD接收后取消事务
} Gimbal_Upload_Data_s;

typedef struct
{
    // Reserved for future feedback fields.
} Shoot_Upload_Data_s;

#pragma pack()

#endif // ROBOT_DEF_H


/* =============================================================================
 * 历史完整源码留存（只供对照，不参与当前编译）
 * 来源：CAN2改造前提交6d6860f，原路径：NSE-AI-Roboat/application/robot_def.h
 * 当前生效实现位于本文件上方。按用户要求保留过去代码，不用删除代替停用。
 * 该区是历史快照；若要恢复旧方案，需要同时核对协议、角色、接口和构建，不能单独启用。
 * ============================================================================= */
#if 0 /* NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN */
#pragma once
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

// 板级模式选择：三者只能启用一个。
// ONE_BOARD 表示云台、底盘、发射、命令解析都运行在同一块控制板上。
// 双板模式下，CHASSIS_BOARD 只运行底盘应用，GIMBAL_BOARD 运行命令/云台/发射应用，
// 两块板通过 CANComm 传递 Chassis_Ctrl_Cmd_s 和 Chassis_Upload_Data_s。
#define ONE_BOARD  // 单板控制整车
// #define CHASSIS_BOARD  // 底盘板（双板模式）
// #define GIMBAL_BOARD   // 云台板（双板模式）

// 视觉通信接口选择：VCP 表示 USB 虚拟串口；UART 表示普通硬件串口。
#define VISION_USE_VCP  // 视觉数据通过VCP传输
// #define VISION_USE_UART  // 视觉数据通过普通硬件串口传输

// 导航通信接口选择。
// NAVIGATION_USE_USART6 沿用旧名称作为导航模式开关：USART1连接ROS雷达/导航，USART6连接裁判系统。
// 底盘不会再次注册USART6或启动UI任务；功率上限暂用下面的默认值。
#define NAVIGATION_USE_USART6  // 导航模式：USART1导航，USART6裁判系统
#define NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT 80u  // 无裁判系统功率数据时使用的默认底盘功率上限，单位 W

// LK YAW 固定机械零位和随动上电保护。
// 按厂家示例和V2.36的16 bit反馈处理；固定零位23200来自本车机械标定，
// 不是LK协议规定的通用值。只有反馈连续稳定且从零位附近启动，才允许底盘随动。
#define YAW_CHASSIS_ALIGN_ECD 13100U
#define YAW_ENCODER_COUNTS_PER_REV 65536L
#define YAW_ENCODER_HALF_RANGE 32768L
#define YAW_ENCODER_DEG_PER_COUNT (360.0f / (float)YAW_ENCODER_COUNTS_PER_REV)
#define YAW_ENCODER_MAX_STEP_COUNTS 4096L  // 相邻反馈最大合理跳变，约22.5deg
#define YAW_FOLLOW_FEEDBACK_SETTLE_MS 500.0f  // LK连续在线后等待时间
#define YAW_STARTUP_HOME_ENABLE 1U  // 上电先让YAW回到下面的编码器目标
#define YAW_STARTUP_HOME_TOLERANCE_COUNTS 128L  // 回零完成容差，约0.7deg
#define YAW_STARTUP_HOME_SPEED_RAD_S 2.0f  // 直接采用6e96341已验证的YAW转速，约115deg/s
#define YAW_STARTUP_HOME_TIMEOUT_MS 6000.0f  // 2rad/s走完最远半圈约1.6s，留余量后超时锁止
#define YAW_STARTUP_HOME_MAX_TRAVEL_COUNTS 40000L  // 单次回零最大累计行程，防方向/反馈错误
#define YAW_ENCODER_HOLD_DEADBAND_COUNTS 100L  // 回中机械保持死区：容忍约100个编码器静态误差
#define YAW_ENCODER_HOLD_DEADBAND_DEG ((float)YAW_ENCODER_HOLD_DEADBAND_COUNTS * YAW_ENCODER_DEG_PER_COUNT)
#define YAW_ENCODER_HOLD_MAX_SPEED_RAD_S 1.0f  // 回中纠偏限速；上电回零仍使用上面的2rad/s
#define YAW_FOLLOW_REMOTE_INPUT_MAX 660.0f
#define YAW_FOLLOW_REMOTE_DEADBAND 30.0f
#define YAW_FOLLOW_MAX_SPEED_RAD_S 2.0f  // 参考6e96341，随动时云台/底盘共同目标角速度上限
#define YAW_FOLLOW_MAX_SPEED_DEG_S (YAW_FOLLOW_MAX_SPEED_RAD_S * 57.2957795f)

// 以下参数仅保留给旧DJI云台代码参考。
#define YAW_CHASSIS_ALIGN_ANGLE_DEG 0.0f
#define YAW_ECD_GREATER_THAN_4096 0
#define PITCH_HORIZON_ECD 3412  // pitch 水平时的编码器值
#define PITCH_MAX_ANGLE 0  // pitch 最大角度限制，单位 deg；当前为 0 表示未配置
#define PITCH_MIN_ANGLE 0  // pitch 最小角度限制，单位 deg；当前为 0 表示未配置

// 发射机构参数。
#define ONE_BULLET_DELTA_ANGLE 36  // 拨一发弹丸时拨盘输出轴需要转过的角度，单位 deg
#define REDUCTION_RATIO_LOADER 19.0f  // 拨弹电机减速比，用于电机角度和拨盘角度换算
#define NUM_PER_CIRCLE 10  // 拨盘一圈对应的弹丸数量

// 底盘几何参数，单位 mm。
#define WHEEL_BASE 350  // 前后轮中心距，单位 mm
#define TRACK_WIDTH 300  // 左右轮中心距，单位 mm
#define CENTER_GIMBAL_OFFSET_X 0  // 云台旋转中心相对底盘几何中心的 x 向偏移，单位 mm
#define CENTER_GIMBAL_OFFSET_Y 0  // 云台旋转中心相对底盘几何中心的 y 向偏移，单位 mm
#define RADIUS_WHEEL 75  // 轮半径，若做严格 m/s 到电机角速度换算会用到
#define REDUCTION_RATIO_WHEEL 19.0f  // 底盘 M3508 减速比，常见 C620+M3508 为 19:1
// 轮缘线速度 mm/s -> M3508 电机转子角速度 deg/s
// 180 / pi ≈ 57.2957795
#define CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS  (REDUCTION_RATIO_WHEEL * 57.2957795f / RADIUS_WHEEL)


// IMU 坐标轴到云台坐标轴的方向系数。
// 若某轴反馈方向与控制正方向相反，将对应值改为 -1。
#define GYRO2GIMBAL_DIR_YAW 1  // yaw 轴方向系数，1=同向，-1=反向
#define GYRO2GIMBAL_DIR_PITCH 1  // pitch 轴方向系数，1=同向，-1=反向
#define GYRO2GIMBAL_DIR_ROLL 1  // roll 轴方向系数，1=同向，-1=反向

// 底盘实际 yaw 角速度，单位 deg/s。
// chassis.c 通过 offset_angle 微分估算，供云台 yaw 前馈使用。
extern float chassis_wz_for_gimbal;  // 底盘实际 yaw 角速度，单位 deg/s，由 chassis.c 更新

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

// 底盘电机 CAN ID，对应 C620/M3508 电调拨码。
// LF/RF/LB/RB 分别表示左前、右前、左后、右后。
#define CHASSIS_MOTOR_LF_ID 4  // 左前底盘电机 CAN ID
#define CHASSIS_MOTOR_RF_ID 1  // 右前底盘电机 CAN ID
#define CHASSIS_MOTOR_LB_ID 3  // 左后底盘电机 CAN ID
#define CHASSIS_MOTOR_RB_ID 2  // 右后底盘电机 CAN ID

// 底盘电机输出方向反转标志：0=不反转，1=反转。
// 该标志会在 DJI 电机 PID 输出阶段对参考值取反，用于适配安装方向。
#define CHASSIS_MOTOR_LF_REVERSE 1  // 左前底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_RF_REVERSE 1  // 右前底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_LB_REVERSE 1  // 左后底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_RB_REVERSE 1  // 右后底盘电机是否反转，0=不反转，1=反转

// 底盘运动学类型和命令方向修正。
// 只需修改 CHASSIS_DRIVE_TYPE，即可在 chassis.c 中切换对应的运动学解算：
//   CHASSIS_DRIVE_MECANUM：麦克纳姆轮，使用 MecanumCalculate()
//   CHASSIS_DRIVE_OMNI_X ：X 型四全向轮，使用 OmniCalculate()
#define CHASSIS_DRIVE_MECANUM 0  // 麦克纳姆轮
#define CHASSIS_DRIVE_OMNI_X 1  // X 型四全向轮
#define CHASSIS_DRIVE_TYPE CHASSIS_DRIVE_OMNI_X  // 当前底盘运动学类型

#if (CHASSIS_DRIVE_TYPE != CHASSIS_DRIVE_MECANUM) && \
    (CHASSIS_DRIVE_TYPE != CHASSIS_DRIVE_OMNI_X)
#error Invalid CHASSIS_DRIVE_TYPE! Select CHASSIS_DRIVE_MECANUM or CHASSIS_DRIVE_OMNI_X.
#endif
#define CHASSIS_CMD_DIR_TRIM_DEG 0.0f  // 平动命令方向零偏修正，单位 deg

// 底盘随云台YAW的外环参数。目标offset_angle=0，即LK编码器回到23900。
// 左摇杆目标角速度作前馈，编码器PD只消除剩余相对偏差；3508自身仍使用速度/电流内环。
// 底盘随动死区（带迟滞）：|offset_angle| 小于死区下限时底盘不输出纠偏，让云台电机
// 自己用编码器角度环精对中；底盘只在误差明显时才追一次，避免两套回路围绕机械齿隙
// 反复对顶、导致云台电机来回微振并加速磨损。上限必须大于下限，防止边界附近抖振。
#define CHASSIS_FOLLOW_DEADBAND_DEG 1.0f  // 死区下限：进入该范围立即停止纠偏，约182个16bit计数
#define CHASSIS_FOLLOW_RESUME_ERROR_DEG 1.8f  // 死区上限：超过该范围才恢复纠偏
#define CHASSIS_FOLLOW_KP 1.2f  // 角度误差到旋转速度的比例，单位(deg/s)/deg
#define CHASSIS_FOLLOW_KD 0.10f  // 相对角速度阻尼，单位s
#define CHASSIS_FOLLOW_D_FILTER 0.15f  // 误差微分一阶滤波中新样本权重
#define CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S 360.0f  // 微分限幅，隔离单帧噪声
#define CHASSIS_FOLLOW_MAX_WZ_DEG_S 130.0f  // 必须覆盖2rad/s云台命令，单位deg/s
#define CHASSIS_FOLLOW_MAX_ACCEL_DEG_S2 300.0f  // 加速斜坡，单位deg/s^2
#define CHASSIS_FOLLOW_MAX_DECEL_DEG_S2 500.0f  // 减速/反向斜坡，单位deg/s^2
#define CHASSIS_FOLLOW_ABORT_ERROR_DEG 90.0f  // 大角度才判异常，避免2rad/s正常跟随误触发
#define CHASSIS_FOLLOW_FAULT_RECOVER_ERROR_DEG 5.0f  // 云台回中后自动解除随动锁止
#define CHASSIS_FOLLOW_DIRECTION (-1.0f)  // 跟随方向；若误差越转越大，实机确认后改为1.0f
#define CHASSIS_FOLLOW_FEEDFORWARD_DIRECTION 1.0f  // 左摇杆正YAW速度到底盘wz的方向映射

// 小陀螺自旋目标，单位 deg/s。底盘按此转速自旋，云台反向转到锁住世界方向；
// 该值必须小于云台电机的实际最大反旋转速，否则云台跟不上。实机若跟不上就调低。
#define CHASSIS_ROTATE_TARGET_WZ_DEG_S 1000.0f

// 单轮测试模式。
// 启用后 ChassisTask 会忽略正常 vx/vy/wz，仅让 CHASSIS_WHEEL_TEST_TARGET 指定的轮子
// 以 CHASSIS_WHEEL_TEST_SPEED 运行，便于检查电机 ID、方向和安装位置。
#define CHASSIS_WHEEL_TEST_DISABLE 0  // 关闭单轮测试
#define CHASSIS_WHEEL_TEST_ENABLE 1  // 开启单轮测试
#define CHASSIS_WHEEL_TEST_MODE CHASSIS_WHEEL_TEST_DISABLE  // 当前单轮测试开关
#define CHASSIS_WHEEL_TEST_LF 0  // 左前轮测试编号
#define CHASSIS_WHEEL_TEST_RF 1  // 右前轮测试编号
#define CHASSIS_WHEEL_TEST_LB 2  // 左后轮测试编号
#define CHASSIS_WHEEL_TEST_RB 3  // 右后轮测试编号
#define CHASSIS_WHEEL_TEST_TARGET CHASSIS_WHEEL_TEST_LF  // 单轮测试目标轮
#define CHASSIS_WHEEL_TEST_SPEED 1500.0f  // 单轮测试速度命令，单位 deg/s

#pragma pack(1)

typedef enum
{
    ROBOT_STOP = 0,  // 机器人急停/失能，命令层会让各应用进入零力或关闭状态
    ROBOT_READY,  // 机器人正常工作，命令层按输入源生成控制量
} Robot_Status_e;

typedef enum
{
    APP_OFFLINE = 0,  // 应用或模块离线
    APP_ONLINE,  // 应用或模块在线
    APP_ERROR,  // 应用或模块在线但状态异常
} App_Status_e;

typedef enum
{
    CHASSIS_ZERO_FORCE = 0,  // 零力/急停模式，底盘电机输出电流为 0
    CHASSIS_ROTATE,  // 小陀螺模式，底盘自旋同时保留平动能力
    CHASSIS_NO_FOLLOW,  // 不跟随云台，保留上层 wz，平动方向按底盘坐标系解释
    CHASSIS_FOLLOW_GIMBAL_YAW,  // 跟随云台 yaw，根据 offset_angle 生成旋转速度
} chassis_mode_e;

typedef enum
{
    GIMBAL_ZERO_FORCE = 0,  // 云台零力/急停
    GIMBAL_FREE_MODE,  // 随动档按电机编码器闭环，机械对齐目标为40280
    GIMBAL_GYRO_MODE,  // 云台按 IMU 姿态闭环，常用于正常射击/导航
} gimbal_mode_e;

typedef enum
{
    SHOOT_OFF = 0,  // 发射机构关闭
    SHOOT_ON,  // 发射机构允许工作
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0,  // 摩擦轮关闭
    FRICTION_ON,  // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0,  // 弹舱盖打开
    LID_CLOSE,  // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 拨弹停止
    LOAD_REVERSE,  // 反转退弹/解堵
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三连发
    LOAD_BURSTFIRE,  // 连发
} loader_mode_e;

typedef struct
{
    float chassis_power_mx;  // 底盘功率上限或功率相关数据，保留给功率管理扩展
} Chassis_Power_Data_s;

typedef struct
{
    float vx;  // 平动 x 方向速度命令；底盘坐标系下 x 正方向为车头向前
    float vy;  // 平动 y 方向速度命令；底盘坐标系下 y 正方向为车体右侧
    float wz;  // 旋转速度命令，单位 deg/s；部分模式会在 chassis.c 中重写
    float offset_angle;  // 云台正方向相对底盘正方向的夹角，单位 deg
    float follow_wz_feedforward;  // 随动模式共同YAW角速度前馈，单位deg/s
    uint8_t gimbal_yaw_follow_ready;  // LK反馈通过上电安全检查后为1，否则底盘随动必须保持0
    chassis_mode_e chassis_mode;  // 底盘控制模式
    int chassis_speed_buff;  // 速度/功率档位预留字段，当前主要由键鼠模式赋值
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float yaw;  // yaw 目标角或增量，具体含义由云台模式决定
    float yaw_speed_cmd;  // LK yaw实时速度输入，直接来自遥控/鼠标原始控制量，云台任务内做死区和限幅
    float pitch;  // pitch 目标角或增量，具体含义由云台模式决定
    float chassis_rotate_wz;  // 底盘旋转角速度前馈/协同控制量，预留给云台使用
    uint8_t chassis_follow_active;  // 为1时FREE模式锁定编码器40280，不启用IMU自稳
    gimbal_mode_e gimbal_mode;  // 云台控制模式
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    shoot_mode_e shoot_mode;  // 发射总开关
    loader_mode_e load_mode;  // 拨弹模式
    lid_mode_e lid_mode;  // 弹舱盖模式
    friction_mode_e friction_mode;  // 摩擦轮模式
    Bullet_Speed_e bullet_speed;  // 目标弹速档位/裁判系统弹速上限
    uint8_t rest_heat;  // 剩余热量，来自裁判系统反馈
    float shoot_rate;  // 期望射频，单位发/s
} Shoot_Ctrl_Cmd_s;

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)
    // attitude_t chassis_imu_data;
#endif
    uint8_t rest_heat;  // 底盘侧转发的剩余热量
    Bullet_Speed_e bullet_speed;  // 底盘侧转发的弹速限制
    Enemy_Color_e enemy_color;  // 敌方颜色，用于视觉识别
} Chassis_Upload_Data_s;

typedef struct
{
    attitude_t gimbal_imu_data;  // 云台 IMU 姿态数据
    float yaw_motor_single_round_angle;  // LK YAW原始单圈机械角度，单位 deg
    float yaw_encoder_relative_angle;  // 当前编码器相对固定40280的最短角差，范围[-180, 180)
    float yaw_imu_control_angle;  // IMU原始YawTotalAngle，不再减去上电软件零位
    int32_t yaw_encoder_error_count;  // 当前编码器值减40280后的16bit环绕计数差
    uint16_t yaw_encoder_ecd;  // LK回复帧DATA[6:7]的原始编码器值
    uint8_t yaw_follow_ready;  // LK反馈稳定且上电回零完成后为1
} Gimbal_Upload_Data_s;

typedef struct
{
    // Reserved for future feedback fields.
} Shoot_Upload_Data_s;

#pragma pack()

#endif // ROBOT_DEF_H

#endif /* NSE_LEGACY_SNAPSHOT_6D6860F_END */

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#pragma once
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

// 板级模式选择：三者只能启用一个。
// ONE_BOARD 表示云台、底盘、发射、命令解析都运行在同一块控制板上。
// 双板模式下，CHASSIS_BOARD 只运行底盘应用，GIMBAL_BOARD 运行命令/云台/发射应用，
// 两块板通过 CANComm 传递 Chassis_Ctrl_Cmd_s 和 Chassis_Upload_Data_s。
/* NSE_LOWER_BOARD是整车职责；旧板型宏仅兼容本板应用编译/消息中心。
 * 下板虽保留ONE_BOARD本地发布订阅，整车已是CAN2双板，绝非切掉CMD/LK的旧CHASSIS_BOARD。 */
#define NSE_LOWER_BOARD 1
#define ONE_BOARD  // 单板控制整车
// #define CHASSIS_BOARD  // 底盘板（双板模式）
// #define GIMBAL_BOARD   // 云台板（双板模式）

// 视觉通信接口选择：VCP 表示 USB 虚拟串口；UART 表示普通硬件串口。
#define VISION_USE_VCP  // 视觉数据通过VCP传输
// #define VISION_USE_UART  // 视觉数据通过普通硬件串口传输

// 导航通信接口选择。
// NAVIGATION_USE_USART6 沿用旧名称作为导航模式开关：USART1连接ROS雷达/导航，USART6连接裁判系统。
// 底盘不会再次注册USART6或启动UI任务；功率上限暂用下面的默认值。
#define NAVIGATION_USE_USART6  // 导航模式：USART1导航，USART6裁判系统
#define NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT 80u  // 无裁判系统功率数据时使用的默认底盘功率上限，单位 W

// LK YAW 固定机械零位和随动上电保护。
// 按厂家示例和V2.36的16 bit反馈处理；固定零位23200来自本车机械标定，
// 不是LK协议规定的通用值。只有反馈连续稳定且从零位附近启动，才允许底盘随动。
#define YAW_CHASSIS_ALIGN_ECD 13100U
#define YAW_ENCODER_COUNTS_PER_REV 65536L
#define YAW_ENCODER_HALF_RANGE 32768L
#define YAW_ENCODER_DEG_PER_COUNT (360.0f / (float)YAW_ENCODER_COUNTS_PER_REV)
#define YAW_ENCODER_MAX_STEP_COUNTS 4096L  // 相邻反馈最大合理跳变，约22.5deg
#define YAW_FOLLOW_FEEDBACK_SETTLE_MS 500.0f  // LK连续在线后等待时间
#define YAW_STARTUP_HOME_ENABLE 1U  // 上电先让YAW回到下面的编码器目标
#define YAW_STARTUP_HOME_TOLERANCE_COUNTS 128L  // 回零完成容差，约0.7deg
#define YAW_STARTUP_HOME_SPEED_RAD_S 2.0f  // 直接采用6e96341已验证的YAW转速，约115deg/s
#define YAW_STARTUP_HOME_TIMEOUT_MS 6000.0f  // 2rad/s走完最远半圈约1.6s，留余量后超时锁止
#define YAW_STARTUP_HOME_MAX_TRAVEL_COUNTS 40000L  // 单次回零最大累计行程，防方向/反馈错误
#define YAW_ENCODER_HOLD_DEADBAND_COUNTS 100L  // 回中机械保持死区：容忍约100个编码器静态误差
#define YAW_ENCODER_HOLD_DEADBAND_DEG ((float)YAW_ENCODER_HOLD_DEADBAND_COUNTS * YAW_ENCODER_DEG_PER_COUNT)
#define YAW_ENCODER_HOLD_MAX_SPEED_RAD_S 1.0f  // 回中纠偏限速；上电回零仍使用上面的2rad/s
#define YAW_FOLLOW_REMOTE_INPUT_MAX 660.0f
#define YAW_FOLLOW_REMOTE_DEADBAND 30.0f
#define YAW_FOLLOW_MAX_SPEED_RAD_S 2.0f  // 参考6e96341，随动时云台/底盘共同目标角速度上限
#define YAW_FOLLOW_MAX_SPEED_DEG_S (YAW_FOLLOW_MAX_SPEED_RAD_S * 57.2957795f)

// 以下参数仅保留给旧DJI云台代码参考。
#define YAW_CHASSIS_ALIGN_ANGLE_DEG 0.0f
#define YAW_ECD_GREATER_THAN_4096 0
#define PITCH_HORIZON_ECD 3412  // pitch 水平时的编码器值
#define PITCH_MAX_ANGLE 0  // pitch 最大角度限制，单位 deg；当前为 0 表示未配置
#define PITCH_MIN_ANGLE 0  // pitch 最小角度限制，单位 deg；当前为 0 表示未配置

// 发射机构参数。
#define ONE_BULLET_DELTA_ANGLE 36  // 拨一发弹丸时拨盘输出轴需要转过的角度，单位 deg
#define REDUCTION_RATIO_LOADER 19.0f  // 拨弹电机减速比，用于电机角度和拨盘角度换算
#define NUM_PER_CIRCLE 10  // 拨盘一圈对应的弹丸数量

// 底盘几何参数，单位 mm。
#define WHEEL_BASE 350  // 前后轮中心距，单位 mm
#define TRACK_WIDTH 300  // 左右轮中心距，单位 mm
#define CENTER_GIMBAL_OFFSET_X 0  // 云台旋转中心相对底盘几何中心的 x 向偏移，单位 mm
#define CENTER_GIMBAL_OFFSET_Y 0  // 云台旋转中心相对底盘几何中心的 y 向偏移，单位 mm
#define RADIUS_WHEEL 75  // 轮半径，若做严格 m/s 到电机角速度换算会用到
#define REDUCTION_RATIO_WHEEL 19.0f  // 底盘 M3508 减速比，常见 C620+M3508 为 19:1
// 轮缘线速度 mm/s -> M3508 电机转子角速度 deg/s
// 180 / pi ≈ 57.2957795
#define CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS  (REDUCTION_RATIO_WHEEL * 57.2957795f / RADIUS_WHEEL)


// IMU 坐标轴到云台坐标轴的方向系数。
// 若某轴反馈方向与控制正方向相反，将对应值改为 -1。
#define GYRO2GIMBAL_DIR_YAW 1  // yaw 轴方向系数，1=同向，-1=反向
#define GYRO2GIMBAL_DIR_PITCH 1  // pitch 轴方向系数，1=同向，-1=反向
#define GYRO2GIMBAL_DIR_ROLL 1  // roll 轴方向系数，1=同向，-1=反向

// 底盘实际 yaw 角速度，单位 deg/s。
// chassis.c 通过 offset_angle 微分估算，供云台 yaw 前馈使用。
extern float chassis_wz_for_gimbal;  // 底盘实际 yaw 角速度，单位 deg/s，由 chassis.c 更新

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

// 底盘电机 CAN ID，对应 C620/M3508 电调拨码。
// LF/RF/LB/RB 分别表示左前、右前、左后、右后。
#define CHASSIS_MOTOR_LF_ID 4  // 左前底盘电机 CAN ID
#define CHASSIS_MOTOR_RF_ID 1  // 右前底盘电机 CAN ID
#define CHASSIS_MOTOR_LB_ID 3  // 左后底盘电机 CAN ID
#define CHASSIS_MOTOR_RB_ID 2  // 右后底盘电机 CAN ID

// 底盘电机输出方向反转标志：0=不反转，1=反转。
// 该标志会在 DJI 电机 PID 输出阶段对参考值取反，用于适配安装方向。
#define CHASSIS_MOTOR_LF_REVERSE 1  // 左前底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_RF_REVERSE 1  // 右前底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_LB_REVERSE 1  // 左后底盘电机是否反转，0=不反转，1=反转
#define CHASSIS_MOTOR_RB_REVERSE 1  // 右后底盘电机是否反转，0=不反转，1=反转

// 底盘运动学类型和命令方向修正。
// 只需修改 CHASSIS_DRIVE_TYPE，即可在 chassis.c 中切换对应的运动学解算：
//   CHASSIS_DRIVE_MECANUM：麦克纳姆轮，使用 MecanumCalculate()
//   CHASSIS_DRIVE_OMNI_X ：X 型四全向轮，使用 OmniCalculate()
#define CHASSIS_DRIVE_MECANUM 0  // 麦克纳姆轮
#define CHASSIS_DRIVE_OMNI_X 1  // X 型四全向轮
#define CHASSIS_DRIVE_TYPE CHASSIS_DRIVE_OMNI_X  // 当前底盘运动学类型

#if (CHASSIS_DRIVE_TYPE != CHASSIS_DRIVE_MECANUM) && \
    (CHASSIS_DRIVE_TYPE != CHASSIS_DRIVE_OMNI_X)
#error Invalid CHASSIS_DRIVE_TYPE! Select CHASSIS_DRIVE_MECANUM or CHASSIS_DRIVE_OMNI_X.
#endif
#define CHASSIS_CMD_DIR_TRIM_DEG 0.0f  // 平动命令方向零偏修正，单位 deg

// 底盘随云台YAW的外环参数。目标offset_angle=0，即LK编码器回到23900。
// 左摇杆目标角速度作前馈，编码器PD只消除剩余相对偏差；3508自身仍使用速度/电流内环。
// 底盘随动死区（带迟滞）：|offset_angle| 小于死区下限时底盘不输出纠偏，让云台电机
// 自己用编码器角度环精对中；底盘只在误差明显时才追一次，避免两套回路围绕机械齿隙
// 反复对顶、导致云台电机来回微振并加速磨损。上限必须大于下限，防止边界附近抖振。
#define CHASSIS_FOLLOW_DEADBAND_DEG 1.0f  // 死区下限：进入该范围立即停止纠偏，约182个16bit计数
#define CHASSIS_FOLLOW_RESUME_ERROR_DEG 1.8f  // 死区上限：超过该范围才恢复纠偏
#define CHASSIS_FOLLOW_KP 1.2f  // 角度误差到旋转速度的比例，单位(deg/s)/deg
#define CHASSIS_FOLLOW_KD 0.10f  // 相对角速度阻尼，单位s
#define CHASSIS_FOLLOW_D_FILTER 0.15f  // 误差微分一阶滤波中新样本权重
#define CHASSIS_FOLLOW_MAX_ERROR_RATE_DEG_S 360.0f  // 微分限幅，隔离单帧噪声
#define CHASSIS_FOLLOW_MAX_WZ_DEG_S 130.0f  // 必须覆盖2rad/s云台命令，单位deg/s
#define CHASSIS_FOLLOW_MAX_ACCEL_DEG_S2 300.0f  // 加速斜坡，单位deg/s^2
#define CHASSIS_FOLLOW_MAX_DECEL_DEG_S2 500.0f  // 减速/反向斜坡，单位deg/s^2
#define CHASSIS_FOLLOW_ABORT_ERROR_DEG 90.0f  // 大角度才判异常，避免2rad/s正常跟随误触发
#define CHASSIS_FOLLOW_FAULT_RECOVER_ERROR_DEG 5.0f  // 云台回中后自动解除随动锁止
#define CHASSIS_FOLLOW_DIRECTION (-1.0f)  // 跟随方向；若误差越转越大，实机确认后改为1.0f
#define CHASSIS_FOLLOW_FEEDFORWARD_DIRECTION 1.0f  // 左摇杆正YAW速度到底盘wz的方向映射

// 小陀螺自旋目标，单位 deg/s。底盘按此转速自旋，云台反向转到锁住世界方向；
// 该值必须小于云台电机的实际最大反旋转速，否则云台跟不上。实机若跟不上就调低。
#define CHASSIS_ROTATE_TARGET_WZ_DEG_S 1000.0f

// 单轮测试模式。
// 启用后 ChassisTask 会忽略正常 vx/vy/wz，仅让 CHASSIS_WHEEL_TEST_TARGET 指定的轮子
// 以 CHASSIS_WHEEL_TEST_SPEED 运行，便于检查电机 ID、方向和安装位置。
#define CHASSIS_WHEEL_TEST_DISABLE 0  // 关闭单轮测试
#define CHASSIS_WHEEL_TEST_ENABLE 1  // 开启单轮测试
#define CHASSIS_WHEEL_TEST_MODE CHASSIS_WHEEL_TEST_DISABLE  // 当前单轮测试开关
#define CHASSIS_WHEEL_TEST_LF 0  // 左前轮测试编号
#define CHASSIS_WHEEL_TEST_RF 1  // 右前轮测试编号
#define CHASSIS_WHEEL_TEST_LB 2  // 左后轮测试编号
#define CHASSIS_WHEEL_TEST_RB 3  // 右后轮测试编号
#define CHASSIS_WHEEL_TEST_TARGET CHASSIS_WHEEL_TEST_LF  // 单轮测试目标轮
#define CHASSIS_WHEEL_TEST_SPEED 1500.0f  // 单轮测试速度命令，单位 deg/s

#pragma pack(1)

typedef enum
{
    ROBOT_STOP = 0,  // 机器人急停/失能，命令层会让各应用进入零力或关闭状态
    ROBOT_READY,  // 机器人正常工作，命令层按输入源生成控制量
} Robot_Status_e;

typedef enum
{
    APP_OFFLINE = 0,  // 应用或模块离线
    APP_ONLINE,  // 应用或模块在线
    APP_ERROR,  // 应用或模块在线但状态异常
} App_Status_e;

typedef enum
{
    CHASSIS_ZERO_FORCE = 0,  // 零力/急停模式，底盘电机输出电流为 0
    CHASSIS_ROTATE,  // 小陀螺模式，底盘自旋同时保留平动能力
    CHASSIS_NO_FOLLOW,  // 不跟随云台，保留上层 wz，平动方向按底盘坐标系解释
    CHASSIS_FOLLOW_GIMBAL_YAW,  // 跟随云台 yaw，根据 offset_angle 生成旋转速度
} chassis_mode_e;

typedef enum
{
    GIMBAL_ZERO_FORCE = 0,  // 云台零力/急停
    GIMBAL_FREE_MODE,  // 随动档按电机编码器闭环，机械对齐目标为YAW_CHASSIS_ALIGN_ECD
    GIMBAL_GYRO_MODE,  // 云台按 IMU 姿态闭环，常用于正常射击/导航
} gimbal_mode_e;

typedef enum
{
    SHOOT_OFF = 0,  // 发射机构关闭
    SHOOT_ON,  // 发射机构允许工作
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0,  // 摩擦轮关闭
    FRICTION_ON,  // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0,  // 弹舱盖打开
    LID_CLOSE,  // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 拨弹停止
    LOAD_REVERSE,  // 反转退弹/解堵
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三连发
    LOAD_BURSTFIRE,  // 连发
} loader_mode_e;

typedef struct
{
    float chassis_power_mx;  // 底盘功率上限或功率相关数据，保留给功率管理扩展
} Chassis_Power_Data_s;

typedef struct
{
    float vx;  // 平动 x 方向速度命令；底盘坐标系下 x 正方向为车头向前
    float vy;  // 平动 y 方向速度命令；底盘坐标系下 y 正方向为车体右侧
    float wz;  // 旋转速度命令，单位 deg/s；部分模式会在 chassis.c 中重写
    float offset_angle;  // 云台正方向相对底盘正方向的夹角，单位 deg
    float follow_wz_feedforward;  // 随动模式共同YAW角速度前馈，单位deg/s
    uint8_t gimbal_yaw_follow_ready;  // LK反馈通过上电安全检查后为1，否则底盘随动必须保持0
    chassis_mode_e chassis_mode;  // 底盘控制模式
    int chassis_speed_buff;  // 速度/功率档位预留字段，当前主要由键鼠模式赋值
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float yaw;  // yaw 目标角或增量，具体含义由云台模式决定
    float yaw_speed_cmd;  // LK yaw实时速度输入，直接来自遥控/鼠标原始控制量，云台任务内做死区和限幅
    float pitch;  // pitch 目标角或增量，具体含义由云台模式决定
    float chassis_rotate_wz;  // 底盘旋转角速度前馈/协同控制量，预留给云台使用
    uint8_t chassis_follow_active;  // 为1时FREE模式锁定编码器YAW_CHASSIS_ALIGN_ECD，不启用IMU自稳
    gimbal_mode_e gimbal_mode;  // 云台控制模式
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    shoot_mode_e shoot_mode;  // 发射总开关
    loader_mode_e load_mode;  // 拨弹模式
    lid_mode_e lid_mode;  // 弹舱盖模式
    friction_mode_e friction_mode;  // 摩擦轮模式
    Bullet_Speed_e bullet_speed;  // 目标弹速档位/裁判系统弹速上限
    uint8_t rest_heat;  // 剩余热量，来自裁判系统反馈
    float shoot_rate;  // 期望射频，单位发/s
} Shoot_Ctrl_Cmd_s;

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)
    // attitude_t chassis_imu_data;
#endif
    uint8_t rest_heat;  // 底盘侧转发的剩余热量
    Bullet_Speed_e bullet_speed;  // 底盘侧转发的弹速限制
    Enemy_Color_e enemy_color;  // 敌方颜色，用于视觉识别
} Chassis_Upload_Data_s;

typedef struct
{
    attitude_t gimbal_imu_data;  // 云台 IMU 姿态数据
    float yaw_motor_single_round_angle;  // LK YAW原始单圈机械角度，单位 deg
    float yaw_encoder_relative_angle;  // 当前编码器相对固定YAW_CHASSIS_ALIGN_ECD的最短角差，范围[-180, 180)
    float yaw_imu_control_angle;  // IMU原始YawTotalAngle，不再减去上电软件零位
    int32_t yaw_encoder_error_count;  // 当前编码器值减YAW_CHASSIS_ALIGN_ECD后的16bit环绕计数差
    uint16_t yaw_encoder_ecd;  // LK回复帧DATA[6:7]的原始编码器值
    uint8_t yaw_follow_ready;  // LK反馈稳定且上电回零完成后为1
} Gimbal_Upload_Data_s;

typedef struct
{
    // Reserved for future feedback fields.
} Shoot_Upload_Data_s;

#pragma pack()

#endif // ROBOT_DEF_H
#endif
