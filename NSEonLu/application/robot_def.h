/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
//#define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
/* NSE_UPPER_BOARD是整车职责；旧板型宏仅兼容本板应用编译/消息中心。
 * 下板虽保留ONE_BOARD本地发布订阅，整车已是CAN2双板，绝非切掉CMD/LK的旧CHASSIS_BOARD。 */
#define NSE_UPPER_BOARD 1
#define GIMBAL_BOARD  //云台板

// #define VISION_USE_UART // 使用原有 USART + DMA 发送视觉数据
#define VISION_USE_VCP  // 使用 USB CDC 作为视觉通信链路

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
/* 来源d97d093旧值：#define GIMBAL_YAW_CENTER_ECD 2600u
 * 用户更新小Yaw机械中点为2700；上电、上档及人工保持共用当前配置。 */
#define GIMBAL_YAW_CENTER_ECD 2700u // yaw 上电归中编码器值，此位置定义为 yaw=0°
#define YAW_CHASSIS_ALIGN_ECD GIMBAL_YAW_CENTER_ECD // 底盘对齐与云台零位使用同一标定
#define GIMBAL_YAW_ENCODER_TO_IMU_DIR 1.0f // 恢复bb44372的编码器到IMU映射；与YAW最终输出NORMAL配对，撤销导致向外推的反向安装假设
#define GIMBAL_YAW_HOME_TOLERANCE_ECD 23u // 直接判定中心±23格，当前2677~2723；约±1度
#define GIMBAL_YAW_HOME_START_DELAY_MS 500.0f // 有效反馈及使能持续500ms后开始归中
#define GIMBAL_YAW_HOME_SETTLE_MS 100.0f // 编码器在中心容差内持续100ms后放行，无角速度门槛
#define GIMBAL_YAW_MAX_SPEED_REF 100.0f // 调参参考值；当前正常MaxOut直接在gimbal.c配置，归中后恢复实际初始化值
#define GIMBAL_YAW_HOME_MAX_SPEED_REF 100.0f // 仅归中期间的位置环输出上限(rad/s尺度)
#define GIMBAL_CONTROL_DEBUG_LOG 1 // 500ms打印一次归中/模式/使能/目标/驱动命令；确认后可改0
#define YAW_ECD_GREATER_THAN_4096 (GIMBAL_YAW_CENTER_ECD > 4096u)
#if GIMBAL_YAW_CENTER_ECD >= 8192u
#error GIMBAL_YAW_CENTER_ECD_must_be_in_0_to_8191
#endif
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)

/* 云台目标角软件限位，单位deg；遥控/键鼠/视觉指令发布前统一钳位。
 * yaw 使用 INS.YawTotalAngle 减归中时IMU角度的多圈坐标，左正右负；相对配置的归中零位，
 * 不是相对底盘的编码器角。不要将目标wrap回单圈，否则会绕过累计转角限制。
 * 根据实际机械行程留出制动余量；这里只限制目标，不能保证实际角度不超调。 */
#define GIMBAL_YAW_ABS_MIN_ANGLE -60.0f // yaw 软件限位下限(度)，右转边界
#define GIMBAL_YAW_ABS_MAX_ANGLE 60.0f  // yaw 软件限位上限(度)，左转边界
/* 输出端目标轨迹：不改PID单位；新连杆有效行程/前馈表仍需实测。 */
#define GIMBAL_PITCH_TRAJECTORY_SPEED_DEG_S 60.0f
#define GIMBAL_PITCH_TRAJECTORY_ACCEL_DEG_S2 180.0f
#define GIMBAL_PITCH_ABS_MIN_ANGLE -30.0f // pitch 软件限位下限(度)，低头边界
#define GIMBAL_PITCH_ABS_MAX_ANGLE 30.0f  // pitch 软件限位上限(度)，抬头边界

/* 视觉自瞄参数,由 COD 哨兵自瞄移植而来,需按实际机器人标定 */
#define VISION_SCAN_PITCH_MIN GIMBAL_PITCH_ABS_MIN_ANGLE // 哨兵自瞄扫描下限(度)
#define VISION_SCAN_PITCH_MAX GIMBAL_PITCH_ABS_MAX_ANGLE // 哨兵自瞄扫描上限(度)
#define VISION_SCAN_PITCH_STEP 0.0f // 每个控制周期 pitch 扫描增量(度),与 robot_cmd 任务频率相关
#define VISION_SCAN_YAW_RANGE 30.0f // 视觉丢失后 yaw 在进入扫描时的位置左右扫荡范围(度)
#define VISION_SCAN_YAW_STEP 0.2f   // 每个控制周期 yaw 扫描增量(度),RobotCMDTask 约 200Hz 时约 40deg/s
/* 来源d97d093：旧轮扫围绕编码器2600、幅度±60°、周期10秒。
 * 停用原因：用户实测左端3894、右端1520，并要求轮扫加快；当前端点及周期见下方。
 * #define GIMBAL_YAW_SCAN_RANGE_DEG 60.0f // 相对机械中心的正弦幅度，deg
 * #define GIMBAL_YAW_SCAN_PERIOD_MS 10000u // 一个完整正弦周期，HAL毫秒时基
 */
/* 中档无视觉轮扫：以机械中点2700为过零点，两侧幅度分别由实测端点确定。 */
#define GIMBAL_YAW_SCAN_LEFT_ECD 3894u
#define GIMBAL_YAW_SCAN_RIGHT_ECD 1520u
/* 来源63ec93d旧值：#define GIMBAL_YAW_SCAN_PERIOD_MS 5000u
 * 用户要求在5秒基础上再次提高轮扫频率至两倍，当前周期2.5秒。 */
#define GIMBAL_YAW_SCAN_PERIOD_MS 2500u
/* 双Yaw协同扫描配置：大Yaw以1圈/2s旋转时，小Yaw扫幅收敛至±20°（离1520/3894机械端点留>31°余量，
 * 且位于±25°大Yaw跟随死区内），叠加下板base_wz前馈抵消底座牵连角速度。 */
#define GIMBAL_YAW_SCAN_CO_RANGE_DEG 20.0f
#define GIMBAL_YAW_SCAN_RETURN_RATE_DEG_S 60.0f // 越过±20°进入扫描时向端点平滑收回的角速度，deg/s
#define GIMBAL_YAW_SCAN_MAX_SPEED_REF 3.5f      // 无目标扫描位置环速度参考上限(rad/s)，避免阶跃打满5000
#define GIMBAL_BASE_WZ_FF_ENABLE 1U
#define GIMBAL_BASE_WZ_FF_K 1.0f
#define GIMBAL_BASE_WZ_FF_DIR (1.0f)
#define GIMBAL_BASE_WZ_FF_MAX_RAD_S 6.0f
#define GIMBAL_PITCH_SCAN_MIN_DEG -30.0f // 无视觉扫描：低头30°，沿用Roll抬枪为正
#define GIMBAL_PITCH_SCAN_MAX_DEG 10.0f  // 无视觉扫描：抬头10°
#define GIMBAL_PITCH_SCAN_PERIOD_MS 4000u

/* 视觉跟踪参数:SP 世界系绝对角到云台机械角的方向映射。 */
/* 仅切换视觉拨盘策略；遥控发射、热预算和启停保护保持原实现。
 * MODE12_BURST：mode=1或2持续连发。
 * MODE2_THREE_SHOT：保持4da5a4e行为，进入mode=2申请三发；
 * mode=1不申请新动作，但允许已接收的三发完成。 */
#define VISION_SHOOT_MODE12_BURST 1
#define VISION_SHOOT_MODE2_THREE_SHOT 2
#ifndef VISION_SHOOT_POLICY
#define VISION_SHOOT_POLICY VISION_SHOOT_MODE12_BURST
#endif
#if VISION_SHOOT_POLICY != VISION_SHOOT_MODE12_BURST && VISION_SHOOT_POLICY != VISION_SHOOT_MODE2_THREE_SHOT
#error "Invalid VISION_SHOOT_POLICY"
#endif

#define VISION_XY_VECTOR_DIR -1.0f // 旧坐标协议预留；当前 SP 绝对角链路不使用此宏
#define VISION_YAW_DIR 1.0f         // SP 协议世界系左正；与云台逆时针正方向一致
#define VISION_PITCH_DIR -1.0f     // 视觉抬枪负、电控 Roll 抬枪正：绝对目标取反后下发
#define VISION_CONTROL_TIMEOUT_MS 50.0f // 控制帧超时保持/禁火；兼容50/70Hz台架输入
#define VISION_YAW_ERR_MAX 90.0f  // 视觉 yaw 单帧误差限幅(度),防坏帧导致剧烈转动
#define VISION_YAW_DEADBAND 0.05f  // 视觉 yaw 误差死区(度),抑制小幅来回抖动
/* 移植外部NSEonLu提交eabc8764031879fb6e3bc460eff32f0049b78e6b的直接速度前馈。
 * 来源0cd590d旧配置（当时前馈关闭）保留：
 * #define VISION_YAW_FF_DIR VISION_YAW_DIR
 * #define VISION_YAW_FF_K 0.0f
 * #define VISION_YAW_FF_MAX 1000.0f
 */
#define VISION_YAW_FF_DIR VISION_YAW_DIR // 视觉yaw_vel方向与yaw目标映射一致
/* 来源ef61d93原值0.8f；按用户要求完整采用目标速度，位置环只修正误差。 */
#define VISION_YAW_FF_K 1.0f       // 无量纲，0关闭，1注入完整目标速度
/* 来源ef61d93：旧前馈会独立钳在±180deg/s。按用户要求默认取消该钳位，
 * 仍保留可选限速及最终±5000驱动命令限制；速度不能直接与力矩/命令码比较。 */
#ifndef VISION_YAW_FF_LIMIT_ENABLE
#define VISION_YAW_FF_LIMIT_ENABLE 0
#endif
#define VISION_YAW_FF_MAX 180.0f   // 仅限速开关为1时生效，deg/s
/* motor_666的1/2/3/5/8/10Hz联合辨识：Kv=1685.7035、Ka=146.5160。
 * 名义换算系数有单位，倍率无量纲；第一轮结果保留对照，第二轮有效系数见下方倍率。 */
#define VISION_YAW_SPEED_FF_CODE_PER_RAD_S 1700.0f
#define VISION_YAW_ACC_FF_CODE_PER_RAD_S2 150.0f
/* 来源11f349a：旧倍率0.9915903，有效Kv=1685.7；小幅正弦下吸收了摩擦影响。
 * 第二轮真实跟踪数据联合摩擦拟合支持Kv约836~873，当前取850。 */
/* 来源ec85fd7旧值：#define VISION_YAW_VOLTAGE_FF_K 0.5f（Kv=850）。
 * 第二次20/40采样窗口核对Kv=949~953，当前1700×0.5588235≈950。 */
#define VISION_YAW_VOLTAGE_FF_K 0.5588235f
/* 本轮中间初值ACC_FF_K=1（code/(rad/s^2)）停用；当前为150×无量纲倍率，
 * 依据ai_md/云台前馈辨识_motor666_2026-11-14.md确定，不要按旧单位重复乘150。 */
/* 来源11f349a旧倍率0.9767734，有效Ka=146.5；连续20/40样本积分核对约170。 */
/* 来源ec85fd7旧值：#define VISION_YAW_ACC_FF_K 1.1333333f（Ka=170）。
 * 第二次核对Ka约188~189，取185；同轮修复反馈预限幅及越界向外前馈。 */
#define VISION_YAW_ACC_FF_K 1.2333333f
/* 来源ec85fd7：正向330、反向270；本次分方向摩擦与Kv/偏置共线，未获得稳定的新分解，暂保持原值。
 * 均为运动摩擦估计，不是准确静止起动门槛。 */
#define VISION_YAW_FRICTION_POS_CODE 330.0f
#define VISION_YAW_FRICTION_NEG_CODE 270.0f
#define VISION_YAW_FRICTION_TRANSITION_RAD_S 0.02f // tanh平滑过零，不是转速限幅
#define VISION_YAW_FRICTION_FF_K 1.0f
#define VISION_YAW_LEAD_TIME 0.0f // 视觉 yaw 目标前瞻时间(s),补控制/通信滞后导致的峰值跟不上
#define VISION_YAW_LEAD_MAX 20.0f  // 视觉 yaw 前瞻补偿限幅(度),防速度坏帧推远目标

/* pitch 重力补偿前馈物理参数,对应 COD 的 Gimbal_Weight/Moment_Arm/Offset_Angle
 * 标定前置 0 即等效关闭重力补偿,标定后填入实测值 */
#define GIMBAL_WEIGHT 0.0f              // 云台+枪管折算质量 kg
#define GIMBAL_MOMENT_ARM 0.0f          // 重力作用力臂 m
#define GIMBAL_OFFSET_ANGLE 0.0f        // pitch 水平零位偏置角 rad

/* 历史宏名保留。当前GM6020发送0x1FF/0x2FF，按官方手册属于电压控制，
 * speed_PID.MaxOut限制的是CAN驱动命令，不是安培或牛米；正常Yaw限幅按下方配置。 */
#define GIMBAL_PITCH_TORQUE_LIMIT 20000.0f // pitch 内环CAN驱动命令上限
/* 来源11f349a旧值：#define GIMBAL_YAW_TORQUE_LIMIT 5000.0f
 * 用户明确提高正常运行上限；电压码范围不代表实际电流/温升已经验证。 */
#define GIMBAL_YAW_TORQUE_LIMIT 10000.0f
#define GIMBAL_YAW_HOME_DRIVE_LIMIT 5000.0f // 上电归中沿用上一轮保守输出，正常运行允许10000
#define GIMBAL_YAW_POSITION_KP 0.4f
/* 来源ec85fd7旧值：#define GIMBAL_YAW_SPEED_KP 3000.0f。
 * 第二次实际轨迹主运动频带约1~6Hz，提升50%速度阻尼，位置P和Ki不同时放大。 */
/* 来源f48c3da/555实测旧值：#define GIMBAL_YAW_SPEED_KP 4500.0f。
 * 555局部保持RMS约0.040°，快速运动仍有明显速度误差及饱和；本轮仅提高速度P，
 * 增强残差跟随和制动，位置P/速度I/前馈保持。候选模型见ai_md/自瞄555实测调参_2026-11-17.md，
 * 未经新实机验证；机械保持、轮扫、归中仍由独立5/60/5000配置接管。 */
#define GIMBAL_YAW_SPEED_KP 6500.0f
#define GIMBAL_YAW_SPEED_KI 6000.0f
#define GIMBAL_YAW_SPEED_INTEGRAL_LIMIT 1500.0f
// 发射参数
/* 来源acac6b4：原10槽/36度分度停用。用户确认当前拨盘每圈7发，
 * 当前单发角由槽数浮点计算，避免360/7整数截断及两处参数不一致。
 * 旧定义保留对照：
 * #define ONE_BULLET_DELTA_ANGLE 36
 * #define NUM_PER_CIRCLE 10
 */
#define NUM_PER_CIRCLE 7u
#define ONE_BULLET_DELTA_ANGLE (360.0f / NUM_PER_CIRCLE) // 拨盘输出轴单发分度，deg
#define REDUCTION_RATIO_LOADER 36.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
/* 位置环输出为电机轴速度目标(deg/s)。七槽、8发/s的平均速度约14811deg/s；
 * 20000解除原200的低速瓶颈。实际仍有位置环减速/到位时间，不代表实测射频。 */
#define LOADER_POSITION_MAX_SPEED_APS 20000.0f
/* 2026-11-29用户指定：视觉三发及遥控连发均为名义7槽/秒。 */
#define SHOOT_DEFAULT_RATE 7.0f
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

#define GYRO2GIMBAL_DIR_YAW 1   // 当前 yaw PID 直接用 INS YawTotalAngle/Gyro[2]，此宏未接入
#define GYRO2GIMBAL_DIR_PITCH 1 // 实测Roll抬枪正，沿用Gyro[1]符号(动态待核对)；不改变INS/q
#define GYRO2GIMBAL_DIR_ROLL 1  // 当前无横滚电机，此宏预留；INS.Pitch 才是数学横滚角

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台与底盘分离，归中完成后与其他模式共用IMU反馈和机械零位
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
    GIMBAL_VISION_MODE,    // 视觉自瞄模式,使用IMU反馈,yaw/pitch参考值由 robot_cmd 根据视觉数据解算
    GIMBAL_REZERO_MODE = 4, // 仅人工复位事务使用；正常工作授权仍保持关闭
    GIMBAL_MECHANICAL_MODE = 5, // 左下：小Yaw持续闭环保持配置的机械中心，Pitch沿用摇杆
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float yaw_speed_feedforward; // rad/s，叠加到yaw位置环输出后进入速度PID
    float pitch_speed_feedforward; // rad/s，视觉pitch_vel映射后作为速度环参考前馈
    /* 仅本板发布订阅的诊断/前馈数据，不改变29字节视觉线协议或CAN2协议。 */
    float yaw_target_acceleration, pitch_target_acceleration; // rad/s^2，方向已映射
    uint32_t vision_rx_tick_ms;
    uint8_t vision_control_valid;
    float chassis_rotate_wz;
    uint32_t reset_id; // 下板协调的幂等复位事务号
    uint8_t reset_phase; // NSERezeroPhase；本地使用，不在线上传输

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    /* 来源9567be1为拨轮/视觉预转请求；现为独立许可，急停/失联OFF，其他禁火不影响。 */
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
    uint8_t fire_authorized; // CMD统一授权：链路/遥控/裁判/归中/热量检查均通过。
    uint8_t fire_count; // 仅本周期新token有效；没有新token时不得自行增加拨盘目标。
    uint16_t fire_id; // 上板本地动作序号，Shoot按source_boot+fire_id去重。
    uint32_t source_boot; // 下板会话变化后旧动作不能恢复执行。
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle;
    float yaw_vel;   // yaw 电机反馈角速度，单位：度/秒
    float pitch_vel; // pitch 电机反馈角速度，单位：度/秒
    float yaw_imu_zero; // 编码器机械中心对应的原始IMU多圈yaw，供视觉四元数对齐
    uint8_t yaw_homed; // 归中完成且反馈在线时为1，CMD据此放行控制
    uint8_t yaw_home_state; // 0等待，1归中，2完成；已取消超时故障
    uint32_t rezero_home_id; // 仅该复位事务实际回到编码器中心后发布
    uint8_t rezero_fault; // 本次复位异常，CMD取消事务后可重新触发
} Gimbal_Upload_Data_s;

/* 来源8ce5853：旧空结构sizeof为0，ShootInit注册shoot_feed会被消息中心拒绝。
 * 当前1字节占位仅用于板内消息，不进入common/board_link线上协议。 */
typedef struct
{
    uint8_t reserved; /* 静态反馈实例默认0，后续增加真实反馈字段时再替换。 */
} Shoot_Upload_Data_s;

#if 0 /* NSE_EMPTY_SHOOT_FEEDBACK_8CE5853 */
typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;
#endif
#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H

/* 稳定性改造前完整实现，来源e563b96。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
//#define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
/* NSE_UPPER_BOARD是整车职责；旧板型宏仅兼容本板应用编译/消息中心。
 * 下板虽保留ONE_BOARD本地发布订阅，整车已是CAN2双板，绝非切掉CMD/LK的旧CHASSIS_BOARD。 */
#define NSE_UPPER_BOARD 1
#define GIMBAL_BOARD  //云台板

// #define VISION_USE_UART // 使用原有 USART + DMA 发送视觉数据
#define VISION_USE_VCP  // 使用 USB CDC 作为视觉通信链路

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define GIMBAL_YAW_CENTER_ECD 2600u // yaw 上电归中编码器值，此位置定义为 yaw=0°
#define YAW_CHASSIS_ALIGN_ECD GIMBAL_YAW_CENTER_ECD // 底盘对齐与云台零位使用同一标定
#define GIMBAL_YAW_ENCODER_TO_IMU_DIR 1.0f // 恢复bb44372的编码器到IMU映射；与YAW最终输出NORMAL配对，撤销导致向外推的反向安装假设
#define GIMBAL_YAW_HOME_TOLERANCE_ECD 23u // 直接判定2600±23格，即2577~2623；约±1度
#define GIMBAL_YAW_HOME_START_DELAY_MS 500.0f // 有效反馈及使能持续500ms后开始归中
#define GIMBAL_YAW_HOME_SETTLE_MS 100.0f // 编码器在2577~2623内持续100ms后放行，无角速度门槛
#define GIMBAL_YAW_MAX_SPEED_REF 100.0f // 调参参考值；当前正常MaxOut直接在gimbal.c配置，归中后恢复实际初始化值
#define GIMBAL_YAW_HOME_MAX_SPEED_REF 100.0f // 仅归中期间的位置环输出上限(rad/s尺度)
#define GIMBAL_CONTROL_DEBUG_LOG 1 // 500ms打印一次归中/模式/使能/目标/驱动命令；确认后可改0
#define YAW_ECD_GREATER_THAN_4096 (GIMBAL_YAW_CENTER_ECD > 4096u)
#if GIMBAL_YAW_CENTER_ECD >= 8192u
#error GIMBAL_YAW_CENTER_ECD_must_be_in_0_to_8191
#endif
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)

/* 云台目标角软件限位，单位deg；遥控/键鼠/视觉指令发布前统一钳位。
 * yaw 使用 INS.YawTotalAngle 减归中时IMU角度的多圈坐标，左正右负；相对2600归中零位，
 * 不是相对底盘的编码器角。不要将目标wrap回单圈，否则会绕过累计转角限制。
 * 根据实际机械行程留出制动余量；这里只限制目标，不能保证实际角度不超调。 */
#define GIMBAL_YAW_ABS_MIN_ANGLE -60.0f // yaw 软件限位下限(度)，右转边界
#define GIMBAL_YAW_ABS_MAX_ANGLE 60.0f  // yaw 软件限位上限(度)，左转边界
#define GIMBAL_PITCH_ABS_MIN_ANGLE -30.0f // pitch 软件限位下限(度)，低头边界
#define GIMBAL_PITCH_ABS_MAX_ANGLE 30.0f  // pitch 软件限位上限(度)，抬头边界

/* 视觉自瞄参数,由 COD 哨兵自瞄移植而来,需按实际机器人标定 */
#define VISION_SCAN_PITCH_MIN GIMBAL_PITCH_ABS_MIN_ANGLE // 哨兵自瞄扫描下限(度)
#define VISION_SCAN_PITCH_MAX GIMBAL_PITCH_ABS_MAX_ANGLE // 哨兵自瞄扫描上限(度)
#define VISION_SCAN_PITCH_STEP 0.0f // 每个控制周期 pitch 扫描增量(度),与 robot_cmd 任务频率相关
#define VISION_SCAN_YAW_RANGE 30.0f // 视觉丢失后 yaw 在进入扫描时的位置左右扫荡范围(度)
#define VISION_SCAN_YAW_STEP 0.2f   // 每个控制周期 yaw 扫描增量(度),RobotCMDTask 约 200Hz 时约 40deg/s

/* 视觉跟踪参数:SP 世界系绝对角到云台机械角的方向映射。 */
#define VISION_XY_VECTOR_DIR -1.0f // 旧坐标协议预留；当前 SP 绝对角链路不使用此宏
#define VISION_YAW_DIR 1.0f         // SP 协议世界系左正；与云台逆时针正方向一致
#define VISION_PITCH_DIR -1.0f     // 视觉抬枪负、电控 Roll 抬枪正：绝对目标取反后下发
#define VISION_CONTROL_TIMEOUT_MS 50.0f // 控制帧超时保持/禁火；兼容50/70Hz台架输入
#define VISION_YAW_ERR_MAX 90.0f  // 视觉 yaw 单帧误差限幅(度),防坏帧导致剧烈转动
#define VISION_YAW_DEADBAND 0.05f  // 视觉 yaw 误差死区(度),抑制小幅来回抖动
#define VISION_YAW_FF_DIR VISION_YAW_DIR // 视觉 v_yaw 速度前馈方向,一般与 yaw 误差方向一致
#define VISION_YAW_FF_K 0.0f       // 视觉 yaw 速度前馈增益,趋势对但峰值小则加大
#define VISION_YAW_FF_MAX 1000.0f  // 视觉 yaw 速度前馈限幅(deg/s),防坏帧直接打满内环
#define VISION_YAW_LEAD_TIME 0.0f // 视觉 yaw 目标前瞻时间(s),补控制/通信滞后导致的峰值跟不上
#define VISION_YAW_LEAD_MAX 20.0f  // 视觉 yaw 前瞻补偿限幅(度),防速度坏帧推远目标

/* pitch 重力补偿前馈物理参数,对应 COD 的 Gimbal_Weight/Moment_Arm/Offset_Angle
 * 标定前置 0 即等效关闭重力补偿,标定后填入实测值 */
#define GIMBAL_WEIGHT 0.0f              // 云台+枪管折算质量 kg
#define GIMBAL_MOMENT_ARM 0.0f          // 重力作用力臂 m
#define GIMBAL_OFFSET_ANGLE 0.0f        // pitch 水平零位偏置角 rad

/* 历史宏名保留。当前GM6020发送0x1FF/0x2FF，按官方手册属于电压控制，
 * speed_PID.MaxOut限制的是CAN驱动命令，不是安培或牛米；本次不改协议或限幅数值。 */
#define GIMBAL_PITCH_TORQUE_LIMIT 20000.0f // pitch 内环CAN驱动命令上限
#define GIMBAL_YAW_TORQUE_LIMIT 5000.0f   // yaw 内环CAN驱动命令上限
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 36    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 36.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 10            // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

#define GYRO2GIMBAL_DIR_YAW 1   // 当前 yaw PID 直接用 INS YawTotalAngle/Gyro[2]，此宏未接入
#define GYRO2GIMBAL_DIR_PITCH 1 // 实测Roll抬枪正，沿用Gyro[1]符号(动态待核对)；不改变INS/q
#define GYRO2GIMBAL_DIR_ROLL 1  // 当前无横滚电机，此宏预留；INS.Pitch 才是数学横滚角

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台与底盘分离，归中完成后与其他模式共用IMU反馈和2600零位
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
    GIMBAL_VISION_MODE,    // 视觉自瞄模式,使用IMU反馈,yaw/pitch参考值由 robot_cmd 根据视觉数据解算
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float yaw_speed_feedforward;
    float chassis_rotate_wz;

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
    uint8_t fire_authorized; // CMD统一授权：链路/遥控/裁判/归中/热量检查均通过。
    uint8_t fire_count; // 仅本周期新token有效；没有新token时不得自行增加拨盘目标。
    uint16_t fire_id; // 上板本地动作序号，Shoot按source_boot+fire_id去重。
    uint32_t source_boot; // 下板会话变化后旧动作不能恢复执行。
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle;
    float yaw_vel;   // yaw 电机反馈角速度，单位：度/秒
    float pitch_vel; // pitch 电机反馈角速度，单位：度/秒
    float yaw_imu_zero; // 编码器2600归中时的原始IMU多圈yaw，供视觉四元数对齐
    uint8_t yaw_homed; // 归中完成且反馈在线时为1，CMD据此放行控制
    uint8_t yaw_home_state; // 0等待，1归中，2完成；已取消超时故障
} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H
#endif
