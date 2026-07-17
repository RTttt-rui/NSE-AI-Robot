#include "gimbal.h"
#include "pid.h"
#include "bsp_can.h"
#include "vision.h"
#include "solve_trajectory.h"
#include "mahony.h"
#include <math.h>
#include "bsp_debug.h" 
#include "bsp_uart8.h"

// ==================== 常量与参数配置 ====================
#define RAD_TO_ECD           (8192.0f / 6.2831853f) 
#define YAW_CENTER_ECD       2750.0f                
#define PITCH_CENTER_ECD     1000.0f                
#define BULLET_SPEED         18.0f                  

// --- 滤波系数优化：提升基础响应速度 ---
#define VISION_FILTER_ALPHA  0.70f

// ==================== 全局变量 ====================
Gimbal_State_e gimbal_state = GIMBAL_STATE_INIT;
uint32_t state_timer = 0;

static float filtered_yaw_target = YAW_CENTER_ECD;
static float filtered_pitch_target = PITCH_CENTER_ECD;

float target_yaw_ecd = YAW_CENTER_ECD;
float target_pitch_ecd = PITCH_CENTER_ECD;

int8_t yaw_cruise_dir = 1;
const float YAW_CRUISE_STEP = 0.7f;

int8_t pitch_cruise_dir = 1;
const float PITCH_CRUISE_STEP = 2.5f; 

pid_type_def pid_yaw_angle, pid_yaw_speed;
pid_type_def pid_pitch_angle, pid_pitch_speed;

static uint8_t last_tracking_status = 0;

/**
 * @brief 带死区的 PID 角度计算
 */
float PID_Calc_Angle_With_Deadband(pid_type_def *pid, float get, float set, float deadband) {
    float err = set - get;
    if (err > 4096.0f) err -= 8192.0f;
    else if (err < -4096.0f) err += 8192.0f;
    
    if (fabsf(err) < deadband) return 0.0f;
    return PID_Calc(pid, get, set); 
}

/**
 * @brief 云台初始化
 */
void Gimbal_Init(void) {
    PID_Init(&pid_yaw_angle, 300, 0, 0.08f, 0.0002, 0); 
    PID_Init(&pid_yaw_speed, 30000, 5000, 150.0f, 0.0f,0); 

    PID_Init(&pid_pitch_angle, 300, 0, 0.25f, 0, 0);
    PID_Init(&pid_pitch_speed, 30000, 3000, 130.0f, 0.0f, 1); 
    
    gimbal_state = GIMBAL_STATE_INIT;
}

/**
 * @brief 云台控制主任务
 */
void Gimbal_Task(void) {
    static float smooth_target_yaw = YAW_CENTER_ECD;
    static float smooth_target_pitch = PITCH_CENTER_ECD;
    
    static float debug_raw_vision_yaw_ecd = YAW_CENTER_ECD;
    static float debug_raw_vision_pitch_ecd = PITCH_CENTER_ECD;

    if (check_in_flag == 1) {
        gimbal_state = GIMBAL_STATE_CHECK_IN; 
    } else if (gimbal_state == GIMBAL_STATE_CHECK_IN) {
        gimbal_state = GIMBAL_STATE_NORMAL; 
    }
		
    switch (gimbal_state) {
        case GIMBAL_STATE_INIT:
            target_yaw_ecd = YAW_CENTER_ECD;
            target_pitch_ecd = PITCH_CENTER_ECD;
            filtered_yaw_target = YAW_CENTER_ECD;
            filtered_pitch_target = PITCH_CENTER_ECD;
            smooth_target_yaw = YAW_CENTER_ECD;
            smooth_target_pitch = PITCH_CENTER_ECD;
            
            if (++state_timer > 1500) gimbal_state = GIMBAL_STATE_NORMAL;
            break;
				
        case GIMBAL_STATE_CHECK_IN:
        {   
            float raw_target_yaw = YAW_CENTER_ECD;
            float raw_target_pitch = PITCH_CENTER_ECD;

            filtered_yaw_target = filtered_yaw_target * (1.0f - VISION_FILTER_ALPHA) + raw_target_yaw * VISION_FILTER_ALPHA;
            filtered_pitch_target = filtered_pitch_target * (1.0f - VISION_FILTER_ALPHA) + raw_target_pitch * VISION_FILTER_ALPHA;

            target_yaw_ecd = filtered_yaw_target;
            target_pitch_ecd = filtered_pitch_target;

            smooth_target_yaw = target_yaw_ecd;
            smooth_target_pitch = target_pitch_ecd;
            break;
        }
				
        case GIMBAL_STATE_NORMAL:
        { 
            static uint16_t lock_settle_timer = 0;

            if (vision_recv_data.tracking != last_tracking_status) {
                target_yaw_ecd = motor_yaw.ecd;
                target_pitch_ecd = motor_pitch.ecd;
                filtered_yaw_target = motor_yaw.ecd;
                filtered_pitch_target = motor_pitch.ecd;
                smooth_target_yaw = motor_yaw.ecd;
                smooth_target_pitch = motor_pitch.ecd;
                
                if (vision_recv_data.tracking == 1) {
                    lock_settle_timer = 300; 
                }
            }
            last_tracking_status = vision_recv_data.tracking;

            if (vision_recv_data.tracking == 0) {
                /* ================= 巡航模式 ================= */
                pid_yaw_angle.Kp = 0.08f;
                pid_pitch_angle.Kp = 0.25f;
                
target_yaw_ecd += yaw_cruise_dir * YAW_CRUISE_STEP;

// 累加目标角度
target_yaw_ecd += yaw_cruise_dir * YAW_CRUISE_STEP;


// 【修改这里】限制范围在 0度 (+0) 到 -40度 (-910) 之间
if (target_yaw_ecd <= (YAW_CENTER_ECD - 910.0f)) { 
    target_yaw_ecd = YAW_CENTER_ECD - 910.0f; // 碰到 -40度边界，准备向正方向（往回）转
    yaw_cruise_dir = 1; 
}
else if (target_yaw_ecd >= (YAW_CENTER_ECD + 455.0f)) { 
    target_yaw_ecd = YAW_CENTER_ECD + 455.0f;  // 碰到 0度边界，准备向负方向转
    yaw_cruise_dir = -1; 
}
                target_pitch_ecd += pitch_cruise_dir * PITCH_CRUISE_STEP;
                if (target_pitch_ecd >= 1200.0f) { target_pitch_ecd = 1000.0f; pitch_cruise_dir = -1; }
                else if (target_pitch_ecd <= 600.0f) { target_pitch_ecd = 600.0f; pitch_cruise_dir = 1; }
                
                smooth_target_yaw = smooth_target_yaw * 0.90f + target_yaw_ecd * 0.10f;
                smooth_target_pitch = smooth_target_pitch * 0.90f + target_pitch_ecd * 0.10f;
                
                debug_raw_vision_yaw_ecd = target_yaw_ecd;
                debug_raw_vision_pitch_ecd = target_pitch_ecd;
            } 
else {
                /* ================= 自瞄模式 ================= */
                pid_yaw_angle.Kp = 0.8f;   
                pid_pitch_angle.Kp = 0.5f; 
                pid_yaw_speed.Kp = 150.0f;
                
                // 1. 公用计算：目标水平距离
                float dist_h = sqrtf(vision_recv_data.x * vision_recv_data.x + vision_recv_data.y * vision_recv_data.y);

                // ================= 【完美的 Yaw 轴逻辑】 =================
                // 获取目标在世界坐标系下的绝对目标角度 (单位：弧度)
                float target_yaw_rad = atan2f(vision_recv_data.y, vision_recv_data.x);
                // 计算【目标绝对角度】与【当前云台绝对角度(IMU)】的差值
                float yaw_err_rad = target_yaw_rad - imu_yaw;

                // 限制 Yaw 轴误差在 [-PI, PI] 之间，防止云台绕远路或越界
                while (yaw_err_rad > 3.14159f)  yaw_err_rad -= 6.28318f;
                while (yaw_err_rad < -3.14159f) yaw_err_rad += 6.28318f;

                // 将弧度误差转换为编码器(ECD)误差，并叠加到【当前电机位置】上
                float raw_target_yaw = motor_yaw.ecd + (yaw_err_rad * RAD_TO_ECD);

                // ================= 【完美的 Pitch 轴逻辑】 =================
                // 直接解算带弹道下坠补偿的绝对仰角 p_rad
                float p_rad = Solve_Pitch_Control(dist_h, vision_recv_data.z, BULLET_SPEED);
                
                // 恢复为原版基于机械中点计算的绝对位置
                float raw_target_pitch = PITCH_CENTER_ECD - (p_rad * RAD_TO_ECD);

                // ================= 【限位与滤波处理】 =================
                // 机械限位保护
                if (raw_target_pitch > 2000.0f) raw_target_pitch = 2000.0f;
                if (raw_target_pitch < 500.0f) raw_target_pitch = 500.0f;

                // 截取未滤波数值供调试
                debug_raw_vision_yaw_ecd = raw_target_yaw;
                debug_raw_vision_pitch_ecd = raw_target_pitch;

                // 正常的滤波处理
                filtered_yaw_target = filtered_yaw_target * (1.0f - VISION_FILTER_ALPHA) + raw_target_yaw * VISION_FILTER_ALPHA;
                filtered_pitch_target = filtered_pitch_target * (1.0f - VISION_FILTER_ALPHA) + raw_target_pitch * VISION_FILTER_ALPHA;

                // 缓冲区拦截逻辑
                if (lock_settle_timer > 0) {
                    lock_settle_timer--;
                } else {
                    smooth_target_yaw = filtered_yaw_target;
                    smooth_target_pitch = filtered_pitch_target;
                }
                
                target_yaw_ecd = smooth_target_yaw+200;//5mi +200
                target_pitch_ecd = smooth_target_pitch-700;//5mi -600
            }
        }
        break;

        default: break;
    }

    // --- PID 计算 ---
    float yaw_err = smooth_target_yaw - motor_yaw.ecd;
    if (yaw_err > 4096.0f) yaw_err -= 8192.0f;
    else if (yaw_err < -4096.0f) yaw_err += 8192.0f;
 //++++++/   
//    if (fabsf(yaw_err) < 8.0f) yaw_err = 0;
//    float y_s = yaw_err * pid_yaw_angle.Kp;
//    float y_c = PID_Calc(&pid_yaw_speed, motor_yaw.speed_rpm, y_s);
//+++++++++++
// 1. 基础位置环：根据角度误差计算出的“纠偏速度”
    float y_s = yaw_err * pid_yaw_angle.Kp; 

    // 2. 计算速度前馈量
    // 假设上位机发来的 v_yaw 单位是 rad/s。我们需要把它转换成电机的转速单位 RPM。
    // 换算公式: 1 rad/s ≈ 9.55 RPM
    // Kf_Yaw 是前馈增益系数（调参用，理论值为 1.0，实际因摩擦力等可能在 0.8~1.5 之间）
    float Kf_Yaw = 1.0f; 
    float feedforward_rpm = vision_recv_data.v_yaw * 9.55f * Kf_Yaw;

    // 3. 最终目标速度 = 纠偏速度 + 目标本身的移动速度
    float final_yaw_target_speed = y_s + feedforward_rpm;

    // 4. 送入速度环进行闭环计算
    float y_c = PID_Calc(&pid_yaw_speed, motor_yaw.speed_rpm, final_yaw_target_speed);    
    float pitch_err = smooth_target_pitch - motor_pitch.ecd;
//    if (fabsf(pitch_err) < 5.0f) pitch_err = 0;
    float p_s = pitch_err * pid_pitch_angle.Kp;
    float p_c = PID_Calc(&pid_pitch_speed, motor_pitch.speed_rpm, p_s);
    // ================= 【新增：重力前馈补偿】 =================
    // 这里的 800.0f 是预估的前馈系数（你需要实测），代表水平时需要多少电流才能托住枪管
    // 如果 imu_pitch=0 是水平状态，用 cosf；如果抬头是负角，cosf(-x) 也是正的，逻辑通用。
    float gravity_comp = 1200.0f * cosf(imu_pitch); 
    
    // 补偿方向确认：
    // 如果你的云台是低头数值变小，抬头数值变大，给正电流是抬头，那就用 + 
    // 如果给正电流是低头，那就用 - 
    p_c += gravity_comp;
    CAN_Cmd_Gimbal((int16_t)y_c, (int16_t)p_c);

    // --- 串口发送波形数据 ---
    static uint8_t debug_cnt = 0;
// 临时替换你的 Debug_Send_Waveform 参数，专门看视觉原始数据
    if (++debug_cnt >= 2) 
			{
        
        // 1. 计算 Yaw 轴的真实角度误差 (使用已经处理过 8192 环形溢出的 yaw_err)
        // 8192 对应 360度，所以乘以 (360.0f / 8192.0f)
        float yaw_err_degree = yaw_err * (360.0f / 8192.0f);

        // 如果你在调 Pitch 轴，就用这行：
        // float pitch_err_degree = pitch_err * (360.0f / 8192.0f);

        // 2. 发送到 VOFA+
if (++debug_cnt >= 2) 
	    {
   Debug_Send_Waveform(
            smooth_target_yaw,      // 通道 0: 角度环目标 (ECD)
            motor_yaw.ecd,          // 通道 1: 角度环反馈 (ECD)
            y_s,                    // 通道 2: 速度环目标 (RPM)
            motor_yaw.speed_rpm,    // 通道 3: 速度环反馈 (RPM)
            yaw_err_degree,         // 通道 4: 【新增】角度误差 (度 °)
            0                       // 通道 5: 留空
        );
        debug_cnt = 0;
      }
  }
}