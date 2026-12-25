#ifndef CHASSIS_KINEMATICS_H
#define CHASSIS_KINEMATICS_H

#include <stdint.h>

typedef struct
{
    float vx_mm_s, vy_mm_s, wz_deg_s;
} ChassisBodyVelocity_s;

/* 顺序LF/RF/LB/RB；轮速为运动学方向的轮缘mm/s，安装反向由调用者还原。
 * 保留7938118实车投影符号。输出是底盘应用命令坐标，不是ROS坐标。 */
uint8_t ChassisOmniInverse(const ChassisBodyVelocity_s *body, float lever_mm, float wheel_mm_s[4]);
uint8_t ChassisOmniForward(const float wheel_mm_s[4], float lever_mm, ChassisBodyVelocity_s *body);
/* 保留7938118导航符号：应用vx=-ROS vx、应用vy=-ROS vy；m/s仅换算为mm/s。 */
uint8_t ChassisNavigationToBody(float vx_mps, float vy_mps, ChassisBodyVelocity_s *body);

#endif
