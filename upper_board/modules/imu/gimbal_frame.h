#ifndef GIMBAL_FRAME_H
#define GIMBAL_FRAME_H

#include <math.h>

/**
 * @brief 本车固定安装转换，输出 q(wxyz)、ZYX 欧拉角(yaw,pitch,roll)
 *        和 yaw/pitch 欧拉角速度；角度为 rad，速度为 rad/s。
 *
 * 实测 IMU X 后/Y 右/Z 上，云台要求 X 前/Y 左/Z 上。
 * C=Rz(pi)=diag(-1,-1,1) 是云台体->IMU体的安装旋转；同时将原
 * INS 世界系的水平轴旋转 pi，保留原来左正右负的 yaw 零位。
 * R_out=C*R_INS*C，q_out=C_q*q_INS*C_q^-1=(w,-x,-y,z)。
 * 这是完整的固定坐标变换，不修改 EKF，也不经过欧拉角反解四元数。
 * gyro 是原 IMU 体系角速度；不得传编码器 deg/s 或 packed float 地址。
 * 输出必须使用自然对齐的 float 数组；无效 q 返回 0，输出安全零姿态。
 */
static inline int GimbalFrameFromIMU(const float imu_q[4], const float gyro[3],
                                     float q[4], float angles[3], float rates[2])
{
    q[0] = 1.0f;
    q[1] = q[2] = q[3] = 0.0f;
    angles[0] = angles[1] = angles[2] = 0.0f;
    rates[0] = rates[1] = 0.0f;
    if (imu_q == 0)
        return 0;

    float norm2 = 0.0f;
    for (unsigned int i = 0; i < 4; ++i)
    {
        if (!isfinite(imu_q[i]) || fabsf(imu_q[i]) > 2.0f)
            return 0;
        norm2 += imu_q[i] * imu_q[i];
    }
    if (!(norm2 > 0.5f && norm2 < 1.5f))
        return 0;

    float inv_norm = 1.0f / sqrtf(norm2);
    float w = imu_q[0] * inv_norm;
    float x = -imu_q[1] * inv_norm;
    float y = -imu_q[2] * inv_norm;
    float z = imu_q[3] * inv_norm;
    q[0] = w;
    q[1] = x;
    q[2] = y;
    q[3] = z;

    /* 同一份 q 提取角度，避免角度字段与 q 跨采样或符号相反。
     * 此处是标准 ZYX 名称，不沿用 INS 交换过的 Roll/Pitch 字段名。 */
    float sin_pitch = 2.0f * (w * y - x * z);
    if (sin_pitch > 1.0f) sin_pitch = 1.0f;
    if (sin_pitch < -1.0f) sin_pitch = -1.0f;
    angles[0] = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
    angles[1] = asinf(sin_pitch); // 枪口向上为负，与视觉 pitch 约定一致。
    angles[2] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));

    if (gyro != 0 && isfinite(gyro[0]) && isfinite(gyro[1]) && isfinite(gyro[2]))
    {
        /* 云台体系角速度 = C*gyro = (-gx,-gy,gz)。
         * 有侧倾/俯仰时，机体系角速度不等于欧拉角速度，需要 ZYX 投影。 */
        float sin_roll = sinf(angles[2]);
        float cos_roll = cosf(angles[2]);
        float cos_pitch = cosf(angles[1]);
        rates[1] = -cos_roll * gyro[1] - sin_roll * gyro[2];
        if (fabsf(cos_pitch) > 0.001f)
            rates[0] = (-sin_roll * gyro[1] + cos_roll * gyro[2]) / cos_pitch;
        // 接近垂直时 yaw 欧拉角速度奇异，保持 0，q 本身仍然有效。
    }
    return 1;
}

#endif
