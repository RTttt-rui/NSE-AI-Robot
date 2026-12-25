"""编译实际Yaw前馈提交函数：实际边界抑制、模式和诊断，不连接硬件。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "application/gimbal/gimbal.c").read_text(encoding="utf-8")
header = (ROOT / "application/robot_def.h").read_text(encoding="utf-8").split("/* 稳定性改造前完整实现")[0]
function = re.search(r"^static void GimbalSetYawRelativeRef\([^\n]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)
names = ("GIMBAL_YAW_ABS_MIN_ANGLE", "GIMBAL_YAW_ABS_MAX_ANGLE", "VISION_YAW_SPEED_FF_CODE_PER_RAD_S",
         "VISION_YAW_ACC_FF_CODE_PER_RAD_S2", "VISION_YAW_FRICTION_POS_CODE", "VISION_YAW_FRICTION_NEG_CODE",
         "VISION_YAW_FRICTION_TRANSITION_RAD_S", "GIMBAL_YAW_CENTER_ECD", "GIMBAL_YAW_ENCODER_TO_IMU_DIR")
constants = "\n".join(re.search(r"^#define " + name + r"\s+.*$", header, re.M).group(0) for name in names)
stubs = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
static int critical_depth;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() (--critical_depth)
enum { YAW_HOME_SEEK, YAW_HOME_READY };
enum { GIMBAL_GYRO_MODE, GIMBAL_VISION_MODE };
static struct { float YawTotalAngle; } imu, *gimba_IMU_data=&imu;
static struct { int state; float imu_zero_deg; } yaw_home;
static struct { int gimbal_mode,vision_control_valid; float yaw_speed_feedforward,yaw_target_acceleration;
                uint32_t vision_rx_tick_ms; } gimbal_cmd_recv;
typedef struct { float angle_zero_deg,target_acceleration; uint32_t vision_rx_tick_ms; uint8_t vision_valid; } DJIMotorTraceContext;
static struct { DJIMotorTraceContext trace_context; float reference; uint32_t feed_cnt; struct { uint16_t ecd; } measure; } motor,*yaw_motor=&motor;
typedef struct { uint16_t center_ecd; float encoder_to_imu_dir; } TestGimbalYawHomeConfig;
static const TestGimbalYawHomeConfig yaw_home_config = { GIMBAL_YAW_CENTER_ECD, GIMBAL_YAW_ENCODER_TO_IMU_DIR };
static int32_t GimbalYawEncoderDelta(uint16_t ecd, uint16_t center) {
    int32_t delta = (int32_t)ecd - (int32_t)center;
    if (delta > 4096) delta -= 8192;
    if (delta < -4096) delta += 8192;
    return delta;
}
static float gimbal_yaw_voltage_ff_k=.5f, gimbal_yaw_acc_ff_k=1.1333333f, gimbal_yaw_friction_ff_k=1;
static float yaw_speed_feedforward,yaw_velocity_voltage_feedforward,yaw_acceleration_feedforward;
static float yaw_friction_feedforward,yaw_model_feedforward;
static void DJIMotorSetRef(void *target,float reference) {
    assert(target==yaw_motor); assert(critical_depth==1); yaw_motor->reference=reference;
}
static void near(float actual,float expected) { assert(fabsf(actual-expected)<.02f); }
'''
cases = r'''
static void sample(float actual_relative, float speed, float acceleration) {
    // 使用非零多圈零位，避免错误地拿绝对IMU角和相对±60°比较也通过测试。
    yaw_home.imu_zero_deg=725;
    imu.YawTotalAngle=yaw_home.imu_zero_deg+actual_relative;
    gimbal_cmd_recv.yaw_speed_feedforward=speed;
    gimbal_cmd_recv.yaw_target_acceleration=acceleration;
    gimbal_cmd_recv.vision_rx_tick_ms=123;
    GimbalSetYawRelativeRef(25);
    assert(critical_depth==0);
    near(yaw_motor->reference,750); // 保护不修改原目标或钳实际反馈。
    assert(yaw_motor->trace_context.vision_rx_tick_ms==123);
    near(yaw_motor->trace_context.angle_zero_deg,725);
    assert(isnan(actual_relative) ? isnan(imu.YawTotalAngle) : imu.YawTotalAngle==725+actual_relative);
}
int main(void) {
    const float hi=GIMBAL_YAW_ABS_MAX_ANGLE,lo=GIMBAL_YAW_ABS_MIN_ANGLE;
    yaw_home.state=YAW_HOME_READY;gimbal_cmd_recv.gimbal_mode=GIMBAL_VISION_MODE;
    gimbal_cmd_recv.vision_control_valid=1;
    sample(hi,3,50);
    near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    near(yaw_motor->trace_context.target_acceleration,0);assert(yaw_motor->trace_context.vision_valid);
    sample(hi+12,3,50);near(yaw_model_feedforward,0);
    sample(lo,-3,-50);near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    sample(lo-12,-3,-50);near(yaw_model_feedforward,0);

    // 向内前馈仍可加速返回，摩擦也随保留的目标速度方向重新计算。
    sample(hi+12,-3,-50);
    near(yaw_speed_feedforward,-3);near(yaw_velocity_voltage_feedforward,-2550);
    near(yaw_acceleration_feedforward,-8500);near(yaw_friction_feedforward,-VISION_YAW_FRICTION_NEG_CODE);
    assert(yaw_model_feedforward<0);
    sample(lo-12,3,50);near(yaw_speed_feedforward,3);assert(yaw_model_feedforward>0);
    sample(hi+12,-3,50);near(yaw_speed_feedforward,-3);near(yaw_acceleration_feedforward,0);
    sample(lo-12,3,-50);near(yaw_speed_feedforward,3);near(yaw_acceleration_feedforward,0);
    sample(hi+12,3,-50);near(yaw_speed_feedforward,0);near(yaw_acceleration_feedforward,-8500);

    // 边界内不加独立速度上限，也不因绝对IMU为多圈大角度而错误抑制。
    sample(0,20,100);near(yaw_speed_feedforward,20);near(yaw_velocity_voltage_feedforward,17000);
    near(yaw_acceleration_feedforward,17000);near(yaw_friction_feedforward,VISION_YAW_FRICTION_POS_CODE);
    sample(hi-1,3,50);near(yaw_speed_feedforward,3);assert(yaw_model_feedforward>0);
    sample(NAN,3,50);near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    sample(INFINITY,3,50);near(yaw_speed_feedforward,0);near(yaw_model_feedforward,0);
    sample(0,NAN,50);near(yaw_speed_feedforward,0);near(yaw_acceleration_feedforward,8500);
    sample(0,3,NAN);near(yaw_speed_feedforward,3);near(yaw_acceleration_feedforward,0);

    // 不动原模式/归中门控；无效视觉前馈仍全部为零，诊断上下文仍按旧口径标记。
    gimbal_cmd_recv.gimbal_mode=GIMBAL_GYRO_MODE;
    sample(0,3,50);near(yaw_model_feedforward,0);assert(!yaw_motor->trace_context.vision_valid);
    gimbal_cmd_recv.gimbal_mode=GIMBAL_VISION_MODE;yaw_home.state=YAW_HOME_SEEK;
    sample(0,3,50);near(yaw_model_feedforward,0);assert(!yaw_motor->trace_context.vision_valid);
    yaw_home.state=YAW_HOME_READY;gimbal_cmd_recv.vision_control_valid=0;
    sample(0,3,50);near(yaw_model_feedforward,0);assert(!yaw_motor->trace_context.vision_valid);

    // 编码器边界分支：大Yaw旋转+180°但小Yaw机械居中时不得误切正向视觉前馈。
    gimbal_cmd_recv.vision_control_valid=1;
    yaw_motor->feed_cnt=1;
    yaw_motor->measure.ecd=GIMBAL_YAW_CENTER_ECD;
    sample(180,3,50);
    near(yaw_speed_feedforward,3);near(yaw_acceleration_feedforward,8500);
    assert(yaw_model_feedforward>0);
    // 小Yaw编码器到达右边界：抑制向外正前馈，保留向内负前馈。
    yaw_motor->measure.ecd=(uint16_t)(GIMBAL_YAW_CENTER_ECD+1479); // 约+65deg
    sample(180,3,50);
    near(yaw_speed_feedforward,0);near(yaw_acceleration_feedforward,0);near(yaw_model_feedforward,0);
    sample(180,-3,-50);
    near(yaw_speed_feedforward,-3);near(yaw_acceleration_feedforward,-8500);
    assert(yaw_model_feedforward<0);
    // 左边界：抑制向外负前馈，保留向内正前馈。
    yaw_motor->measure.ecd=(uint16_t)(GIMBAL_YAW_CENTER_ECD-1479); // 约-65deg
    sample(180,-3,-50);
    near(yaw_speed_feedforward,0);near(yaw_acceleration_feedforward,0);near(yaw_model_feedforward,0);
    sample(180,3,50);
    near(yaw_speed_feedforward,3);near(yaw_acceleration_feedforward,8500);
    assert(yaw_model_feedforward>0);
    puts("PASS: production Yaw FF uses actual relative limits, preserves inward/unlimited interior motion, rejects nonfinite feedback and retains mode/context gates");
}
'''
with tempfile.TemporaryDirectory(prefix="nse_yaw_boundary_ff_") as directory:
    temp = Path(directory)
    cfile, exe = temp/"test.c",temp/"test.exe"
    cfile.write_text(constants+"\n"+stubs+"\n"+function+"\n"+cases,encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",str(cfile),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=20)
