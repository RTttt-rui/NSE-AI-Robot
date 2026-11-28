"""编译实际pitch测试/参考提交/采样函数，覆盖宏组合、边界、单位及原路径。"""
from pathlib import Path
import itertools
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
REPO = ROOT.parent
source = (ROOT / "application/gimbal/gimbal.c").read_text(encoding="utf-8")
header = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")


def function(text, name):
    return re.search(r"^(?:static )?(?:void|float) " + name + r"\([^\n]*\)\s*\{.*?^\}",
                     text, re.M | re.S).group(0)


old = subprocess.check_output(["git", "show", "2183549:NSEonLu/application/gimbal/gimbal.c"], cwd=REPO).decode("utf-8")
legacy = function(old, "GimbalSetPitchReference").replace("GimbalSetPitchReference", "LegacyPitchReference", 1)
constants = "\n".join(re.search(r"^#define " + name + r"\s+.*$", header, re.M).group(0) for name in (
    "GIMBAL_PITCH_TRAJECTORY_SPEED_DEG_S", "GIMBAL_PITCH_TRAJECTORY_ACCEL_DEG_S2",
    "GIMBAL_PITCH_ABS_MIN_ANGLE", "GIMBAL_PITCH_ABS_MAX_ANGLE"))
motor_header = (ROOT / "modules/motor/DJImotor/dji_motor.h").read_text(encoding="utf-8")
context = re.search(r"typedef struct\s*\{[^{}]*\}\s*DJIMotorTraceContext;", motor_header).group(0)
stubs = r'''
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "application/gimbal/gimbal.h"
enum { GIMBAL_GYRO_MODE, GIMBAL_FREE_MODE, GIMBAL_MECHANICAL_MODE, GIMBAL_VISION_MODE,
       GIMBAL_REZERO_MODE, FEEDBACK_DIRECTION_REVERSE, MOTOR_STOP, MOTOR_ENABLED };
static uint32_t now;
static uint32_t HAL_GetTick(void) { return now; }
static int depth;
#define taskENTER_CRITICAL() (++depth)
#define taskEXIT_CRITICAL() (--depth)
static NSEPositionTrajectory pitch_trajectory;
static NSEHealthSnapshot nse_health;
static float pitch_angle_feed, pitch_speed_feed, pitch_gravity_comp=123;
volatile float gimbal_pitch_kv_code_per_rad_s=100, gimbal_pitch_ka_code_per_rad_s2=10;
volatile uint8_t gimbal_pitch_test_aborted;
volatile GimbalPitchTestDebug gimbal_pitch_test_debug;
static struct {
    int gimbal_mode, vision_control_valid;
    float pitch_speed_feedforward, pitch_target_acceleration;
    uint32_t vision_rx_tick_ms;
} gimbal_cmd_recv;
static struct {
    DJIMotorTraceContext trace_context;
    struct { int voltage_feedforward_merge, feedback_reverse_flag; } motor_settings;
    struct { uint32_t timestamp_us; float signal[11]; } trace;
    struct { float speed_aps; } measure;
    int stop_flag;
    float reference;
} motor, *pitch_motor=&motor;
static float sent[11];
static unsigned JScopeSendSample(uint32_t stamp,const float *sample) {
    assert(stamp==42);memcpy(sent,sample,sizeof(sent));return 48;
}
static void DJIMotorSetRef(void *m,float ref) { assert(m==pitch_motor && depth==1);motor.reference=ref; }
#if GIMBAL_PITCH_FF_ENABLE
static float pitch_speed_feedforward, pitch_model_feedforward;
#endif
#if GIMBAL_PITCH_PID_TEST_ENABLE
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
static const float pitch_identify_position_center_deg[] = {-20,-15,-10,-5,0,5,10};
static const uint16_t pitch_identify_period_ms[] = {4000u,2000u,1000u,500u};
static const float pitch_identify_amplitude_deg[] = {2,2,1,.5f};
#define PITCH_IDENTIFY_POSITION_COUNT 7u
#else
static const uint16_t pitch_identify_period_ms[] = {4000u,2000u,1000u,500u,250u,167u,125u};
static const float pitch_identify_amplitude_deg[] = {15.0f,15.0f,4.0f,1.0f,.25f,.10f,.05f};
#endif
#define PITCH_IDENTIFY_FREQUENCY_COUNT (sizeof(pitch_identify_period_ms)/sizeof(pitch_identify_period_ms[0]))
#endif
static uint8_t pitch_test_active;
static uint32_t pitch_test_start_ms,pitch_test_last_ms;
static float pitch_test_target_deg;
#endif
static void near(float a,float b) { assert(isfinite(a)&&fabsf(a-b)<.002f); }
'''
cases = r'''
static void prepare(float position,float velocity,uint32_t dt,int mode) {
    pitch_trajectory=(NSEPositionTrajectory){position,velocity,now-dt,1};
    pitch_angle_feed=pitch_speed_feed=0;gimbal_cmd_recv.gimbal_mode=mode;
}
int main(void) {
    near(pitch_gravity_comp,123);
    now=100;prepare(0,30,5,GIMBAL_MECHANICAL_MODE);
    GimbalSetPitchReference(10);
    near(motor.reference,.15225f);assert(depth==0);
#if GIMBAL_PITCH_FF_ENABLE
    float v=30.9f*.01745329252f, a=180*.01745329252f;
    near(pitch_speed_feedforward,GIMBAL_PITCH_SPEED_FF_ENABLE?v:0);
    near(pitch_model_feedforward,123+(GIMBAL_PITCH_VOLTAGE_FF_ENABLE?100*v:0)+
        (GIMBAL_PITCH_ACC_FF_ENABLE?10*a:0));
    near(motor.trace_context.target_acceleration,a);
    assert(motor.trace_context.local_trajectory_valid);
    assert(motor.motor_settings.voltage_feedforward_merge==
        (GIMBAL_PITCH_VOLTAGE_FF_ENABLE||GIMBAL_PITCH_ACC_FF_ENABLE));
    for(unsigned i=0;i<4;i++) {
        prepare(0,30,i==0?0:i==1?51:5,GIMBAL_MECHANICAL_MODE);
        if(i==2) pitch_trajectory.active=0;
        if(i==3) pitch_angle_feed=NAN;
        GimbalSetPitchReference(10);near(pitch_speed_feedforward,0);near(pitch_model_feedforward,123);
    }
    prepare(0,30,5,GIMBAL_REZERO_MODE);GimbalSetPitchReference(10);
    near(pitch_model_feedforward,123);near(pitch_speed_feedforward,0);
    assert(!motor.motor_settings.voltage_feedforward_merge && !motor.trace_context.local_trajectory_valid);
    prepare(0,30,5,GIMBAL_MECHANICAL_MODE);pitch_angle_feed=30;GimbalSetPitchReference(10);
    near(pitch_speed_feedforward,0);near(pitch_model_feedforward,123);
    prepare(0,-30,5,GIMBAL_MECHANICAL_MODE);pitch_angle_feed=-30;GimbalSetPitchReference(-10);
    near(pitch_speed_feedforward,0);near(pitch_model_feedforward,123);
    prepare(0,-30,5,GIMBAL_MECHANICAL_MODE);pitch_angle_feed=30;GimbalSetPitchReference(-10);
    near(pitch_speed_feedforward,GIMBAL_PITCH_SPEED_FF_ENABLE?-v:0);
    prepare(31,0,5,GIMBAL_MECHANICAL_MODE);GimbalSetPitchReference(40);
    near(motor.reference,30);near(pitch_model_feedforward,123);
    prepare(0,30,5,GIMBAL_MECHANICAL_MODE);
    gimbal_pitch_kv_code_per_rad_s=NAN;gimbal_pitch_ka_code_per_rad_s2=INFINITY;
    GimbalSetPitchReference(10);near(pitch_model_feedforward,123);
#endif
#if !GIMBAL_PITCH_FF_ENABLE
    // 与来源版本逐样本对照，包括默认关闭新测试时的位置、轨迹与诊断上下文。
    for(unsigned i=0;i<200;i++) {
        now+=5;prepare(2*sinf(i*.1f),cosf(i*.2f),5,GIMBAL_VISION_MODE);
        gimbal_cmd_recv.vision_control_valid=i%2;gimbal_cmd_recv.pitch_target_acceleration=17;
        NSEPositionTrajectory before=pitch_trajectory;
        GimbalSetPitchReference(3*sinf(i*.03f));
        NSEPositionTrajectory after=pitch_trajectory;
        float ref=motor.reference;DJIMotorTraceContext ctx=motor.trace_context;
        pitch_trajectory=before;LegacyPitchReference(3*sinf(i*.03f));
        assert(memcmp(&after,&pitch_trajectory,sizeof(after))==0);near(ref,motor.reference);
        near(ctx.target_acceleration,motor.trace_context.target_acceleration);
        assert(ctx.vision_valid==motor.trace_context.vision_valid && !ctx.local_trajectory_valid);
    }
#endif
#if GIMBAL_PITCH_PID_TEST_ENABLE
    now=0;GimbalUpdatePitchTest(1);
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    near(pitch_test_target_deg,-20);
#else
    near(pitch_test_target_deg,-5);
#endif
#else
    near(pitch_test_target_deg,0);
#endif
    for(now=5;now<=2500;now+=5) GimbalUpdatePitchTest(1);
#if GIMBAL_PITCH_PID_TEST_WAVE == 1
    near(pitch_test_target_deg,2);
#else
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    near(pitch_test_target_deg,-20+2*sinf(6.28318530718f*500/4000));
#else
    near(pitch_test_target_deg,-5+15*sinf(6.28318530718f*500/4000));
#endif
    near(gimbal_pitch_test_debug.frequency_hz,.25f);
#else
    near(pitch_test_target_deg,2*sinf(6.28318530718f*500/4000));
#endif
#endif
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    now=250500;pitch_test_start_ms=0;pitch_test_last_ms=now;GimbalUpdatePitchTest(1);
    assert(gimbal_pitch_test_debug.position_index==1);
    near(gimbal_pitch_test_debug.position_center_deg,-15);
    now=84000;pitch_test_start_ms=0;pitch_test_last_ms=now;GimbalUpdatePitchTest(1);
    near(gimbal_pitch_test_debug.frequency_hz,.5f);
    assert(gimbal_pitch_test_debug.frequency_index==1);
    now=1065000;pitch_test_start_ms=0;pitch_test_last_ms=now;GimbalUpdatePitchTest(1);
    assert(gimbal_pitch_test_debug.sweep_done);
    assert(gimbal_pitch_test_debug.position_index==6);
    near(gimbal_pitch_test_debug.position_center_deg,10);
    near(gimbal_pitch_test_debug.frequency_hz,0);
    near(pitch_test_target_deg,10);
#else
    for(now=2505;now<3000;now+=5) GimbalUpdatePitchTest(1);
    now=3000;GimbalUpdatePitchTest(1);near(pitch_test_target_deg,10);
    for(now=3005;now<5000;now+=5) GimbalUpdatePitchTest(1);
    now=5000;GimbalUpdatePitchTest(1);near(pitch_test_target_deg,-20);
#endif
#else
    for(now=2505;now<=4500;now+=5) GimbalUpdatePitchTest(1);
#endif
#if !GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    assert(pitch_test_target_deg<0);
#endif
    prepare(0,0,5,GIMBAL_MECHANICAL_MODE);GimbalSetPitchReference(29);
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    assert(motor.reference>0);
#else
    assert(motor.reference<0);
#endif
    prepare(0,0,5,GIMBAL_VISION_MODE);GimbalSetPitchReference(29);assert(motor.reference>0);
    pitch_angle_feed=28;GimbalUpdatePitchTest(1);assert(gimbal_pitch_test_aborted);
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    near(pitch_test_target_deg,10);
#else
    near(pitch_test_target_deg,-5);
#endif
#else
    near(pitch_test_target_deg,0);
#endif
    pitch_angle_feed=0;now+=5;GimbalUpdatePitchTest(1);assert(gimbal_pitch_test_aborted);
    GimbalUpdatePitchTest(0);assert(!pitch_test_active&&!gimbal_pitch_test_aborted);
    now=UINT32_MAX-1000;GimbalUpdatePitchTest(1);
    for(unsigned i=0;i<500;i++){now+=5;GimbalUpdatePitchTest(1);}
#if GIMBAL_PITCH_IDENTIFY_ENABLE && GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
    assert(isfinite(pitch_test_target_deg)); // tick回绕后相位仍可计算
    now+=1600;GimbalUpdatePitchTest(1);assert(isfinite(pitch_test_target_deg));
#else
    assert(pitch_test_target_deg>0); // tick回绕后相位仍正确
    now+=100;GimbalUpdatePitchTest(1);near(pitch_test_target_deg,0);
#endif
#endif
    motor.trace.timestamp_us=42;motor.trace.signal[0]=2;motor.trace.signal[1]=1;
    motor.trace.signal[3]=.3f;motor.trace.signal[9]=-900;
    motor.motor_settings.feedback_reverse_flag=FEEDBACK_DIRECTION_REVERSE;
    motor.measure.speed_aps=180;motor.stop_flag=MOTOR_ENABLED;
#if GIMBAL_PITCH_IDENTIFY_ENABLE
    GimbalUpdatePitchTest(0);now=0;GimbalUpdatePitchTest(1);
    for(now=5;now<=2500;now+=5) GimbalUpdatePitchTest(1);
    GimbalJScopeSendPitch();near(sent[0],900);near(sent[1],3.14159265f);
    near(sent[2],.3f);near(sent[3],.25f);near(sent[4],2);near(sent[5],1);
#if GIMBAL_PITCH_IDENTIFY_SWEEP_ENABLE
    GimbalUpdatePitchTest(0);now=0;GimbalUpdatePitchTest(1);
#if GIMBAL_PITCH_IDENTIFY_POSITION_SWEEP_ENABLE
    for(now=5;now<=84000;now+=5) GimbalUpdatePitchTest(1);
    near(gimbal_pitch_test_debug.frequency_hz,.5f);
    assert(gimbal_pitch_test_debug.frequency_index==1);
    for(;now<=1064000;now+=5) GimbalUpdatePitchTest(1);
    assert(gimbal_pitch_test_debug.sweep_done);
    near(gimbal_pitch_test_debug.frequency_hz,0);near(gimbal_pitch_test_debug.target_deg,10);
#else
    for(now=5;now<=84000;now+=5) GimbalUpdatePitchTest(1);
    near(gimbal_pitch_test_debug.frequency_hz,.5f);
    assert(gimbal_pitch_test_debug.frequency_index==1);
    for(;now<=163000;now+=5) GimbalUpdatePitchTest(1);
    assert(gimbal_pitch_test_debug.sweep_done);
    near(gimbal_pitch_test_debug.frequency_hz,0);near(gimbal_pitch_test_debug.target_deg,-5);
#endif
#endif
    gimbal_pitch_test_aborted=1;GimbalJScopeSendPitch();near(sent[3],0);
    gimbal_pitch_test_aborted=0;motor.stop_flag=MOTOR_STOP;GimbalJScopeSendPitch();near(sent[3],0);
#else
    GimbalJScopeSendPitch();near(sent[0],2);near(sent[9],-900);
#endif
    puts("PASS: pitch production target/FF/telemetry, units, limits, reset and macro gates");
}
'''
with tempfile.TemporaryDirectory(prefix="nse_pitch_test_") as directory:
    tmp = Path(directory)
    bodies = "\n".join((
        "#if GIMBAL_PITCH_PID_TEST_ENABLE\n" + function(source, "GimbalUpdatePitchTest") + "\n#endif",
        function(source, "GimbalSetPitchReference"), function(source, "GimbalJScopeSendPitch"),
        "#if !GIMBAL_PITCH_FF_ENABLE\n" + legacy + "\n#endif"))
    (tmp/"test.c").write_text("#include <stdint.h>\n"+context+stubs+constants+"\n"+bodies+cases, encoding="utf-8")
    variants = [(test, wave, *ff, 0, 0, 0) for test, wave in ((0, 1), (1, 1), (1, 2))
                for ff in itertools.product((0, 1), repeat=3)]
    variants += [(1, 2, 0, 0, 0, 1, 0, 0), (1, 2, 1, 1, 1, 1, 0, 0),
                 (1, 2, 0, 0, 0, 1, 1, 0), (1, 2, 0, 0, 0, 1, 1, 1)]
    keys = ("PID_TEST_ENABLE", "PID_TEST_WAVE", "SPEED_FF_ENABLE", "VOLTAGE_FF_ENABLE", "ACC_FF_ENABLE", "IDENTIFY_ENABLE", "IDENTIFY_SWEEP_ENABLE", "IDENTIFY_POSITION_SWEEP_ENABLE")
    for values in variants:
        print("Checking pitch macros:", values, flush=True)
        flags = ["-DGIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE=0"]
        flags += [f"-DGIMBAL_PITCH_{key}={value}" for key, value in zip(keys, values)]
        subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I"+str(ROOT),
                        *flags, str(tmp/"test.c"), "-lm", "-o", str(tmp/"test.exe")], check=True, timeout=60)
        subprocess.run([str(tmp/"test.exe")], check=True, timeout=20)
print(f"PASS: {len(variants)} pitch macro combinations; production functions exercised without hardware")
