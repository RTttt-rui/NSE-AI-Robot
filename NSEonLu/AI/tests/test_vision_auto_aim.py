"""Compile and exercise the actual VisionAutoAimSet body with host-side I/O stubs.

Run: python AI/tests/test_vision_auto_aim.py
Requires gcc; no board, serial connection, or third-party Python packages.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# eabc876旧单板按RobotCMDInit边界截取；双板同名历史代码保留在后，现按函数体提取。
# start = source.index("static void VisionAutoAimSet()")
# end = source.index("\nvoid RobotCMDInit()", start)
# function = source[start:end]
function = re.search(r"static void VisionAutoAimSet\([^\n]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)
defines = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
names = [
    "GYRO2GIMBAL_DIR_PITCH", "VISION_YAW_DIR", "VISION_PITCH_DIR",
    "VISION_YAW_ERR_MAX", "VISION_CONTROL_TIMEOUT_MS", "VISION_SCAN_PITCH_STEP",
    "VISION_SCAN_PITCH_MIN", "VISION_SCAN_PITCH_MAX",
    "GIMBAL_PITCH_ABS_MIN_ANGLE", "GIMBAL_PITCH_ABS_MAX_ANGLE",
    "VISION_YAW_FF_DIR", "VISION_YAW_FF_K", "VISION_YAW_FF_MAX",
    "VISION_YAW_FF_LIMIT_ENABLE",
]
constants = "\n".join(
    re.search(r"^#define " + name + r"\s+.*$", defines, re.MULTILINE).group(0)
    for name in names
)
# 使用生产策略配置区，包括默认值、外部覆盖及非法值检查。
shoot_policy = defines.split("#define VISION_SHOOT_MODE12_BURST", 1)[1].split("#define VISION_XY_VECTOR_DIR", 1)[0]
shoot_policy = "#define VISION_SHOOT_MODE12_BURST" + shoot_policy
stubs = r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#define GIMBAL_VISION_MODE 3
#define VISION_RX_MODE_CONTROL 1
#define VISION_RX_MODE_CONTROL_AND_FIRE 2
#define SHOOT_ON 1
#define FRICTION_ON 1
#define FRICTION_OFF 0
#define LOAD_BURSTFIRE 1
#define LOAD_3_BULLET 3
#define SHOOT_DEFAULT_RATE 7.0f
#define LOAD_STOP 0
typedef struct { uint8_t mode; float yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc; } Vision_Recv_Data_s;
static struct { struct { float Yaw, YawTotalAngle, Roll; } gimbal_imu_data; } gimbal_fetch_data;
/* 来源ef61d93旧stub只有角度/速度；现携带同帧加速度与接收时间。 */
static struct { int gimbal_mode; float yaw_speed_feedforward, pitch_speed_feedforward, yaw, pitch;
    float yaw_target_acceleration, pitch_target_acceleration;
    uint32_t vision_rx_tick_ms; uint8_t vision_control_valid; } gimbal_cmd_send;
static struct { int shoot_mode, friction_mode, load_mode; float shoot_rate; } shoot_cmd_send;
static Vision_Recv_Data_s input;
static struct { uint32_t sequence, rx_tick_ms; } vision_fire_snapshot;
static uint32_t id;
static uint32_t now;
static uint8_t online=1, copy_ok=1;
static uint32_t HAL_GetTick(void) { return now; }
static uint8_t VisionIsOnline(void) { return online; }
static uint8_t explicit_rx;
static uint32_t rx_tick;
static uint8_t VisionGetFireSnapshot(Vision_Recv_Data_s *p, uint32_t *n, uint32_t *t, void *event) {
    (void)event;
    static uint32_t seen_id, stamp;
    if (id != seen_id) { seen_id=id; stamp=now; }
    *p=input; *n=id; *t=explicit_rx ? rx_tick : stamp; return copy_ok;
}
static void VisionDebugLogInput(const Vision_Recv_Data_s *p, uint8_t ok) { (void)p; (void)ok; }
static void JScopeSend4(float a, float b, float c, float d) { (void)a; (void)b; (void)c; (void)d; }
static float LimitFloat(float x, float lo, float hi) { return x<lo?lo:(x>hi?hi:x); }
static void close_to(float x, float expected) { assert(fabsf(x-expected)<0.001f); }
'''
cases = r'''
int main(void) {
    // Entry without a fresh frame holds the actual elevated gun, not 0 degrees.
    gimbal_fetch_data.gimbal_imu_data.Roll=26;
    gimbal_fetch_data.gimbal_imu_data.Yaw=10;
    gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=370;
    input.mode=1; input.yaw=15; input.pitch=-12;
    VisionAutoAimSet();
    close_to(gimbal_cmd_send.pitch,26); close_to(gimbal_cmd_send.yaw,370);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);

    // Absolute targets: left-positive yaw and gun-up-negative pitch.
    id++; now=5; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw,375); close_to(gimbal_cmd_send.pitch,12);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    /* 来源4da5a4e旧断言：LOAD_3_BULLET && shoot_rate==7，mode=1保留三发。
     * 当前保留原断言，同时覆盖新增的mode=1/2连发策略。 */
#if VISION_SHOOT_POLICY == VISION_SHOOT_MODE12_BURST
    assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE && shoot_cmd_send.shoot_rate==7.0f);
#else
    assert(shoot_cmd_send.load_mode==LOAD_3_BULLET && shoot_cmd_send.shoot_rate==7.0f);
#endif

    // Shortest path across the signed yaw boundary.
    gimbal_fetch_data.gimbal_imu_data.Yaw=179;
    gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=539;
    input.yaw=-179; id++; now=10; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw,541);

    // Pitch mechanical limits; mode 2 maps to the selected feeding policy.
    input.mode=2; input.pitch=-60; id++; now=15; VisionAutoAimSet();
    close_to(gimbal_cmd_send.pitch,GIMBAL_PITCH_ABS_MAX_ANGLE);
    /* 4da5a4e旧断言为LOAD_3_BULLET；现检查策略对应的mode=2映射。 */
    assert(shoot_cmd_send.load_mode==(VISION_SHOOT_POLICY==VISION_SHOOT_MODE12_BURST ? LOAD_BURSTFIRE : LOAD_3_BULLET));

    // 2->1保留当前执行类别：原策略保持三发，新增策略保持连发。
    input.mode=1; id++; now=16; VisionAutoAimSet();
    assert(shoot_cmd_send.load_mode==(VISION_SHOOT_POLICY==VISION_SHOOT_MODE12_BURST ? LOAD_BURSTFIRE : LOAD_3_BULLET));
    close_to(shoot_cmd_send.shoot_rate,7.0f);

    // mode 0 ignores its angle fields, captures actual pose once, stops feeding.
    input.mode=0; input.yaw=0; input.pitch=0;
    gimbal_fetch_data.gimbal_imu_data.Roll=23;
    id++; now=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,23);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    gimbal_fetch_data.gimbal_imu_data.Roll=22;
    gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=538;
    now=25; VisionAutoAimSet();
    close_to(gimbal_cmd_send.pitch,23); close_to(gimbal_cmd_send.yaw,539);

    // Offline protection is independent of the longer daemon online window.
    input.mode=2; input.pitch=-10; id++; now=30; VisionAutoAimSet();
    now=30+VISION_CONTROL_TIMEOUT_MS; VisionAutoAimSet();
    /* 4da5a4e旧断言为LOAD_3_BULLET；超时边界仍受策略约束。 */
    assert(shoot_cmd_send.load_mode==(VISION_SHOOT_POLICY==VISION_SHOOT_MODE12_BURST ? LOAD_BURSTFIRE : LOAD_3_BULLET));
    now+=1; VisionAutoAimSet();
    close_to(gimbal_cmd_send.pitch,22); assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    id++; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
    online=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,22);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);

    // Re-entry rejects the frame cached before leaving manual control.
    online=1; gimbal_cmd_send.gimbal_mode=1;
    gimbal_fetch_data.gimbal_imu_data.Roll=-8;
    now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
    id++; now+=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
    copy_ok=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);

    // Cached frame is rejected on entry; first fresh frame uses wire velocity immediately.
    copy_ok=1; input.mode=1; input.yaw=0; input.yaw_vel=90;
    gimbal_cmd_send.gimbal_mode=1; now=1000; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    id++; now+=5; VisionAutoAimSet();
    float expected=90*VISION_YAW_FF_DIR*VISION_YAW_FF_K*0.01745329252f;
    close_to(gimbal_cmd_send.yaw_speed_feedforward,expected);
    now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.yaw_speed_feedforward,expected);

    // Signed velocity independent of position difference; a valid zero never falls back.
    id++; now+=5; input.yaw=10; input.yaw_vel=0; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    id++; now+=5; input.yaw_vel=-60; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,
             -60*VISION_YAW_FF_DIR*VISION_YAW_FF_K*0.01745329252f);
    id++; now+=5; input.yaw_vel=10000; VisionAutoAimSet();
    /* 来源ef61d93原测试要求限在180deg/s，现默认取消独立限速；同时回归可选旧模式。 */
    float large_ff = VISION_YAW_FF_LIMIT_ENABLE ? VISION_YAW_FF_MAX : 10000*VISION_YAW_FF_K;
    close_to(gimbal_cmd_send.yaw_speed_feedforward,large_ff*0.01745329252f);
    id++; now+=5; input.yaw_vel=-10000; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,-large_ff*0.01745329252f);
    id++; now+=5; input.yaw_vel=NAN; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    id++; now+=5; input.yaw_vel=INFINITY; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);

    input.yaw_vel=90; explicit_rx=1; rx_tick=now+5u; now=rx_tick+10;
    id++; VisionAutoAimSet(); close_to(gimbal_cmd_send.yaw_speed_feedforward,expected);
    // A newly observed frame can already be stale: do not restart its timeout.
    id++; now=rx_tick+51; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    rx_tick=now+5u; now=rx_tick; id++; input.yaw=20; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,expected); // Fresh velocity resumes directly.
    input.mode=0; rx_tick+=5; now=rx_tick; id++; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    input.mode=1; rx_tick+=5; now=rx_tick; id++; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,expected);
    online=0; VisionAutoAimSet(); close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    online=1; copy_ok=0; VisionAutoAimSet(); close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    // The uint32 HAL clock wraps; packet age remains unsigned elapsed time.
    copy_ok=online=1; explicit_rx=1; input.mode=VISION_RX_MODE_CONTROL;
    input.yaw_vel=90; gimbal_cmd_send.gimbal_mode=1;
    now=UINT32_MAX-20u; rx_tick=now; id++; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0); // Entry rejects its cached frame.
    now=UINT32_MAX-10u; rx_tick=now; id++; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,expected);
    now=39u; VisionAutoAimSet(); // Exactly 50 ms old across rollover remains usable.
    close_to(gimbal_cmd_send.yaw_speed_feedforward,expected);
    now=40u; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);

    // A first-observed packet is stale even across rollover; observation cannot refresh it.
    now=41u; id++; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,0);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    now=42u; rx_tick=now; id++; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw_speed_feedforward,expected);
    input.yaw_acc=720; input.pitch_acc=360; rx_tick=now; id++; VisionAutoAimSet();
    assert(gimbal_cmd_send.vision_control_valid && gimbal_cmd_send.vision_rx_tick_ms==rx_tick);
    close_to(gimbal_cmd_send.yaw_target_acceleration,720*VISION_YAW_DIR*0.01745329252f);
    close_to(gimbal_cmd_send.pitch_target_acceleration,360*VISION_PITCH_DIR*0.01745329252f);
    now+=51; VisionAutoAimSet();
    assert(!gimbal_cmd_send.vision_control_valid);
    assert(shoot_cmd_send.friction_mode==FRICTION_ON);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    close_to(gimbal_cmd_send.yaw_target_acceleration,0);
    close_to(gimbal_cmd_send.pitch_target_acceleration,0);
    puts("VisionAutoAimSet: direct yaw_vel, valid zero, units, limits, receive age, tick wrap and transitions passed");
}
'''
with tempfile.TemporaryDirectory(prefix="vision_auto_aim_") as directory:
    cfile = Path(directory) / "test.c"
    executable = Path(directory) / "test.exe"
    # 来源ef61d93：原只编译默认配置；现在同时验证独立限速的开/关两种模式。
    for limit_enabled in (0, 1):
        config = re.sub(r"#define VISION_YAW_FF_LIMIT_ENABLE[^\n]*",
                        f"#define VISION_YAW_FF_LIMIT_ENABLE {limit_enabled}", constants)
        # 来源4da5a4e旧写入：config + "\n" + stubs + function + cases。
        # 当前复用完整用例验证默认三发与mode=1/2连发策略。
        for policy in ("", "#define VISION_SHOOT_POLICY VISION_SHOOT_MODE12_BURST\n"):
            cfile.write_text(config + "\n" + policy + shoot_policy + stubs + function + cases, encoding="utf-8")
            subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                            str(cfile), "-lm", "-o", str(executable)], check=True)
            subprocess.run([str(executable)], check=True)

# 来源0cd590d：合入eabc876前的完整有效测试；停用原因是接收时间戳与视觉速度前馈接入，当前测试见上方。
# 0cd590d旧版 | """Compile and exercise the actual VisionAutoAimSet body with host-side I/O stubs.
# 0cd590d旧版 |
# 0cd590d旧版 | Run: python AI/tests/test_vision_auto_aim.py
# 0cd590d旧版 | Requires gcc; no board, serial connection, or third-party Python packages.
# 0cd590d旧版 | """
# 0cd590d旧版 | from pathlib import Path
# 0cd590d旧版 | import re
# 0cd590d旧版 | import subprocess
# 0cd590d旧版 | import tempfile
# 0cd590d旧版 |
# 0cd590d旧版 | ROOT = Path(__file__).resolve().parents[2]
# 0cd590d旧版 | source = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# 0cd590d旧版 | function = re.search(r"static void VisionAutoAimSet\([^\n]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)
# 0cd590d旧版 |
# 0cd590d旧版 | defines = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
# 0cd590d旧版 | names = [
# 0cd590d旧版 |     "GYRO2GIMBAL_DIR_PITCH", "VISION_YAW_DIR", "VISION_PITCH_DIR",
# 0cd590d旧版 |     "VISION_YAW_ERR_MAX", "VISION_CONTROL_TIMEOUT_MS", "VISION_SCAN_PITCH_STEP",
# 0cd590d旧版 |     "VISION_SCAN_PITCH_MIN", "VISION_SCAN_PITCH_MAX",
# 0cd590d旧版 |     "GIMBAL_PITCH_ABS_MIN_ANGLE", "GIMBAL_PITCH_ABS_MAX_ANGLE",
# 0cd590d旧版 | ]
# 0cd590d旧版 | constants = "\n".join(
# 0cd590d旧版 |     re.search(r"^#define " + name + r"\s+.*$", defines, re.MULTILINE).group(0)
# 0cd590d旧版 |     for name in names
# 0cd590d旧版 | )
# 0cd590d旧版 | stubs = r'''
# 0cd590d旧版 | #include <assert.h>
# 0cd590d旧版 | #include <stdint.h>
# 0cd590d旧版 | #include <math.h>
# 0cd590d旧版 | #include <stdio.h>
# 0cd590d旧版 | #define GIMBAL_VISION_MODE 3
# 0cd590d旧版 | #define VISION_RX_MODE_CONTROL 1
# 0cd590d旧版 | #define VISION_RX_MODE_CONTROL_AND_FIRE 2
# 0cd590d旧版 | #define SHOOT_ON 1
# 0cd590d旧版 | #define FRICTION_ON 1
# 0cd590d旧版 | #define FRICTION_OFF 0
# 0cd590d旧版 | #define LOAD_BURSTFIRE 1
# 0cd590d旧版 | #define LOAD_STOP 0
# 0cd590d旧版 | typedef struct { uint8_t mode; float yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc; } Vision_Recv_Data_s;
# 0cd590d旧版 | static struct { struct { float Yaw, YawTotalAngle, Roll; } gimbal_imu_data; } gimbal_fetch_data;
# 0cd590d旧版 | static struct { int gimbal_mode; float yaw_speed_feedforward, yaw, pitch; } gimbal_cmd_send;
# 0cd590d旧版 | static struct { int shoot_mode, friction_mode, load_mode; float shoot_rate; } shoot_cmd_send;
# 0cd590d旧版 | static Vision_Recv_Data_s input;
# 0cd590d旧版 | static uint32_t id;
# 0cd590d旧版 | static float now;
# 0cd590d旧版 | static uint8_t online=1, copy_ok=1;
# 0cd590d旧版 | static float DWT_GetTimeline_ms(void) { return now; }
# 0cd590d旧版 | static uint8_t VisionIsOnline(void) { return online; }
# 0cd590d旧版 | static uint8_t VisionGetSnapshot(Vision_Recv_Data_s *p, uint32_t *n) { *p=input; *n=id; return copy_ok; }
# 0cd590d旧版 | static void VisionDebugLogInput(const Vision_Recv_Data_s *p, uint8_t ok) { (void)p; (void)ok; }
# 0cd590d旧版 | static void JScopeSend4(float a, float b, float c, float d) { (void)a; (void)b; (void)c; (void)d; }
# 0cd590d旧版 | static float LimitFloat(float x, float lo, float hi) { return x<lo?lo:(x>hi?hi:x); }
# 0cd590d旧版 | static void close_to(float x, float expected) { assert(fabsf(x-expected)<0.001f); }
# 0cd590d旧版 | '''
# 0cd590d旧版 | cases = r'''
# 0cd590d旧版 | int main(void) {
# 0cd590d旧版 |     // Entry without a fresh frame holds the actual elevated gun, not 0 degrees.
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=26;
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.Yaw=10;
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=370;
# 0cd590d旧版 |     input.mode=1; input.yaw=15; input.pitch=-12;
# 0cd590d旧版 |     VisionAutoAimSet();
# 0cd590d旧版 |     close_to(gimbal_cmd_send.pitch,26); close_to(gimbal_cmd_send.yaw,370);
# 0cd590d旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 0cd590d旧版 |
# 0cd590d旧版 |     // Absolute targets: left-positive yaw and gun-up-negative pitch.
# 0cd590d旧版 |     id++; now=5; VisionAutoAimSet();
# 0cd590d旧版 |     close_to(gimbal_cmd_send.yaw,375); close_to(gimbal_cmd_send.pitch,12);
# 0cd590d旧版 |     assert(shoot_cmd_send.friction_mode==FRICTION_OFF);
# 0cd590d旧版 |
# 0cd590d旧版 |     // Shortest path across the signed yaw boundary.
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.Yaw=179;
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=539;
# 0cd590d旧版 |     input.yaw=-179; id++; now=10; VisionAutoAimSet();
# 0cd590d旧版 |     close_to(gimbal_cmd_send.yaw,541);
# 0cd590d旧版 |
# 0cd590d旧版 |     // Pitch mechanical limits; mode 2 alone permits feeding.
# 0cd590d旧版 |     input.mode=2; input.pitch=-60; id++; now=15; VisionAutoAimSet();
# 0cd590d旧版 |     close_to(gimbal_cmd_send.pitch,GIMBAL_PITCH_ABS_MAX_ANGLE);
# 0cd590d旧版 |     assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE);
# 0cd590d旧版 |
# 0cd590d旧版 |     // mode 0 ignores its angle fields, captures actual pose once, stops feeding.
# 0cd590d旧版 |     input.mode=0; input.yaw=0; input.pitch=0;
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=23;
# 0cd590d旧版 |     id++; now=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,23);
# 0cd590d旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=22;
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=538;
# 0cd590d旧版 |     now=25; VisionAutoAimSet();
# 0cd590d旧版 |     close_to(gimbal_cmd_send.pitch,23); close_to(gimbal_cmd_send.yaw,539);
# 0cd590d旧版 |
# 0cd590d旧版 |     // Offline protection is independent of the longer daemon online window.
# 0cd590d旧版 |     input.mode=2; input.pitch=-10; id++; now=30; VisionAutoAimSet();
# 0cd590d旧版 |     now=30+VISION_CONTROL_TIMEOUT_MS; VisionAutoAimSet();
# 0cd590d旧版 |     assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE);
# 0cd590d旧版 |     now+=1; VisionAutoAimSet();
# 0cd590d旧版 |     close_to(gimbal_cmd_send.pitch,22); assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 0cd590d旧版 |     id++; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
# 0cd590d旧版 |     online=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,22);
# 0cd590d旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 0cd590d旧版 |
# 0cd590d旧版 |     // Re-entry rejects the frame cached before leaving manual control.
# 0cd590d旧版 |     online=1; gimbal_cmd_send.gimbal_mode=1;
# 0cd590d旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=-8;
# 0cd590d旧版 |     now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
# 0cd590d旧版 |     id++; now+=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
# 0cd590d旧版 |     copy_ok=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
# 0cd590d旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 0cd590d旧版 |     puts("VisionAutoAimSet: mode transitions, absolute targets, wrap, limits and timeout passed");
# 0cd590d旧版 | }
# 0cd590d旧版 | '''
# 0cd590d旧版 | with tempfile.TemporaryDirectory(prefix="vision_auto_aim_") as directory:
# 0cd590d旧版 |     cfile = Path(directory) / "test.c"
# 0cd590d旧版 |     executable = Path(directory) / "test.exe"
# 0cd590d旧版 |     cfile.write_text(constants + "\n" + stubs + function + cases, encoding="utf-8")
# 0cd590d旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
# 0cd590d旧版 |                     str(cfile), "-lm", "-o", str(executable)], check=True)
# 0cd590d旧版 |     subprocess.run([str(executable)], check=True)

# NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN
# 历史完整测试源码：改造前提交6d6860f；只作对照，当前执行上方测试。
# 旧版 | """Compile and exercise the actual VisionAutoAimSet body with host-side I/O stubs.
# 旧版 |
# 旧版 | Run: python AI/tests/test_vision_auto_aim.py
# 旧版 | Requires gcc; no board, serial connection, or third-party Python packages.
# 旧版 | """
# 旧版 | from pathlib import Path
# 旧版 | import re
# 旧版 | import subprocess
# 旧版 | import tempfile
# 旧版 |
# 旧版 | ROOT = Path(__file__).resolve().parents[2]
# 旧版 | source = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# 旧版 | start = source.index("static void VisionAutoAimSet()")
# 旧版 | end = source.index("\nvoid RobotCMDInit()", start)
# 旧版 | function = source[start:end]
# 旧版 | defines = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
# 旧版 | names = [
# 旧版 |     "GYRO2GIMBAL_DIR_PITCH", "VISION_YAW_DIR", "VISION_PITCH_DIR",
# 旧版 |     "VISION_YAW_ERR_MAX", "VISION_CONTROL_TIMEOUT_MS", "VISION_SCAN_PITCH_STEP",
# 旧版 |     "VISION_SCAN_PITCH_MIN", "VISION_SCAN_PITCH_MAX",
# 旧版 |     "GIMBAL_PITCH_ABS_MIN_ANGLE", "GIMBAL_PITCH_ABS_MAX_ANGLE",
# 旧版 | ]
# 旧版 | constants = "\n".join(
# 旧版 |     re.search(r"^#define " + name + r"\s+.*$", defines, re.MULTILINE).group(0)
# 旧版 |     for name in names
# 旧版 | )
# 旧版 | stubs = r'''
# 旧版 | #include <assert.h>
# 旧版 | #include <stdint.h>
# 旧版 | #include <math.h>
# 旧版 | #include <stdio.h>
# 旧版 | #define GIMBAL_VISION_MODE 3
# 旧版 | #define VISION_RX_MODE_CONTROL 1
# 旧版 | #define VISION_RX_MODE_CONTROL_AND_FIRE 2
# 旧版 | #define SHOOT_ON 1
# 旧版 | #define FRICTION_ON 1
# 旧版 | #define FRICTION_OFF 0
# 旧版 | #define LOAD_BURSTFIRE 1
# 旧版 | #define LOAD_STOP 0
# 旧版 | typedef struct { uint8_t mode; float yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc; } Vision_Recv_Data_s;
# 旧版 | static struct { struct { float Yaw, YawTotalAngle, Roll; } gimbal_imu_data; } gimbal_fetch_data;
# 旧版 | static struct { int gimbal_mode; float yaw_speed_feedforward, yaw, pitch; } gimbal_cmd_send;
# 旧版 | static struct { int shoot_mode, friction_mode, load_mode; float shoot_rate; } shoot_cmd_send;
# 旧版 | static Vision_Recv_Data_s input;
# 旧版 | static uint32_t id;
# 旧版 | static float now;
# 旧版 | static uint8_t online=1, copy_ok=1;
# 旧版 | static float DWT_GetTimeline_ms(void) { return now; }
# 旧版 | static uint8_t VisionIsOnline(void) { return online; }
# 旧版 | static uint8_t VisionGetSnapshot(Vision_Recv_Data_s *p, uint32_t *n) { *p=input; *n=id; return copy_ok; }
# 旧版 | static void VisionDebugLogInput(const Vision_Recv_Data_s *p, uint8_t ok) { (void)p; (void)ok; }
# 旧版 | static void JScopeSend4(float a, float b, float c, float d) { (void)a; (void)b; (void)c; (void)d; }
# 旧版 | static float LimitFloat(float x, float lo, float hi) { return x<lo?lo:(x>hi?hi:x); }
# 旧版 | static void close_to(float x, float expected) { assert(fabsf(x-expected)<0.001f); }
# 旧版 | '''
# 旧版 | cases = r'''
# 旧版 | int main(void) {
# 旧版 |     // Entry without a fresh frame holds the actual elevated gun, not 0 degrees.
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=26;
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.Yaw=10;
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=370;
# 旧版 |     input.mode=1; input.yaw=15; input.pitch=-12;
# 旧版 |     VisionAutoAimSet();
# 旧版 |     close_to(gimbal_cmd_send.pitch,26); close_to(gimbal_cmd_send.yaw,370);
# 旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 旧版 |
# 旧版 |     // Absolute targets: left-positive yaw and gun-up-negative pitch.
# 旧版 |     id++; now=5; VisionAutoAimSet();
# 旧版 |     close_to(gimbal_cmd_send.yaw,375); close_to(gimbal_cmd_send.pitch,12);
# 旧版 |     assert(shoot_cmd_send.friction_mode==FRICTION_OFF);
# 旧版 |
# 旧版 |     // Shortest path across the signed yaw boundary.
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.Yaw=179;
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=539;
# 旧版 |     input.yaw=-179; id++; now=10; VisionAutoAimSet();
# 旧版 |     close_to(gimbal_cmd_send.yaw,541);
# 旧版 |
# 旧版 |     // Pitch mechanical limits; mode 2 alone permits feeding.
# 旧版 |     input.mode=2; input.pitch=-60; id++; now=15; VisionAutoAimSet();
# 旧版 |     close_to(gimbal_cmd_send.pitch,GIMBAL_PITCH_ABS_MAX_ANGLE);
# 旧版 |     assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE);
# 旧版 |
# 旧版 |     // mode 0 ignores its angle fields, captures actual pose once, stops feeding.
# 旧版 |     input.mode=0; input.yaw=0; input.pitch=0;
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=23;
# 旧版 |     id++; now=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,23);
# 旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=22;
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=538;
# 旧版 |     now=25; VisionAutoAimSet();
# 旧版 |     close_to(gimbal_cmd_send.pitch,23); close_to(gimbal_cmd_send.yaw,539);
# 旧版 |
# 旧版 |     // Offline protection is independent of the longer daemon online window.
# 旧版 |     input.mode=2; input.pitch=-10; id++; now=30; VisionAutoAimSet();
# 旧版 |     now=30+VISION_CONTROL_TIMEOUT_MS; VisionAutoAimSet();
# 旧版 |     assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE);
# 旧版 |     now+=1; VisionAutoAimSet();
# 旧版 |     close_to(gimbal_cmd_send.pitch,22); assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 旧版 |     id++; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
# 旧版 |     online=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,22);
# 旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 旧版 |
# 旧版 |     // Re-entry rejects the frame cached before leaving manual control.
# 旧版 |     online=1; gimbal_cmd_send.gimbal_mode=1;
# 旧版 |     gimbal_fetch_data.gimbal_imu_data.Roll=-8;
# 旧版 |     now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
# 旧版 |     id++; now+=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
# 旧版 |     copy_ok=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
# 旧版 |     assert(shoot_cmd_send.load_mode==LOAD_STOP);
# 旧版 |     puts("VisionAutoAimSet: mode transitions, absolute targets, wrap, limits and timeout passed");
# 旧版 | }
# 旧版 | '''
# 旧版 | with tempfile.TemporaryDirectory(prefix="vision_auto_aim_") as directory:
# 旧版 |     cfile = Path(directory) / "test.c"
# 旧版 |     executable = Path(directory) / "test.exe"
# 旧版 |     cfile.write_text(constants + "\n" + stubs + function + cases, encoding="utf-8")
# 旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
# 旧版 |                     str(cfile), "-lm", "-o", str(executable)], check=True)
# 旧版 |     subprocess.run([str(executable)], check=True)
# NSE_LEGACY_SNAPSHOT_6D6860F_END
