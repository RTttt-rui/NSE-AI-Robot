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
start = source.index("static void VisionAutoAimSet()")
end = source.index("\nvoid RobotCMDInit()", start)
function = source[start:end]
defines = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
names = [
    "GYRO2GIMBAL_DIR_PITCH", "VISION_YAW_DIR", "VISION_PITCH_DIR",
    "VISION_YAW_ERR_MAX", "VISION_CONTROL_TIMEOUT_MS", "VISION_SCAN_PITCH_STEP",
    "VISION_SCAN_PITCH_MIN", "VISION_SCAN_PITCH_MAX",
    "GIMBAL_PITCH_ABS_MIN_ANGLE", "GIMBAL_PITCH_ABS_MAX_ANGLE",
]
constants = "\n".join(
    re.search(r"^#define " + name + r"\s+.*$", defines, re.MULTILINE).group(0)
    for name in names
)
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
#define LOAD_STOP 0
typedef struct { uint8_t mode; float yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc; } Vision_Recv_Data_s;
static struct { struct { float Yaw, YawTotalAngle, Roll; } gimbal_imu_data; } gimbal_fetch_data;
static struct { int gimbal_mode; float yaw_speed_feedforward, yaw, pitch; } gimbal_cmd_send;
static struct { int shoot_mode, friction_mode, load_mode; float shoot_rate; } shoot_cmd_send;
static Vision_Recv_Data_s input;
static uint32_t id;
static float now;
static uint8_t online=1, copy_ok=1;
static float DWT_GetTimeline_ms(void) { return now; }
static uint8_t VisionIsOnline(void) { return online; }
static uint8_t VisionGetSnapshot(Vision_Recv_Data_s *p, uint32_t *n) { *p=input; *n=id; return copy_ok; }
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
    assert(shoot_cmd_send.load_mode==LOAD_STOP);

    // Absolute targets: left-positive yaw and gun-up-negative pitch.
    id++; now=5; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw,375); close_to(gimbal_cmd_send.pitch,12);
    assert(shoot_cmd_send.friction_mode==FRICTION_OFF);

    // Shortest path across the signed yaw boundary.
    gimbal_fetch_data.gimbal_imu_data.Yaw=179;
    gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=539;
    input.yaw=-179; id++; now=10; VisionAutoAimSet();
    close_to(gimbal_cmd_send.yaw,541);

    // Pitch mechanical limits; mode 2 alone permits feeding.
    input.mode=2; input.pitch=-60; id++; now=15; VisionAutoAimSet();
    close_to(gimbal_cmd_send.pitch,GIMBAL_PITCH_ABS_MAX_ANGLE);
    assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE);

    // mode 0 ignores its angle fields, captures actual pose once, stops feeding.
    input.mode=0; input.yaw=0; input.pitch=0;
    gimbal_fetch_data.gimbal_imu_data.Roll=23;
    id++; now=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,23);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    gimbal_fetch_data.gimbal_imu_data.Roll=22;
    gimbal_fetch_data.gimbal_imu_data.YawTotalAngle=538;
    now=25; VisionAutoAimSet();
    close_to(gimbal_cmd_send.pitch,23); close_to(gimbal_cmd_send.yaw,539);

    // Offline protection is independent of the longer daemon online window.
    input.mode=2; input.pitch=-10; id++; now=30; VisionAutoAimSet();
    now=30+VISION_CONTROL_TIMEOUT_MS; VisionAutoAimSet();
    assert(shoot_cmd_send.load_mode==LOAD_BURSTFIRE);
    now+=1; VisionAutoAimSet();
    close_to(gimbal_cmd_send.pitch,22); assert(shoot_cmd_send.load_mode==LOAD_STOP);
    id++; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
    online=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,22);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);

    // Re-entry rejects the frame cached before leaving manual control.
    online=1; gimbal_cmd_send.gimbal_mode=1;
    gimbal_fetch_data.gimbal_imu_data.Roll=-8;
    now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
    id++; now+=20; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,10);
    copy_ok=0; now+=5; VisionAutoAimSet(); close_to(gimbal_cmd_send.pitch,-8);
    assert(shoot_cmd_send.load_mode==LOAD_STOP);
    puts("VisionAutoAimSet: mode transitions, absolute targets, wrap, limits and timeout passed");
}
'''
with tempfile.TemporaryDirectory(prefix="vision_auto_aim_") as directory:
    cfile = Path(directory) / "test.c"
    executable = Path(directory) / "test.exe"
    cfile.write_text(constants + "\n" + stubs + function + cases, encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    str(cfile), "-lm", "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
