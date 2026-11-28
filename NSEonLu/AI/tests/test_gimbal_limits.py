"""Host regression test for the actual command-limit function; no motor I/O.

Run: python AI/tests/test_gimbal_limits.py
Requires gcc. Tests configured and asymmetric limits without flashing firmware.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
header = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
function = re.search(
    r"static void GimbalLimitCommand\(void\)\s*\{.*?\n\}", source, re.S
).group(0)
names = [
    "GIMBAL_YAW_ABS_MIN_ANGLE", "GIMBAL_YAW_ABS_MAX_ANGLE",
    "GIMBAL_PITCH_ABS_MIN_ANGLE", "GIMBAL_PITCH_ABS_MAX_ANGLE",
]
configured = "\n".join(
    re.search(r"^#define " + name + r"\s+.*$", header, re.M).group(0)
    for name in names
)
asymmetric = "\n".join(
    f"#define {name} {value}f"
    for name, value in zip(names, (-45.0, 70.0, -20.0, 25.0))
)
stubs = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
/* 来源ef61d93旧stub无加速度；现验证两轴速度前馈与Yaw加速度前馈的边界方向。 */
static struct { float yaw, pitch, yaw_speed_feedforward, pitch_speed_feedforward, yaw_target_acceleration; } gimbal_cmd_send;
static float LimitFloat(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
static void check(float yaw, float pitch, float yaw_ff, float pitch_ff,
                  float expected_yaw, float expected_pitch, float expected_yaw_ff, float expected_pitch_ff) {
    gimbal_cmd_send.yaw = yaw;
    gimbal_cmd_send.pitch = pitch;
    gimbal_cmd_send.yaw_speed_feedforward = yaw_ff;
    gimbal_cmd_send.pitch_speed_feedforward = pitch_ff;
    GimbalLimitCommand();
    assert(fabsf(gimbal_cmd_send.yaw - expected_yaw) < 0.0001f);
    assert(fabsf(gimbal_cmd_send.pitch - expected_pitch) < 0.0001f);
    assert(fabsf(gimbal_cmd_send.yaw_speed_feedforward - expected_yaw_ff) < 0.0001f);
    assert(fabsf(gimbal_cmd_send.pitch_speed_feedforward - expected_pitch_ff) < 0.0001f);
}
int main(void) {
    const float lo = GIMBAL_YAW_ABS_MIN_ANGLE, hi = GIMBAL_YAW_ABS_MAX_ANGLE;
    const float pl = GIMBAL_PITCH_ABS_MIN_ANGLE, ph = GIMBAL_PITCH_ABS_MAX_ANGLE;
    const float mid = (lo + hi) * 0.5f, pm = (pl + ph) * 0.5f;
    assert(lo < hi && pl < ph);
    check(mid, pm, 12, 8, mid, pm, 12, 8); // Interior commands remain unchanged.
    check(hi, ph, 12, 8, hi, ph, 0, 0);    // Outward feedforward at either endpoint stops.
    check(lo, pl, -12, -8, lo, pl, 0, 0);
    check(hi, pm, -12, -8, hi, pm, -12, -8); // Inward commands remain available.
    check(lo, pm, 12, 8, lo, pm, 12, 8);
    check(hi + 720, ph + 100, 12, 8, hi, ph, 0, 0); // Multi-turn values clamp, never wrap.
    check(lo - 720, pl - 100, -12, -8, lo, pl, 0, 0);
    check(hi + 1, pm, -12, 8, hi, pm, -12, 8);
    check(lo - 1, pm, 12, -8, lo, pm, 12, -8);
    gimbal_cmd_send.yaw=hi; gimbal_cmd_send.yaw_target_acceleration=100;
    GimbalLimitCommand(); assert(gimbal_cmd_send.yaw_target_acceleration==0);
    gimbal_cmd_send.yaw=lo; gimbal_cmd_send.yaw_target_acceleration=-100;
    GimbalLimitCommand(); assert(gimbal_cmd_send.yaw_target_acceleration==0);
    gimbal_cmd_send.yaw=hi; gimbal_cmd_send.yaw_target_acceleration=-100;
    GimbalLimitCommand(); assert(gimbal_cmd_send.yaw_target_acceleration==-100);
    for (int i = 0; i < 1000; ++i) {
        // Repeated cumulative input cannot push the published target past its limit.
        gimbal_cmd_send.yaw += 1;
        GimbalLimitCommand();
        assert(gimbal_cmd_send.yaw >= lo && gimbal_cmd_send.yaw <= hi);
    }
    puts("gimbal command limits passed");
}
'''
with tempfile.TemporaryDirectory(prefix="gimbal_limits_") as directory:
    cfile = Path(directory) / "test.c"
    exe = Path(directory) / "test.exe"
    for constants in (configured, asymmetric):
        cfile.write_text(constants + "\nstatic void GimbalLimitCommand(void);\n" +
                         stubs + "\n" + function, encoding="utf-8")
        subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        str(cfile), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
