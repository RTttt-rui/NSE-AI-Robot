"""Run upper-board control/protocol/RTT regressions without connecting hardware."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / "upper_board/AI/tests"
names = ("sp_protocol", "jscope_frames", "feedforward_identification", "vision_auto_aim",
         "vision_timestamp", "gimbal_handoff", "yaw_mount", "yaw_profiles", "gimbal_limits", "remote_channels")
names += ("waveform_spectrum",)
names += ("pid_feedforward", "yaw_boundary_feedforward")
names += ("vision_usb_reconnect",)
names += ("pitch_pid_test",)
names += ("pitch_open_loop",)
for name in names:
    subprocess.run([sys.executable, str(TESTS / ("test_" + name + ".py"))], check=True)
with tempfile.TemporaryDirectory(prefix="nse_gimbal_headers_") as directory:
    for name in ("yaw_home", "gimbal_frame"):
        exe = Path(directory) / (name + ".exe")
        subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                        str(TESTS / ("test_" + name + ".c")), "-lm", "-o", str(exe)], check=True)
        # 来源3c0948f旧调用无timeout，防止异常断言被Windows错误报告挂起。
        subprocess.run([str(exe)], check=True, timeout=20)
# 来源ec85fd7旧提示：print("PASS: 10 Python regression entries and 2 production-header C tests")
print(f"PASS: {len(names)} Python regression entries and 2 production-header C tests")
