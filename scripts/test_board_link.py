"""Run production wire/session/transport tests with host GCC; never connect hardware."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
# 新增完整INS重标定回归；3719544的采样测试只覆盖独立窗口，未执行真实INS事务。
subprocess.run([__import__("sys").executable, str(ROOT / "tests/board_link/test_rezero_ins.py")], check=True)
COMMON = ROOT / "common/board_link"
TESTS = ROOT / "tests/board_link"
with tempfile.TemporaryDirectory(prefix="nse_board_tests_") as directory:
    for test in ("protocol", "transport", "stability"):
        output = Path(directory) / (test + ".exe")
        sources = [str(TESTS / ("test_" + test + ".c")), str(COMMON / "board_protocol.c")]
        if test == "transport":
            sources.append(str(COMMON / "board_link.c"))
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I" + str(COMMON), "-I" + str(TESTS / "mocks"),
                        *sources, "-o", str(output)], check=True)
        subprocess.run([str(output)], check=True)
        if test == "transport":
            subprocess.run([str(output), "lower"], check=True)
            subprocess.run([str(output), "lower", "rng-fail"], check=True)
    output = Path(directory) / "rezero.exe"
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(COMMON), str(TESTS / "test_rezero.c"),
                    "-lm", "-o", str(output)], check=True)
    subprocess.run([str(output)], check=True)

# 旧入口（5fc842d）：仅运行referee、shoot。新增lower_cmd覆盖真实下板模式与反复停止恢复。
# for name in ("referee", "shoot"):
# 41ca41e入口保留：for name in ("referee", "shoot", "lower_cmd", "bsp", "power", "imu_snapshot"):
# 027213d入口保留：for name in ("referee", "shoot", "lower_cmd", "bsp", "power", "imu_snapshot", "lower_motor"):
# 942a506入口保留：for name in ("referee", "shoot", "lower_cmd", "bsp", "power", "imu_snapshot", "lower_motor", "lower_yaw_return"):
# 来源8ce5853旧入口：缺少真实ShootInit/OSTaskInit启动回归，现停用，当前入口见下方。
# for name in ("referee", "shoot", "lower_cmd", "bsp", "power", "imu_snapshot", "lower_motor", "lower_yaw_return", "chassis_spin_restore"):
# 本轮启动回归接入后的旧入口（尚缺并发通信/Daemon故障注入），现入口见下方。
# for name in ("referee", "shoot", "upper_startup", "lower_cmd", "bsp", "power", "imu_snapshot", "lower_motor", "lower_yaw_return", "chassis_spin_restore"):
# 来源40b55f6旧入口缺少雷达假裁判回传回归，保留对照；当前入口见下方，补测宏开/关和UART帧。
# for name in ("referee", "shoot", "upper_startup", "transport_timing", "daemon", "lower_cmd", "bsp", "power", "imu_snapshot", "lower_motor", "lower_yaw_return", "chassis_spin_restore"):
# 来源7938118旧入口未包含全向轮与适配层回归；现新增chassis_kinematics，其余保持。
# for name in ("referee", "navigation_referee", "shoot", "upper_startup", "transport_timing", "daemon", "lower_cmd", "bsp", "power", "imu_snapshot", "lower_motor", "lower_yaw_return", "chassis_spin_restore"):
# 本轮增加统一RTT模式/11通道回归，旧列表仅缺少"rtt_monitor"，其余保持。
# 2026-11-16链路复查新增lower_remote；原d8132b8入口无此项，其余保持。
# 来源bda395c旧入口未包含大Yaw自瞄协同回归；当前在末尾新增"big_yaw_vision_assist"，其余保持。
# for name in ("referee", "navigation_referee", "shoot", "upper_startup", "transport_timing", "daemon", "lower_remote", "lower_cmd", "bsp", "power", "chassis_kinematics", "rtt_monitor", "imu_snapshot", "lower_motor", "lower_yaw_return", "chassis_spin_restore"):
for name in ("referee", "navigation_referee", "shoot", "upper_startup", "transport_timing", "daemon", "lower_remote", "lower_cmd", "bsp", "power", "chassis_kinematics", "rtt_monitor", "imu_snapshot", "lower_motor", "lower_yaw_return", "chassis_spin_restore", "big_yaw_vision_assist"):
    subprocess.run([__import__("sys").executable, str(TESTS / ("test_" + name + ".py"))], check=True)

# 历史实现：e563b96；稳定性优化前版本，仅作对照，当前实现见上方。
# 旧版 | """Run production wire/session/transport tests with host GCC; never connect hardware."""
# 旧版 | from pathlib import Path
# 旧版 | import subprocess
# 旧版 | import tempfile
# 旧版 |
# 旧版 | ROOT = Path(__file__).resolve().parents[1]
# 旧版 | COMMON = ROOT / "common/board_link"
# 旧版 | TESTS = ROOT / "tests/board_link"
# 旧版 | with tempfile.TemporaryDirectory(prefix="nse_board_tests_") as directory:
# 旧版 |     for test in ("protocol", "transport"):
# 旧版 |         output = Path(directory) / (test + ".exe")
# 旧版 |         sources = [str(TESTS / ("test_" + test + ".c")), str(COMMON / "board_protocol.c")]
# 旧版 |         if test == "transport":
# 旧版 |             sources.append(str(COMMON / "board_link.c"))
# 旧版 |         subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
# 旧版 |                         "-I" + str(COMMON), "-I" + str(TESTS / "mocks"),
# 旧版 |                         *sources, "-o", str(output)], check=True)
# 旧版 |         subprocess.run([str(output)], check=True)
# 旧版 |         if test == "transport":
# 旧版 |             subprocess.run([str(output), "lower"], check=True)
# 旧版 |             subprocess.run([str(output), "lower", "rng-fail"], check=True)
# 旧版 |
# 旧版 | # 旧入口（5fc842d）：仅运行referee、shoot。新增lower_cmd覆盖真实下板模式与反复停止恢复。
# 旧版 | # for name in ("referee", "shoot"):
# 旧版 | for name in ("referee", "shoot", "lower_cmd"):
# 旧版 |     subprocess.run([__import__("sys").executable, str(TESTS / ("test_" + name + ".py"))], check=True)
