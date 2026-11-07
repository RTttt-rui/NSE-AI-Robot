"""Run production wire/session/transport tests with host GCC; never connect hardware."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
COMMON = ROOT / "common/board_link"
TESTS = ROOT / "tests/board_link"
with tempfile.TemporaryDirectory(prefix="nse_board_tests_") as directory:
    for test in ("protocol", "transport"):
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

for name in ("referee", "shoot"):
    subprocess.run([__import__("sys").executable, str(TESTS / ("test_" + name + ".py"))], check=True)
