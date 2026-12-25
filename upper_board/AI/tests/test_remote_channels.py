"""Decode real 18-byte DBUS packets to check signed left/right symmetry.

Run: python AI/tests/test_remote_channels.py
Exercises production decoding with encoded wire packets, without a receiver.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "modules/remote/remote_control.c").read_text(encoding="utf-8")
header = (ROOT / "modules/remote/remote_control.h").read_text(encoding="utf-8")
header = re.sub(r"^#include[^\n]*", "", header, flags=re.M)
functions = "\n".join(
    re.search(r"static void " + name + r"\([^\n]*\)\s*\{.*?^\}",
              source, re.M | re.S).group(0)
    for name in ("RectifyRCjoystick", "sbus_to_rc")
)
tests = r'''
static void packet(uint8_t bytes[18], const int values[4]) {
    memset(bytes, 0, 18);
    for (int channel = 0; channel < 4; ++channel) {
        uint16_t value = (uint16_t)(values[channel] + RC_CH_VALUE_OFFSET);
        for (int bit = 0; bit < 11; ++bit) {
            int wire_bit = 11 * channel + bit;
            bytes[wire_bit / 8] |= ((value >> bit) & 1u) << (wire_bit % 8);
        }
    }
    bytes[5] |= RC_SW_MID << 4 | RC_SW_DOWN << 6;
    bytes[16] = RC_CH_VALUE_OFFSET & 0xff;
    bytes[17] = RC_CH_VALUE_OFFSET >> 8;
}
int main(void) {
    const int values[] = {-660, -330, 0, 330, 660};
    for (int channel = 0; channel < 4; ++channel) {
        for (unsigned int i = 0; i < sizeof(values)/sizeof(values[0]); ++i) {
            uint8_t bytes[18];
            int input[4] = {0};
            input[channel] = values[i];
            packet(bytes, input);
            sbus_to_rc(bytes);
            assert(rc_ctrl[TEMP].rc.rocker_r_ == input[0]);
            assert(rc_ctrl[TEMP].rc.rocker_r1 == input[1]);
            assert(rc_ctrl[TEMP].rc.rocker_l_ == input[2]);
            assert(rc_ctrl[TEMP].rc.rocker_l1 == input[3]);
            assert(rc_ctrl[TEMP].rc.switch_left == RC_SW_DOWN);
            assert(rc_ctrl[TEMP].rc.switch_right == RC_SW_MID);
        }
    }
    puts("PASS: actual DBUS decoder preserves +/-330 and +/-660 on all four channels without cross-talk");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="remote_channels_") as directory:
    cfile = Path(directory) / "test.c"
    exe = Path(directory) / "test.exe"
    cfile.write_text("#include <assert.h>\n#include <stdint.h>\n#include <stdio.h>\n"
                     "#include <stdlib.h>\n#include <string.h>\n"
                     "typedef int UART_HandleTypeDef;\n" + header +
                     "\nstatic RC_ctrl_t rc_ctrl[2];\n" + functions + tests,
                     encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    str(cfile), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
