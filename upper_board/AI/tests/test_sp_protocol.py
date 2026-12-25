"""Exercise real SP packed frames, CRC, units and invalid-frame rejection.

Reference: sp_vision_25 bd9f5e7 io/gimbal/gimbal.hpp and tools/crc.cpp.
Python builds independent little-endian frames and bitwise CRC; C uses production code.
"""
from pathlib import Path
import re
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "modules/master_machine/master_process.c").read_text(encoding="utf-8")
header = (ROOT / "modules/master_machine/master_process.h").read_text(encoding="utf-8")
header = re.sub(r"^#include[^\n]*", "", header, flags=re.M)


def checksum(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc


payload = struct.pack("<2sB6f", b"SP", 1, .1, 1, 20, -.2, -2, -30)
wire = payload + struct.pack("<H", checksum(payload))
assert len(wire) == 29 and checksum(b"123456789") == 0x6F91
names = ["VisionWireAngleToDegree", "VisionReadPackedFloat", "VisionAngleValueValid",
         "VisionWritePackedFloat", "VisionWritePackedU16", "VisionModeToWireMode",
         "VisionQuaternionValid", "VisionSetFlag", "VisionSetAltitude", "VisionCommitFrame", "VisionDecodeFrame"]
functions = "\n".join(re.search(
    r"^(?:static )?(?:void|uint8_t|float) " + name + r"\([^)]*\)\s*\{.*?^\}",
    source, re.M | re.S).group(0) for name in names)
counters = "\n".join(re.findall(r"^volatile (?:uint32_t|uint8_t|float) vision_debug_\w+;", source, re.M))
stubs = r'''
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include "vision_crc.h"
#define RAD_2_DEGREE 57.295779513f
#define DEGREE_2_RAD 0.017453292519943295f
#define __DMB() ((void)0)
static uint32_t HAL_GetTick(void) { return 123; }
static void DaemonReload(void *instance) { (void)instance; }
static void *vision_daemon_instance;
static Vision_Recv_Data_s vision_recv_data;
static Vision_Fire_Event_s vision_fire_event;
static Vision_Send_s vision_send_data;
static volatile uint32_t vision_data_seq, vision_frame_id, vision_rx_tick_ms;
static void VisionDebugLogTxQuaternion(uint8_t ok) { (void)ok; }
'''
cases = r'''
int main(void) {
    _Static_assert(sizeof(Vision_Recv_s)==29 && sizeof(Vision_Send_s)==43,"SP sizes");
    _Static_assert(offsetof(Vision_Recv_s,yaw)==3 && offsetof(Vision_Recv_s,yaw_acc)==11 &&
                   offsetof(Vision_Recv_s,pitch_acc)==23 && offsetof(Vision_Recv_s,checksum)==27,"SP RX offsets");
    _Static_assert(offsetof(Vision_Send_s,q)==3 && offsetof(Vision_Send_s,yaw)==19 &&
                   offsetof(Vision_Send_s,pitch_vel)==31 && offsetof(Vision_Send_s,checksum)==41,"SP TX offsets");
    uint8_t frame[] = {FRAME_BYTES};
    assert(Vision_Get_CRC16_Check_Sum((uint8_t *)"123456789",9,0xffff)==0x6f91);
    VisionDecodeFrame(frame);
    assert(vision_frame_id==1 && vision_rx_tick_ms==123 && vision_recv_data.mode==1);
    assert(fabsf(vision_recv_data.yaw-0.1f*RAD_2_DEGREE)<1e-4f);
    assert(fabsf(vision_recv_data.yaw_vel-RAD_2_DEGREE)<1e-4f);
    assert(fabsf(vision_recv_data.yaw_acc-20*RAD_2_DEGREE)<.001f);
    assert(fabsf(vision_recv_data.pitch_acc+30*RAD_2_DEGREE)<.001f);
    frame[9]^=1;VisionDecodeFrame(frame);assert(vision_frame_id==1 && vision_debug_crc_fail_cnt==1);
    frame[0]='X';VisionDecodeFrame(frame);assert(vision_debug_header_fail_cnt==1);
    frame[0]='S';frame[2]=9;Vision_Append_CRC16_Check_Sum(frame,sizeof(frame));
    VisionDecodeFrame(frame);assert(vision_frame_id==1 && vision_debug_mode_fail_cnt==1);
    frame[2]=1;float invalid=NAN;memcpy(frame+11,&invalid,4);
    Vision_Append_CRC16_Check_Sum(frame,sizeof(frame));VisionDecodeFrame(frame);
    assert(vision_frame_id==1 && vision_debug_value_fail_cnt==1);
    float q[4]={1,0,0,0};
    VisionSetFlag(COLOR_RED,VISION_MODE_AIM,23);
    VisionSetAltitude(90,-30,0,180,-60,q);
    assert(vision_send_data.mode==1 && vision_send_data.header[0]=='S' && vision_send_data.header[1]=='P');
    assert(fabsf(VisionReadPackedFloat(&vision_send_data.yaw)-1.57079633f)<1e-5f);
    assert(fabsf(VisionReadPackedFloat(&vision_send_data.yaw_vel)-3.14159265f)<1e-5f);
    assert(fabsf(VisionReadPackedFloat(&vision_send_data.pitch)+.523598776f)<1e-5f);
    assert(fabsf(VisionReadPackedFloat(&vision_send_data.pitch_vel)+1.04719755f)<1e-5f);
    assert(VisionReadPackedFloat(&vision_send_data.q[0])==1 && vision_send_data.bullet_count==0);
    Vision_Append_CRC16_Check_Sum((uint8_t *)&vision_send_data,sizeof(vision_send_data));
    assert(Vision_Verify_CRC16_Check_Sum((uint8_t *)&vision_send_data,43));
    puts("PASS: production SP 29/43-byte layout, CRC golden vector, angle/rate/acc units and invalid-frame rejection");
}
'''.replace("FRAME_BYTES", ",".join(str(byte) for byte in wire))
with tempfile.TemporaryDirectory(prefix="nse_sp_protocol_") as directory:
    tmp = Path(directory)
    (tmp / "test.c").write_text("#include <stdint.h>\n"+header+stubs+counters+functions+cases, encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I"+str(ROOT/"modules/algorithm"), str(tmp/"test.c"),
                    str(ROOT/"modules/algorithm/vision_crc.c"), "-lm", "-o", str(tmp/"test.exe")], check=True)
    subprocess.run([str(tmp/"test.exe")], check=True)
