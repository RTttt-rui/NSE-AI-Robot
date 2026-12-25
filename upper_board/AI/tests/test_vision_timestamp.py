"""Exercise production timed vision snapshots, no-frame state and HAL tick rollover.

Adapted from external eabc8764031879fb6e3bc460eff32f0049b78e6b.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "modules/master_machine/master_process.c").read_text(encoding="utf-8")
header = (ROOT / "modules/master_machine/master_process.h").read_text(encoding="utf-8")
header = re.sub(r"^#include[^\n]*", "", header, flags=re.M)
names = ["VisionWireAngleToDegree", "VisionReadPackedFloat", "VisionAngleValueValid",
         "VisionCommitFrame", "VisionGetSnapshot", "VisionGetTimedSnapshot", "VisionGetFireSnapshot"]
functions = "\n".join(re.search(
    r"^(?:static )?(?:void|uint8_t|float) " + name + r"\([^)]*\)\s*\{.*?^\}",
    source, re.M | re.S).group(0) for name in names)
stubs = r'''
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define RAD_2_DEGREE 57.295779513f
#define __DMB() ((void)0)
static uint32_t now;
static uint32_t HAL_GetTick(void) { return now; }
static void DaemonReload(void *instance) { (void)instance; }
static void *vision_daemon_instance;
static Vision_Recv_Data_s vision_recv_data;
static Vision_Fire_Event_s vision_fire_event;
static volatile uint32_t vision_data_seq, vision_frame_id, vision_rx_tick_ms;
'''
cases = r'''
int main(void) {
    Vision_Recv_Data_s initial;
    uint32_t initial_id=UINT32_MAX, initial_tick=UINT32_MAX;
    memset(&initial,0xff,sizeof(initial));
    now=100;
    assert(VisionGetTimedSnapshot(&initial,&initial_id,&initial_tick));
    assert(initial_id==0 && initial_tick==0 && initial.mode==0);
    assert(initial.yaw==0 && initial.yaw_vel==0);
    assert(!VisionGetTimedSnapshot(NULL,&initial_id,&initial_tick));
    assert(!VisionGetSnapshot(NULL,&initial_id));
    uint8_t bytes[29]={0};
    bytes[2]=99; VisionCommitFrame(bytes);
    assert(VisionGetTimedSnapshot(&initial,&initial_id,&initial_tick));
    assert(initial_id==0 && initial_tick==0); // Invalid first packet cannot mark reception.

    float value=0.2f;
    memcpy(bytes+3,&value,sizeof(value)); // Real packed wire layout, radians.
    float speed=0.4f;
    memcpy(bytes+7,&speed,sizeof(speed)); // yaw_vel on wire is rad/s.
    bytes[2]=VISION_RX_MODE_CONTROL;
    now=1234;
    VisionCommitFrame(bytes);
    Vision_Recv_Data_s frame;
    uint32_t id=0,tick=0;
    now=1280;
    assert(VisionGetTimedSnapshot(&frame,&id,&tick));
    assert(id==1 && tick==1234); // Snapshot does not change arrival time.
    assert(fabsf(frame.yaw-0.2f*RAD_2_DEGREE)<0.0001f);
    assert(fabsf(frame.yaw_vel-0.4f*RAD_2_DEGREE)<0.0001f); // Runtime deg/s.
    assert(VisionGetSnapshot(&frame,&id) && id==1); // Old API remains usable.
    assert(!VisionGetTimedSnapshot(NULL,&id,&tick));
    bytes[2]=99; now=1290; VisionCommitFrame(bytes);
    assert(VisionGetTimedSnapshot(&frame,&id,&tick) && id==1 && tick==1234);
    bytes[2]=1; value=NAN; memcpy(bytes+3,&value,sizeof(value));
    now=1300; VisionCommitFrame(bytes);
    assert(VisionGetTimedSnapshot(&frame,&id,&tick) && id==1 && tick==1234);
    value=0.3f; memcpy(bytes+3,&value,sizeof(value));
    now=1310; VisionCommitFrame(bytes);
    assert(VisionGetTimedSnapshot(&frame,&id,&tick) && id==2 && tick==1310);
    assert(VisionGetTimedSnapshot(&frame,NULL,NULL));
    now=UINT32_MAX-9u; value=0.4f; memcpy(bytes+3,&value,sizeof(value));
    VisionCommitFrame(bytes);
    now=10u;
    assert(VisionGetTimedSnapshot(&frame,&id,&tick));
    assert(id==3 && tick==UINT32_MAX-9u && now-tick==20u);
    assert(fabsf(frame.yaw-0.4f*RAD_2_DEGREE)<0.0001f);
    now=11u; value=0.5f; memcpy(bytes+3,&value,sizeof(value));
    VisionCommitFrame(bytes);
    assert(VisionGetTimedSnapshot(&frame,&id,&tick) && id==4 && tick==11u);
    // 接收层锁存1->2->1；连续2不重复，非法帧不重新武装。
    Vision_Fire_Event_s event;
    now=12; bytes[2]=2; VisionCommitFrame(bytes);
    now=13; bytes[2]=1; VisionCommitFrame(bytes);
    assert(VisionGetFireSnapshot(&frame,&id,&tick,&event));
    assert(frame.mode==1 && tick==13 && event.sequence==1 && event.rx_tick_ms==12);
    now=14; bytes[2]=2; VisionCommitFrame(bytes);
    now=15; VisionCommitFrame(bytes);
    assert(VisionGetFireSnapshot(&frame,NULL,NULL,&event) && event.sequence==2 && event.rx_tick_ms==14);
    bytes[2]=1; value=NAN; memcpy(bytes+3,&value,4); now=16; VisionCommitFrame(bytes);
    bytes[2]=99; VisionCommitFrame(bytes);
    bytes[2]=2; value=0.1f; memcpy(bytes+3,&value,4); now=17; VisionCommitFrame(bytes);
    assert(VisionGetFireSnapshot(&frame,NULL,NULL,&event) && event.sequence==2 && event.rx_tick_ms==14);
    bytes[2]=0; now=18; VisionCommitFrame(bytes);
    bytes[2]=2; now=19; VisionCommitFrame(bytes);
    assert(VisionGetFireSnapshot(&frame,NULL,NULL,&event) && event.sequence==3 && event.rx_tick_ms==19);
    assert(!VisionGetFireSnapshot(NULL,NULL,NULL,&event));
    // 事件时基与序号回绕，保留0作为尚无事件。
    vision_fire_event.sequence=UINT32_MAX; bytes[2]=1; VisionCommitFrame(bytes);
    now=UINT32_MAX-9u; bytes[2]=2; VisionCommitFrame(bytes); now=10;
    assert(VisionGetFireSnapshot(&frame,NULL,NULL,&event) && event.sequence==1 && now-event.rx_tick_ms==20u);
    puts("PASS: production timed vision snapshot no-frame state, coherent arrival time, invalid data and tick wrap");
}
'''
counters = "\n".join(re.findall(r"^volatile (?:uint32_t|uint8_t|float) vision_debug_\w+;", source, re.M))
# Types must precede the stub state; standard headers must precede the wire header.
with tempfile.TemporaryDirectory(prefix="vision_timestamp_") as directory:
    cfile = Path(directory) / "test.c"
    exe = Path(directory) / "test.exe"
    cfile.write_text("#include <stdint.h>\n" + header + stubs + counters + functions + cases,
                     encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    str(cfile), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
