"""Exercise the production lower CMD and both arm state machines without hardware.

The UART/CAN boundary is simulated. Mode selection, output gating and stop/rearm
run the actual production function bodies, including the latest default-off history.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOWER = ROOT / "NSE-AI-Roboat"
COMMON = ROOT / "common/board_link"
source = (LOWER / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
definitions = (LOWER / "application/robot_def.h").read_text(encoding="utf-8")
remote = (LOWER / "modules/remote/remote_control.h").read_text(encoding="utf-8")


def function(name):
    return re.search(r"^(?:static )?void " + name + r"\([^\n]*\)\s*\{.*?^\}",
                     source, re.M | re.S).group(0)


enums = "\n".join(re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";",
                            definitions).group(0)
                  for name in ("gimbal_mode_e", "chassis_mode_e"))
constants = "\n".join(line for line in definitions.splitlines()
                      if re.match(r"#define YAW_FOLLOW_(?:REMOTE|MAX_SPEED)", line))
switches = "\n".join(line for line in remote.splitlines()
                     if re.match(r"#define (?:RC_SW_|switch_is_)", line))

stubs = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define TEMP 0
#define NAVIGATION_TEMP 0
#define NAVIGATION_STATUS_OK 1
typedef struct { struct {
    int16_t rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial;
    uint8_t switch_left, switch_right;
} rc; } RC_ctrl_t;
typedef struct {
    chassis_mode_e chassis_mode;
    float vx, vy, wz, follow_wz_feedforward, offset_angle;
    int chassis_speed_buff;
    uint8_t gimbal_yaw_follow_ready;
} Chassis_Ctrl_Cmd_s;
typedef struct {
    gimbal_mode_e gimbal_mode;
    float yaw_speed_cmd, pitch;
    uint8_t chassis_follow_active;
} Gimbal_Ctrl_Cmd_s;
typedef struct {
    uint8_t yaw_follow_ready;
    float yaw_encoder_relative_angle;
} Gimbal_Upload_Data_s;
typedef struct { float vx, vy; } Navigation_Ctrl_s;
typedef struct {
    uint8_t valid, robot_id, output_flags;
    uint16_t heat, heat_limit, cooling, bullet_speed_cms, heat_seq;
} RefereeBoardStatus;
static RC_ctrl_t rc_snapshot[2], *rc_data=rc_snapshot, receiver;
static Navigation_Ctrl_s navigation[1], *navigation_data=navigation;
static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;
static int chassis_fetch_data;
static void *chassis_feed_sub=(void *)1, *gimbal_feed_sub=(void *)2;
static void *chassis_cmd_pub=(void *)3, *gimbal_cmd_pub=(void *)4;
static int hcan1;
// 原测试固定返回1，现增加可注入CAN1故障。
static int lower_bus_ready=1;
static int CANBusReady(void *handle){(void)handle;return lower_bus_ready;}
static BPLowerArm arm;
static BPUpperArm upper_arm;
static BPUpper peer={.boot=22};
static BPLower sent;
static uint32_t tick;
static uint8_t rc_online=1, link_online=1, nav_online=1, nav_status=NAVIGATION_STATUS_OK;
static uint16_t remote_seq;
static uint32_t HAL_GetTick(void) { return tick; }
static void BoardLinkPoll(void) {}
static int BoardLinkUpper(BPUpper *out,uint32_t *age) {
    *out=peer; *age=0; return link_online;
}
static int RemoteControlSnapshot(RC_ctrl_t *out,uint16_t *seq,uint16_t *age) {
    *out=receiver; *seq=++remote_seq; *age=rc_online?0:100; return rc_online;
}
static void RefereeGetBoardStatus(RefereeBoardStatus *out) { memset(out,0,sizeof(*out)); }
static int NavigationUSARTIsOnline(void) { return nav_online; }
static int NavigationUSARTGetStatus(void) { return nav_status; }
static void SubGetMessage(void *sub,void *out) {
    (void)out;
    if(sub==gimbal_feed_sub) {
        gimbal_fetch_data.yaw_follow_ready=1;
        gimbal_fetch_data.yaw_encoder_relative_angle=0;
    }
}
static void PubPushMessage(void *pub,void *message) { (void)pub;(void)message; }
static void BoardLinkSendLower(BPLower *out) {
    sent=*out;sent.boot=11;
    int enabled=BPUpperArmStep(&upper_arm,&sent,link_online,0,1);
    peer.status=BP_U_HEALTHY|BP_U_HOMED;
    if(upper_arm.safe_seen) peer.status|=BP_U_SAFE_SEEN;
    if(enabled) peer.status|=BP_U_ENABLED;
    peer.ack_arm_epoch=upper_arm.epoch;
}
'''

tests = r'''
static void step(void) { tick+=5; RobotCMDTask(); }
static void run(unsigned ms) { for(unsigned i=0;i<ms;i+=5) step(); }
static void near(float a,float b) { assert(fabsf(a-b)<0.001f); }
static void centered(void) {
    receiver.rc.rocker_l_=receiver.rc.rocker_l1=0;
    receiver.rc.rocker_r_=receiver.rc.rocker_r1=receiver.rc.dial=0;
}
int main(void) {
    receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
    run(300);assert(arm.phase==2 && upper_arm.enabled);
    const uint8_t lefts[]={RC_SW_DOWN,RC_SW_MID};
    const uint8_t rights[]={RC_SW_UP,RC_SW_MID,RC_SW_DOWN};
    navigation[0].vx=0.2f;navigation[0].vy=-0.3f;
    // Both working left positions share independent right-switch chassis selection.
    for(unsigned l=0;l<2;l++) for(unsigned r=0;r<3;r++) {
        receiver.rc.switch_left=lefts[l];receiver.rc.switch_right=rights[r];
        receiver.rc.rocker_r_=100;receiver.rc.rocker_r1=-200;
        receiver.rc.rocker_l_=120;step();
        assert(arm.phase==2 && !(sent.flags&BP_ESTOP));
        assert(sent.mode==(l?BP_MODE_VISION:BP_MODE_MANUAL));
        if(r==1) {
            assert(chassis_cmd_send.chassis_mode==CHASSIS_NO_FOLLOW);
            near(chassis_cmd_send.vx,-200);near(chassis_cmd_send.vy,300);
            near(gimbal_cmd_send.yaw_speed_cmd,0);
        } else {
            assert(chassis_cmd_send.chassis_mode==(r==0?CHASSIS_FOLLOW_GIMBAL_YAW:CHASSIS_ROTATE));
            near(chassis_cmd_send.vx,-300);near(chassis_cmd_send.vy,150);
            near(gimbal_cmd_send.yaw_speed_cmd,l?0:120);
        }
    }
    // Positive dial no longer acts as an artificial whole-robot stop.
    receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
    receiver.rc.dial=660;step();
    assert(arm.phase==2 && upper_arm.enabled && !(sent.flags&BP_ESTOP));
    // A missing navigation stream zeros navigation targets while the upper mode remains selected.
    receiver.rc.switch_left=RC_SW_MID;receiver.rc.switch_right=RC_SW_MID;
    nav_online=0;step();near(chassis_cmd_send.vx,0);near(chassis_cmd_send.vy,0);
    assert(sent.mode==BP_MODE_VISION && arm.phase==2);nav_online=1;
    // Repeated physical left-up stops and rearming must work, without rebooting either board.
    for(unsigned i=0;i<3;i++) {
        uint16_t previous_epoch=arm.epoch;
        receiver.rc.switch_left=RC_SW_UP;receiver.rc.switch_right=rights[i];step();
        assert(arm.phase==0 && !upper_arm.enabled && (sent.flags&BP_ESTOP));
        assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
        assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
        receiver.rc.switch_left=i==1?RC_SW_MID:RC_SW_DOWN;
        centered();receiver.rc.rocker_r_=100;run(300);assert(arm.phase==0);
        centered();receiver.rc.dial=101;run(300);assert(arm.phase==0);
        centered();run(300);
        assert(arm.phase==2 && upper_arm.enabled && BPSequenceNew(arm.epoch,previous_epoch));
        assert(!(sent.flags&BP_ESTOP));
    }
    // Removing the dial stop must not remove remote-loss or link-loss output gates.
    rc_online=0;step();assert(arm.phase==0 && chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
    rc_online=1;centered();run(300);assert(arm.phase==0);
    receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
    assert(arm.phase==2);
    link_online=0;step();assert(arm.phase==0 && gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
    link_online=1;run(300);assert(arm.phase==0);
    receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
    assert(arm.phase==2 && upper_arm.enabled);
    // CAN1 failure revokes both-board authorization; recovery requires deliberate rearm.
    lower_bus_ready=0;step();
    assert((sent.flags&BP_LOWER_FAULT) && arm.phase==0 && !upper_arm.enabled);
    assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
    lower_bus_ready=1;run(300);assert(arm.phase==0);
    receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
    assert(arm.phase==2 && upper_arm.enabled);
    puts("PASS: production lower CMD right-switch mapping, left-up stop/rearm, positive dial and loss gates");
}
'''

parts = ['#include "board_protocol.h"', '#include "nse_board_config.h"', '#include "stability_control.h"', 'NSEHealthSnapshot nse_health;',
         enums, constants, switches, stubs]
parts += [function(name) for name in ("CalcOffsetAngle", "RemoteControlSet",
                                    "NavigationControlSet", "ControlSourceIdleSet", "RobotCMDTask")]
parts.append(tests)
with tempfile.TemporaryDirectory(prefix="nse_lower_cmd_") as directory:
    cfile = Path(directory) / "lower_cmd.c"
    exe = Path(directory) / "lower_cmd.exe"
    cfile.write_text("\n".join(parts), encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(COMMON), str(cfile), str(COMMON / "board_protocol.c"),
                    "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)

# 历史实现：e563b96；稳定性优化前版本，仅作对照，当前实现见上方。
# 旧版 | """Exercise the production lower CMD and both arm state machines without hardware.
# 旧版 |
# 旧版 | The UART/CAN boundary is simulated. Mode selection, output gating and stop/rearm
# 旧版 | run the actual production function bodies, including the latest default-off history.
# 旧版 | """
# 旧版 | from pathlib import Path
# 旧版 | import re
# 旧版 | import subprocess
# 旧版 | import tempfile
# 旧版 |
# 旧版 | ROOT = Path(__file__).resolve().parents[2]
# 旧版 | LOWER = ROOT / "NSE-AI-Roboat"
# 旧版 | COMMON = ROOT / "common/board_link"
# 旧版 | source = (LOWER / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# 旧版 | definitions = (LOWER / "application/robot_def.h").read_text(encoding="utf-8")
# 旧版 | remote = (LOWER / "modules/remote/remote_control.h").read_text(encoding="utf-8")
# 旧版 |
# 旧版 |
# 旧版 | def function(name):
# 旧版 |     return re.search(r"^(?:static )?void " + name + r"\([^\n]*\)\s*\{.*?^\}",
# 旧版 |                      source, re.M | re.S).group(0)
# 旧版 |
# 旧版 |
# 旧版 | enums = "\n".join(re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";",
# 旧版 |                             definitions).group(0)
# 旧版 |                   for name in ("gimbal_mode_e", "chassis_mode_e"))
# 旧版 | constants = "\n".join(line for line in definitions.splitlines()
# 旧版 |                       if re.match(r"#define YAW_FOLLOW_(?:REMOTE|MAX_SPEED)", line))
# 旧版 | switches = "\n".join(line for line in remote.splitlines()
# 旧版 |                      if re.match(r"#define (?:RC_SW_|switch_is_)", line))
# 旧版 |
# 旧版 | stubs = r'''
# 旧版 | #include <assert.h>
# 旧版 | #include <math.h>
# 旧版 | #include <stdio.h>
# 旧版 | #include <stdlib.h>
# 旧版 | #include <string.h>
# 旧版 | #define TEMP 0
# 旧版 | #define NAVIGATION_TEMP 0
# 旧版 | #define NAVIGATION_STATUS_OK 1
# 旧版 | typedef struct { struct {
# 旧版 |     int16_t rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial;
# 旧版 |     uint8_t switch_left, switch_right;
# 旧版 | } rc; } RC_ctrl_t;
# 旧版 | typedef struct {
# 旧版 |     chassis_mode_e chassis_mode;
# 旧版 |     float vx, vy, wz, follow_wz_feedforward, offset_angle;
# 旧版 |     int chassis_speed_buff;
# 旧版 |     uint8_t gimbal_yaw_follow_ready;
# 旧版 | } Chassis_Ctrl_Cmd_s;
# 旧版 | typedef struct {
# 旧版 |     gimbal_mode_e gimbal_mode;
# 旧版 |     float yaw_speed_cmd, pitch;
# 旧版 |     uint8_t chassis_follow_active;
# 旧版 | } Gimbal_Ctrl_Cmd_s;
# 旧版 | typedef struct {
# 旧版 |     uint8_t yaw_follow_ready;
# 旧版 |     float yaw_encoder_relative_angle;
# 旧版 | } Gimbal_Upload_Data_s;
# 旧版 | typedef struct { float vx, vy; } Navigation_Ctrl_s;
# 旧版 | typedef struct {
# 旧版 |     uint8_t valid, robot_id, output_flags;
# 旧版 |     uint16_t heat, heat_limit, cooling, bullet_speed_cms, heat_seq;
# 旧版 | } RefereeBoardStatus;
# 旧版 | static RC_ctrl_t rc_snapshot[2], *rc_data=rc_snapshot, receiver;
# 旧版 | static Navigation_Ctrl_s navigation[1], *navigation_data=navigation;
# 旧版 | static Chassis_Ctrl_Cmd_s chassis_cmd_send;
# 旧版 | static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
# 旧版 | static Gimbal_Upload_Data_s gimbal_fetch_data;
# 旧版 | static int chassis_fetch_data;
# 旧版 | static void *chassis_feed_sub=(void *)1, *gimbal_feed_sub=(void *)2;
# 旧版 | static void *chassis_cmd_pub=(void *)3, *gimbal_cmd_pub=(void *)4;
# 旧版 | static BPLowerArm arm;
# 旧版 | static BPUpperArm upper_arm;
# 旧版 | static BPUpper peer={.boot=22};
# 旧版 | static BPLower sent;
# 旧版 | static uint32_t tick;
# 旧版 | static uint8_t rc_online=1, link_online=1, nav_online=1, nav_status=NAVIGATION_STATUS_OK;
# 旧版 | static uint16_t remote_seq;
# 旧版 | static uint32_t HAL_GetTick(void) { return tick; }
# 旧版 | static void BoardLinkPoll(void) {}
# 旧版 | static int BoardLinkUpper(BPUpper *out,uint32_t *age) {
# 旧版 |     *out=peer; *age=0; return link_online;
# 旧版 | }
# 旧版 | static int RemoteControlSnapshot(RC_ctrl_t *out,uint16_t *seq,uint16_t *age) {
# 旧版 |     *out=receiver; *seq=++remote_seq; *age=rc_online?0:100; return rc_online;
# 旧版 | }
# 旧版 | static void RefereeGetBoardStatus(RefereeBoardStatus *out) { memset(out,0,sizeof(*out)); }
# 旧版 | static int NavigationUSARTIsOnline(void) { return nav_online; }
# 旧版 | static int NavigationUSARTGetStatus(void) { return nav_status; }
# 旧版 | static void SubGetMessage(void *sub,void *out) {
# 旧版 |     (void)out;
# 旧版 |     if(sub==gimbal_feed_sub) {
# 旧版 |         gimbal_fetch_data.yaw_follow_ready=1;
# 旧版 |         gimbal_fetch_data.yaw_encoder_relative_angle=0;
# 旧版 |     }
# 旧版 | }
# 旧版 | static void PubPushMessage(void *pub,void *message) { (void)pub;(void)message; }
# 旧版 | static void BoardLinkSendLower(BPLower *out) {
# 旧版 |     sent=*out;sent.boot=11;
# 旧版 |     int enabled=BPUpperArmStep(&upper_arm,&sent,link_online,0,1);
# 旧版 |     peer.status=BP_U_HEALTHY|BP_U_HOMED;
# 旧版 |     if(upper_arm.safe_seen) peer.status|=BP_U_SAFE_SEEN;
# 旧版 |     if(enabled) peer.status|=BP_U_ENABLED;
# 旧版 |     peer.ack_arm_epoch=upper_arm.epoch;
# 旧版 | }
# 旧版 | '''
# 旧版 |
# 旧版 | tests = r'''
# 旧版 | static void step(void) { tick+=5; RobotCMDTask(); }
# 旧版 | static void run(unsigned ms) { for(unsigned i=0;i<ms;i+=5) step(); }
# 旧版 | static void near(float a,float b) { assert(fabsf(a-b)<0.001f); }
# 旧版 | static void centered(void) {
# 旧版 |     receiver.rc.rocker_l_=receiver.rc.rocker_l1=0;
# 旧版 |     receiver.rc.rocker_r_=receiver.rc.rocker_r1=receiver.rc.dial=0;
# 旧版 | }
# 旧版 | int main(void) {
# 旧版 |     receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
# 旧版 |     run(300);assert(arm.phase==2 && upper_arm.enabled);
# 旧版 |     const uint8_t lefts[]={RC_SW_DOWN,RC_SW_MID};
# 旧版 |     const uint8_t rights[]={RC_SW_UP,RC_SW_MID,RC_SW_DOWN};
# 旧版 |     navigation[0].vx=0.2f;navigation[0].vy=-0.3f;
# 旧版 |     // Both working left positions share independent right-switch chassis selection.
# 旧版 |     for(unsigned l=0;l<2;l++) for(unsigned r=0;r<3;r++) {
# 旧版 |         receiver.rc.switch_left=lefts[l];receiver.rc.switch_right=rights[r];
# 旧版 |         receiver.rc.rocker_r_=100;receiver.rc.rocker_r1=-200;
# 旧版 |         receiver.rc.rocker_l_=120;step();
# 旧版 |         assert(arm.phase==2 && !(sent.flags&BP_ESTOP));
# 旧版 |         assert(sent.mode==(l?BP_MODE_VISION:BP_MODE_MANUAL));
# 旧版 |         if(r==1) {
# 旧版 |             assert(chassis_cmd_send.chassis_mode==CHASSIS_NO_FOLLOW);
# 旧版 |             near(chassis_cmd_send.vx,-200);near(chassis_cmd_send.vy,300);
# 旧版 |             near(gimbal_cmd_send.yaw_speed_cmd,0);
# 旧版 |         } else {
# 旧版 |             assert(chassis_cmd_send.chassis_mode==(r==0?CHASSIS_FOLLOW_GIMBAL_YAW:CHASSIS_ROTATE));
# 旧版 |             near(chassis_cmd_send.vx,-300);near(chassis_cmd_send.vy,150);
# 旧版 |             near(gimbal_cmd_send.yaw_speed_cmd,l?0:120);
# 旧版 |         }
# 旧版 |     }
# 旧版 |     // Positive dial no longer acts as an artificial whole-robot stop.
# 旧版 |     receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
# 旧版 |     receiver.rc.dial=660;step();
# 旧版 |     assert(arm.phase==2 && upper_arm.enabled && !(sent.flags&BP_ESTOP));
# 旧版 |     // A missing navigation stream zeros navigation targets while the upper mode remains selected.
# 旧版 |     receiver.rc.switch_left=RC_SW_MID;receiver.rc.switch_right=RC_SW_MID;
# 旧版 |     nav_online=0;step();near(chassis_cmd_send.vx,0);near(chassis_cmd_send.vy,0);
# 旧版 |     assert(sent.mode==BP_MODE_VISION && arm.phase==2);nav_online=1;
# 旧版 |     // Repeated physical left-up stops and rearming must work, without rebooting either board.
# 旧版 |     for(unsigned i=0;i<3;i++) {
# 旧版 |         uint16_t previous_epoch=arm.epoch;
# 旧版 |         receiver.rc.switch_left=RC_SW_UP;receiver.rc.switch_right=rights[i];step();
# 旧版 |         assert(arm.phase==0 && !upper_arm.enabled && (sent.flags&BP_ESTOP));
# 旧版 |         assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
# 旧版 |         assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
# 旧版 |         receiver.rc.switch_left=i==1?RC_SW_MID:RC_SW_DOWN;
# 旧版 |         centered();receiver.rc.rocker_r_=100;run(300);assert(arm.phase==0);
# 旧版 |         centered();receiver.rc.dial=101;run(300);assert(arm.phase==0);
# 旧版 |         centered();run(300);
# 旧版 |         assert(arm.phase==2 && upper_arm.enabled && BPSequenceNew(arm.epoch,previous_epoch));
# 旧版 |         assert(!(sent.flags&BP_ESTOP));
# 旧版 |     }
# 旧版 |     // Removing the dial stop must not remove remote-loss or link-loss output gates.
# 旧版 |     rc_online=0;step();assert(arm.phase==0 && chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
# 旧版 |     rc_online=1;centered();run(300);assert(arm.phase==0);
# 旧版 |     receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
# 旧版 |     assert(arm.phase==2);
# 旧版 |     link_online=0;step();assert(arm.phase==0 && gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
# 旧版 |     link_online=1;run(300);assert(arm.phase==0);
# 旧版 |     receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
# 旧版 |     assert(arm.phase==2 && upper_arm.enabled);
# 旧版 |     puts("PASS: production lower CMD right-switch mapping, left-up stop/rearm, positive dial and loss gates");
# 旧版 | }
# 旧版 | '''
# 旧版 |
# 旧版 | parts = ['#include "board_protocol.h"', '#include "nse_board_config.h"',
# 旧版 |          enums, constants, switches, stubs]
# 旧版 | parts += [function(name) for name in ("CalcOffsetAngle", "RemoteControlSet",
# 旧版 |                                     "NavigationControlSet", "ControlSourceIdleSet", "RobotCMDTask")]
# 旧版 | parts.append(tests)
# 旧版 | with tempfile.TemporaryDirectory(prefix="nse_lower_cmd_") as directory:
# 旧版 |     cfile = Path(directory) / "lower_cmd.c"
# 旧版 |     exe = Path(directory) / "lower_cmd.exe"
# 旧版 |     cfile.write_text("\n".join(parts), encoding="utf-8")
# 旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
# 旧版 |                     "-I" + str(COMMON), str(cfile), str(COMMON / "board_protocol.c"),
# 旧版 |                     "-lm", "-o", str(exe)], check=True)
# 旧版 |     subprocess.run([str(exe)], check=True)
