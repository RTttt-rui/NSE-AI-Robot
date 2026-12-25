"""Exercise independent lower control and the production interboard arm state machines.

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
# 保留 bb4dc53 的 #if 0 对照时，只提取当前 #else 生效定义，避免重定义。
definitions = re.sub(r"#if 0 /\* bb4dc53 \*/.*?#else(.*?)#endif", r"\1",
                     definitions, flags=re.S)
remote = (LOWER / "modules/remote/remote_control.h").read_text(encoding="utf-8")


def function(name):
    return re.search(r"^(?:static )?void " + name + r"\([^\n]*\)\s*\{.*?^\}",
                     source, re.M | re.S).group(0)


enums = "\n".join(re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";",
                            definitions).group(0)
                  for name in ("gimbal_mode_e", "chassis_mode_e"))
constants = "\n".join(line for line in definitions.split("/* =============================================================================")[0].splitlines()
                      if re.match(r"#define YAW_(?:FOLLOW_(?:REMOTE|MAX_SPEED)|VISION_)", line))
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
    float gimbal_wz_deg_s;
} Chassis_Ctrl_Cmd_s;
typedef struct {
    gimbal_mode_e gimbal_mode;
    float yaw_speed_cmd, pitch;
    uint8_t chassis_follow_active;
    uint32_t reset_id;
    uint8_t reset_phase;
    float vision_yaw_speed_rad_s;
    uint8_t vision_yaw_assist_active;
} Gimbal_Ctrl_Cmd_s;
typedef struct {
    struct { float Gyro[3]; } gimbal_imu_data;
    uint8_t yaw_follow_ready;
    float yaw_encoder_relative_angle;
    float yaw_speed_rad_s;
    uint8_t yaw_feedback_online;
    uint32_t rezero_home_id;
    uint8_t rezero_fault;
} Gimbal_Upload_Data_s;
/* 来源f48c3da旧mock仅有float vx, vy；当前补上线上第三个角速度字段。 */
typedef struct { float vx, vy, vz; } Navigation_Ctrl_s;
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
static ChassisJScopeCommand_s observed_command;
void ChassisJScopeUpdateCommand(const ChassisJScopeCommand_s *command) { observed_command=*command; }
static void *chassis_feed_sub=(void *)1, *gimbal_feed_sub=(void *)2;
static void *chassis_cmd_pub=(void *)3, *gimbal_cmd_pub=(void *)4;
static int hcan1;
// 原测试固定返回1，现增加可注入CAN1故障。
static int lower_bus_ready=1;
static int CANBusReady(void *handle){(void)handle;return lower_bus_ready;}
static BPLowerArm arm;
static BPLocalArm local_arm;
static BPUpperArm upper_arm;
static NSERezeroLower rezero;
static BPUpper peer={.boot=22};
static BPLower sent;
static uint32_t tick;
static uint8_t rc_online=1, link_online=1, nav_online=1, nav_status=NAVIGATION_STATUS_OK;
static uint8_t local_homed=1, upper_homed=1, upper_motors_online=1;
static uint8_t upper_vision_target;
static uint16_t upper_fault;
static RefereeBoardStatus referee={.valid=BP_REF_STATE|BP_REF_HEAT,.heat_limit=100};
static uint16_t remote_seq;
static uint32_t HAL_GetTick(void) { return tick; }
static void BoardLinkPoll(void) {}
static int BoardLinkUpper(BPUpper *out,uint32_t *age) {
    *age=link_online?0:BP_LINK_TIMEOUT_MS;
    if(link_online)*out=peer;
    return link_online;
}
static int RemoteControlSnapshot(RC_ctrl_t *out,uint16_t *seq,uint16_t *age) {
    *out=receiver; *seq=++remote_seq; *age=rc_online?0:100; return rc_online;
}
static void RefereeGetBoardStatus(RefereeBoardStatus *out) { *out=referee; }
/* d8132b8旧mock分开取状态；当前原子命令接口只用有效期授权。 */
static int NavigationUSARTGetCommand(Navigation_Ctrl_s *out) {
    *out=navigation_data[0];(void)nav_status;return nav_online;
}
/* 假裁判自身时序由test_navigation_referee覆盖；此处捕获真实CMD每周期传入的档位和时钟。 */
static uint8_t fake_requested;
static uint32_t fake_requested_at;
static void NavigationSetRefereeSimulationActive(uint8_t active,uint32_t now_ms) {
    fake_requested=active;fake_requested_at=now_ms;
}
static void SubGetMessage(void *sub,void *out) {
    (void)out;
    if(sub==gimbal_feed_sub) {
        gimbal_fetch_data.yaw_follow_ready=local_homed;
        gimbal_fetch_data.yaw_encoder_relative_angle=0;
    }
}
static void PubPushMessage(void *pub,void *message) { (void)pub;(void)message; }
static void BoardLinkSendLower(BPLower *out) {
    sent=*out;sent.boot=11;
    int enabled=BPUpperArmStep(&upper_arm,&sent,link_online,0,
                              upper_motors_online&&!(upper_fault&BP_FAULT_CRITICAL_MASK));
    peer.status=(upper_motors_online?BP_U_HEALTHY:0u)|(upper_homed?BP_U_HOMED:0u);
    peer.fault=upper_fault;
    if(upper_arm.safe_seen) peer.status|=BP_U_SAFE_SEEN;
    if(enabled) peer.status|=BP_U_ENABLED;
    if(upper_vision_target) peer.status|=BP_U_VISION_TARGET;
    peer.ack_arm_epoch=upper_arm.epoch;
}
typedef enum { INS_REZERO_IDLE=0, INS_REZERO_SAMPLING, INS_REZERO_PREPARED, INS_REZERO_DONE, INS_REZERO_FAILED } INSRezeroState;
static int INS_IsValid(void) { return 1; }
static int INSRezeroTakeFailure(uint32_t id) { (void)id; return 0; }
static INSRezeroState INSRezeroGetState(uint32_t id) { (void)id; return INS_REZERO_IDLE; }
static void INSRezeroRequest(uint32_t id) { (void)id; }
static void INSRezeroCommit(uint32_t id) { (void)id; }
static void INSRezeroCancel(uint32_t id) { (void)id; }
'''

tests = r'''
/* 来源40b55f6旧驱动仅调用CMD，现停用；当前step在下方补充模拟触发接线断言。
 * static void step(void) { tick+=5; RobotCMDTask(); }
 */
static void step(void) {
    tick+=5; RobotCMDTask();
    /* 现有全组合/停止/失联/导航断流用例每一步都检查新入口，不改变原运动断言。 */
    assert(fake_requested==(rc_online && receiver.rc.switch_right==RC_SW_MID &&
           (receiver.rc.switch_left==RC_SW_DOWN || receiver.rc.switch_left==RC_SW_MID)));
    assert(fake_requested_at==tick);
}
static void run(unsigned ms) { for(unsigned i=0;i<ms;i+=5) step(); }
static void near(float a,float b) { assert(fabsf(a-b)<0.001f); }
static void centered(void) {
    receiver.rc.rocker_l_=receiver.rc.rocker_l1=0;
    receiver.rc.rocker_r_=receiver.rc.rocker_r1=receiver.rc.dial=0;
}
static void driving(void) {
    receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
    receiver.rc.rocker_l_=120;receiver.rc.rocker_l1=0;
    receiver.rc.rocker_r_=100;receiver.rc.rocker_r1=-200;receiver.rc.dial=0;
}
static void assert_local_driving(void) {
    assert(local_arm.enabled && nse_health.enabled);
    assert(!(nse_health.inhibit&(NSE_INHIBIT_LINK|NSE_INHIBIT_HOME|NSE_INHIBIT_AUTH)));
    assert(chassis_cmd_send.chassis_mode==CHASSIS_FOLLOW_GIMBAL_YAW);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE);
    near(chassis_cmd_send.vx,-300);near(chassis_cmd_send.vy,150);
    near(gimbal_cmd_send.yaw_speed_cmd,120);
}
static void assert_stopped(void) {
    assert(!local_arm.enabled && !nse_health.enabled);
    assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
    near(chassis_cmd_send.vx,0);near(chassis_cmd_send.vy,0);near(chassis_cmd_send.wz,0);
    near(gimbal_cmd_send.yaw_speed_cmd,0);
    assert(!(sent.flags&(BP_ENABLE|BP_FIRE_PERMIT)));
}
static void rearm(void) {
    uint16_t previous_epoch=arm.epoch;
    receiver.rc.switch_left=RC_SW_UP;step();assert_stopped();
    receiver.rc.switch_left=RC_SW_DOWN;centered();run(300);
    assert(local_arm.enabled && arm.phase==2 && upper_arm.enabled);
    assert(BPSequenceNew(arm.epoch,previous_epoch));
}
int main(void) {
    receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
    // The lower board can cold-start without the upper board, with the same neutral delay.
    link_online=0;
    run(200);assert(!local_arm.enabled);
    run(100);assert(local_arm.enabled && nse_health.enabled && arm.phase==0);
    assert(!(sent.flags&(BP_ENABLE|BP_FIRE_PERMIT)));
    assert(!(nse_health.inhibit&(NSE_INHIBIT_LINK|NSE_INHIBIT_HOME|NSE_INHIBIT_AUTH)));
    driving();step();assert_local_driving();
    // Its own large Yaw readiness still gates the four wheels while allowing local homing.
    local_homed=0;step();assert(local_arm.enabled);
    assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE);
    assert(nse_health.inhibit&NSE_INHIBIT_GIMBAL);
    assert(!(sent.flags&BP_FIRE_PERMIT));
    local_homed=1;step();assert_local_driving();
    // An upper board appearing later cannot arm from a deflected stick.
    link_online=1;run(300);assert_local_driving();
    assert(arm.phase==0 && !upper_arm.enabled);
    centered();run(300);
    assert(local_arm.enabled && arm.phase==2 && upper_arm.enabled);
    assert(sent.flags&BP_FIRE_PERMIT);
    const uint8_t lefts[]={RC_SW_DOWN,RC_SW_MID};
    const uint8_t rights[]={RC_SW_UP,RC_SW_MID,RC_SW_DOWN};
    navigation[0].vx=0.2f;navigation[0].vy=-0.3f;
    // Both working left positions share independent right-switch chassis selection.
    for(unsigned l=0;l<2;l++) for(unsigned r=0;r<3;r++) {
        navigation[0].vz=l?-1.0f:1.0f;
        receiver.rc.switch_left=lefts[l];receiver.rc.switch_right=rights[r];
        receiver.rc.rocker_r_=100;receiver.rc.rocker_r1=-200;
        receiver.rc.rocker_l_=120;step();
        assert(local_arm.enabled && arm.phase==2 && !(sent.flags&BP_ESTOP));
        assert(sent.mode==(l?BP_MODE_VISION:BP_MODE_MANUAL));
        if(r==1) {
            assert(chassis_cmd_send.chassis_mode==CHASSIS_NO_FOLLOW);
            assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE && gimbal_cmd_send.chassis_follow_active);
            near(chassis_cmd_send.vx,-200);near(chassis_cmd_send.vy,300);
            near(chassis_cmd_send.wz,l?-57.2957795f:57.2957795f);
            near(chassis_cmd_send.follow_wz_feedforward,0);
            near(gimbal_cmd_send.yaw_speed_cmd,0);
        } else {
            assert(chassis_cmd_send.chassis_mode==(r==0?CHASSIS_FOLLOW_GIMBAL_YAW:CHASSIS_ROTATE));
            near(chassis_cmd_send.vx,-300);near(chassis_cmd_send.vy,150);
            near(gimbal_cmd_send.yaw_speed_cmd,l?0:120);
            near(chassis_cmd_send.wz,0); // 切出导航不能留下上一帧旋转量。
        }
    }
    receiver.rc.switch_right=RC_SW_MID;navigation[0].vz=0;step();near(chassis_cmd_send.wz,0);
    navigation[0].vz=1;step();near(chassis_cmd_send.wz,57.2957795f);
    local_homed=0;step();assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
    local_homed=1;
    // Positive dial no longer acts as an artificial whole-robot stop.
    receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
    receiver.rc.dial=660;step();
    assert(local_arm.enabled && arm.phase==2 && upper_arm.enabled && !(sent.flags&BP_ESTOP));
    // A missing navigation stream zeros navigation targets while the upper mode remains selected.
    receiver.rc.switch_left=RC_SW_MID;receiver.rc.switch_right=RC_SW_MID;
    nav_online=0;step();near(chassis_cmd_send.vx,0);near(chassis_cmd_send.vy,0);
    near(chassis_cmd_send.wz,0);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE && gimbal_cmd_send.chassis_follow_active);
    assert(sent.mode==BP_MODE_VISION && local_arm.enabled && arm.phase==2);nav_online=1;
    assert(observed_command.navigation_selected && observed_command.remote_online && observed_command.local_enabled);
    near(observed_command.vx_mm_s,0);near(observed_command.vy_mm_s,0);
    nav_status=4;step();near(chassis_cmd_send.vx,-200);near(chassis_cmd_send.vy,300);
    nav_status=NAVIGATION_STATUS_OK;
    // Repeated physical left-up stops and rearming must work, without rebooting either board.
    for(unsigned i=0;i<3;i++) {
        uint16_t previous_epoch=arm.epoch;
        receiver.rc.switch_left=RC_SW_UP;receiver.rc.switch_right=rights[i];step();
        assert(arm.phase==0 && !upper_arm.enabled && (sent.flags&BP_ESTOP));assert_stopped();
        receiver.rc.switch_left=i==1?RC_SW_MID:RC_SW_DOWN;
        centered();receiver.rc.rocker_r_=100;run(300);assert_stopped();
        centered();receiver.rc.dial=101;run(300);assert_stopped();
        centered();run(300);
        assert(local_arm.enabled && arm.phase==2 && upper_arm.enabled && BPSequenceNew(arm.epoch,previous_epoch));
        assert(!(sent.flags&BP_ESTOP));
    }
    // Upper homing only inhibits firing; the lower board keeps following real local inputs.
    driving();upper_homed=0;run(10);assert_local_driving();
    assert(arm.phase==2 && !(sent.flags&BP_FIRE_PERMIT));
    upper_homed=1;run(10);assert(sent.flags&BP_FIRE_PERMIT);
    // Upper critical feedback faults revoke upper authorization, with no lower interruption.
    upper_fault=BP_FAULT_GIMBAL;upper_motors_online=0;run(10);assert_local_driving();
    assert(arm.phase==0 && !upper_arm.enabled && !(sent.flags&(BP_ENABLE|BP_FIRE_PERMIT)));
    upper_fault=0;upper_motors_online=1;run(300);assert_local_driving();
    centered();run(300);assert(local_arm.enabled && arm.phase==0 && !upper_arm.enabled);
    rearm();
    // A runtime link loss keeps lower motion, but upper recovery needs a deliberate new epoch.
    driving();link_online=0;step();assert_local_driving();
    assert(arm.phase==0 && !upper_arm.enabled && !(sent.flags&(BP_ENABLE|BP_FIRE_PERMIT)));
    run(300);assert_local_driving();
    link_online=1;run(300);assert_local_driving();
    centered();run(300);assert(local_arm.enabled && arm.phase==0 && !upper_arm.enabled);
    assert(!(sent.flags&(BP_ENABLE|BP_FIRE_PERMIT)));
    rearm();
    // An upper reboot changes its boot nonce but cannot stop the lower or inherit authorization.
    driving();peer.boot++;memset(&upper_arm,0,sizeof(upper_arm));step();assert_local_driving();
    assert(arm.phase==0 && !upper_arm.enabled && !(sent.flags&(BP_ENABLE|BP_FIRE_PERMIT)));
    run(300);assert_local_driving();centered();run(300);
    assert(local_arm.enabled && arm.phase==0 && !upper_arm.enabled);rearm();
    // Remote loss still immediately stops both boards and cannot auto-resume after recovery.
    driving();rc_online=0;step();assert_stopped();assert(!upper_arm.enabled);
    rc_online=1;centered();run(300);assert_stopped();rearm();
    // CAN1 is a local critical fault; recovery still requires explicit stopping and neutral.
    driving();lower_bus_ready=0;step();assert_stopped();
    assert((sent.flags&BP_LOWER_FAULT) && arm.phase==0 && !upper_arm.enabled);
    lower_bus_ready=1;centered();run(300);assert_stopped();rearm();
    // Local neutral/STOP rearming also remains usable when the upper board is absent.
    link_online=0;driving();step();assert_local_driving();
    rc_online=0;step();assert_stopped();rc_online=1;centered();run(300);assert_stopped();
    receiver.rc.switch_left=RC_SW_UP;step();assert_stopped();
    receiver.rc.switch_left=RC_SW_DOWN;run(200);assert_stopped();run(100);
    driving();step();assert_local_driving();
    assert(arm.phase==0 && !(sent.flags&(BP_ENABLE|BP_FIRE_PERMIT)));
    /* 新增：左中自瞄与上板健康/归中/使能时，右拨杆三档均激活大Yaw协同且不覆盖手动恢复。
     * big_yaw_vision_assist.py负责真实GimbalTask执行；本文件验证CMD协同状态机边界。 */
    link_online=1;rearm();
    receiver.rc.switch_left=RC_SW_MID;receiver.rc.switch_right=RC_SW_UP;
    upper_vision_target=1;peer.mode=BP_MODE_VISION;peer.small_yaw_cdeg=3000;
    run(20);
    assert(local_arm.enabled && arm.phase==2 && upper_arm.enabled);
    for(unsigned r=0;r<3;r++) {
        receiver.rc.switch_left=RC_SW_MID;receiver.rc.switch_right=rights[r];centered();
        step();
        assert(gimbal_cmd_send.gimbal_mode==GIMBAL_GYRO_MODE);
        assert(gimbal_cmd_send.chassis_follow_active==0);
        assert(gimbal_cmd_send.vision_yaw_assist_active==YAW_VISION_ASSIST_FOLLOW);
        assert(gimbal_cmd_send.vision_yaw_speed_rad_s>0.40f &&
               gimbal_cmd_send.vision_yaw_speed_rad_s<=0.90f);
    }
    // 切回左下手动立即撤销协同，并恢复右上随动原行为。
    receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;centered();step();
    assert(gimbal_cmd_send.vision_yaw_assist_active==YAW_VISION_ASSIST_OFF);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s,0);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE &&
           gimbal_cmd_send.chassis_follow_active==1);
    receiver.rc.switch_left=RC_SW_MID;receiver.rc.switch_right=RC_SW_UP;centered();step();
    assert(gimbal_cmd_send.vision_yaw_assist_active==YAW_VISION_ASSIST_FOLLOW);
    // 大Yaw自身IMU世界角速度逐帧换算为deg/s写入底盘命令，供小陀螺扣除。
    gimbal_fetch_data.gimbal_imu_data.Gyro[2]=1.5f;step();
    near(chassis_cmd_send.gimbal_wz_deg_s,1.5f*57.2957795f);
    gimbal_fetch_data.gimbal_imu_data.Gyro[2]=-2.0f;step();
    near(chassis_cmd_send.gimbal_wz_deg_s,-2.0f*57.2957795f);
    gimbal_fetch_data.gimbal_imu_data.Gyro[2]=NAN;step();
    near(chassis_cmd_send.gimbal_wz_deg_s,0.0f);
    gimbal_fetch_data.gimbal_imu_data.Gyro[2]=0.0f;step();
    // 上板未归中立即撤销协同；恢复归中后重新激活。
    upper_homed=0;peer.status&=~BP_U_HOMED;step();
    assert(gimbal_cmd_send.vision_yaw_assist_active==YAW_VISION_ASSIST_OFF);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE &&
           gimbal_cmd_send.chassis_follow_active==1);
    upper_homed=1;run(10);
    assert(gimbal_cmd_send.vision_yaw_assist_active==YAW_VISION_ASSIST_FOLLOW);
    // 上板断链立即撤销协同并恢复右上随动行为。
    link_online=0;step();
    assert(gimbal_cmd_send.vision_yaw_assist_active==YAW_VISION_ASSIST_OFF);
    near(gimbal_cmd_send.vision_yaw_speed_rad_s,0);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_FREE_MODE &&
           gimbal_cmd_send.chassis_follow_active==1);
    puts("PASS: production lower independent startup/control, upper loss/fault/reboot isolation, "
         "local stop/RC/CAN1/homing gates and deliberate upper rearm");
}
'''

parts = ['#include "board_protocol.h"', '#include "nse_board_config.h"', '#include "stability_control.h"', '#include "chassis_kinematics.h"', '#include "chassis_jscope.h"', 'NSEHealthSnapshot nse_health;',
         enums, constants, switches, stubs]
parts += [function(name) for name in ("CalcOffsetAngle", "RemoteControlSet",
                                    "NavigationControlSet", "ControlSourceIdleSet",
                                    "BigYawVisionAssistUpdate", "RobotCMDTask")]
parts.append(tests)
with tempfile.TemporaryDirectory(prefix="nse_lower_cmd_") as directory:
    cfile = Path(directory) / "lower_cmd.c"
    exe = Path(directory) / "lower_cmd.exe"
    cfile.write_text("\n".join(parts), encoding="utf-8")
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(COMMON), "-I" + str(LOWER / "application/chassis"),
                    "-I" + str(LOWER / "bsp/jscope"),
                    str(cfile), str(COMMON / "board_protocol.c"),
                    str(LOWER / "application/chassis/chassis_kinematics.c"),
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

# 来源eafd2b0：下板依赖上板授权的旧测试；现停用，当前独立本地授权回归见文件上方。
# eafd2b0旧版 | """Exercise the production lower CMD and both arm state machines without hardware.
# eafd2b0旧版 |
# eafd2b0旧版 | The UART/CAN boundary is simulated. Mode selection, output gating and stop/rearm
# eafd2b0旧版 | run the actual production function bodies, including the latest default-off history.
# eafd2b0旧版 | """
# eafd2b0旧版 | from pathlib import Path
# eafd2b0旧版 | import re
# eafd2b0旧版 | import subprocess
# eafd2b0旧版 | import tempfile
# eafd2b0旧版 |
# eafd2b0旧版 | ROOT = Path(__file__).resolve().parents[2]
# eafd2b0旧版 | LOWER = ROOT / "NSE-AI-Roboat"
# eafd2b0旧版 | COMMON = ROOT / "common/board_link"
# eafd2b0旧版 | source = (LOWER / "application/cmd/robot_cmd.c").read_text(encoding="utf-8")
# eafd2b0旧版 | definitions = (LOWER / "application/robot_def.h").read_text(encoding="utf-8")
# eafd2b0旧版 | remote = (LOWER / "modules/remote/remote_control.h").read_text(encoding="utf-8")
# eafd2b0旧版 |
# eafd2b0旧版 |
# eafd2b0旧版 | def function(name):
# eafd2b0旧版 |     return re.search(r"^(?:static )?void " + name + r"\([^\n]*\)\s*\{.*?^\}",
# eafd2b0旧版 |                      source, re.M | re.S).group(0)
# eafd2b0旧版 |
# eafd2b0旧版 |
# eafd2b0旧版 | enums = "\n".join(re.search(r"typedef enum\s*\{[^}]*\}\s*" + name + r";",
# eafd2b0旧版 |                             definitions).group(0)
# eafd2b0旧版 |                   for name in ("gimbal_mode_e", "chassis_mode_e"))
# eafd2b0旧版 | constants = "\n".join(line for line in definitions.splitlines()
# eafd2b0旧版 |                       if re.match(r"#define YAW_FOLLOW_(?:REMOTE|MAX_SPEED)", line))
# eafd2b0旧版 | switches = "\n".join(line for line in remote.splitlines()
# eafd2b0旧版 |                      if re.match(r"#define (?:RC_SW_|switch_is_)", line))
# eafd2b0旧版 |
# eafd2b0旧版 | stubs = r'''
# eafd2b0旧版 | #include <assert.h>
# eafd2b0旧版 | #include <math.h>
# eafd2b0旧版 | #include <stdio.h>
# eafd2b0旧版 | #include <stdlib.h>
# eafd2b0旧版 | #include <string.h>
# eafd2b0旧版 | #define TEMP 0
# eafd2b0旧版 | #define NAVIGATION_TEMP 0
# eafd2b0旧版 | #define NAVIGATION_STATUS_OK 1
# eafd2b0旧版 | typedef struct { struct {
# eafd2b0旧版 |     int16_t rocker_l_, rocker_l1, rocker_r_, rocker_r1, dial;
# eafd2b0旧版 |     uint8_t switch_left, switch_right;
# eafd2b0旧版 | } rc; } RC_ctrl_t;
# eafd2b0旧版 | typedef struct {
# eafd2b0旧版 |     chassis_mode_e chassis_mode;
# eafd2b0旧版 |     float vx, vy, wz, follow_wz_feedforward, offset_angle;
# eafd2b0旧版 |     int chassis_speed_buff;
# eafd2b0旧版 |     uint8_t gimbal_yaw_follow_ready;
# eafd2b0旧版 | } Chassis_Ctrl_Cmd_s;
# eafd2b0旧版 | typedef struct {
# eafd2b0旧版 |     gimbal_mode_e gimbal_mode;
# eafd2b0旧版 |     float yaw_speed_cmd, pitch;
# eafd2b0旧版 |     uint8_t chassis_follow_active;
# eafd2b0旧版 | } Gimbal_Ctrl_Cmd_s;
# eafd2b0旧版 | typedef struct {
# eafd2b0旧版 |     uint8_t yaw_follow_ready;
# eafd2b0旧版 |     float yaw_encoder_relative_angle;
# eafd2b0旧版 | } Gimbal_Upload_Data_s;
# eafd2b0旧版 | typedef struct { float vx, vy; } Navigation_Ctrl_s;
# eafd2b0旧版 | typedef struct {
# eafd2b0旧版 |     uint8_t valid, robot_id, output_flags;
# eafd2b0旧版 |     uint16_t heat, heat_limit, cooling, bullet_speed_cms, heat_seq;
# eafd2b0旧版 | } RefereeBoardStatus;
# eafd2b0旧版 | static RC_ctrl_t rc_snapshot[2], *rc_data=rc_snapshot, receiver;
# eafd2b0旧版 | static Navigation_Ctrl_s navigation[1], *navigation_data=navigation;
# eafd2b0旧版 | static Chassis_Ctrl_Cmd_s chassis_cmd_send;
# eafd2b0旧版 | static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
# eafd2b0旧版 | static Gimbal_Upload_Data_s gimbal_fetch_data;
# eafd2b0旧版 | static int chassis_fetch_data;
# eafd2b0旧版 | static void *chassis_feed_sub=(void *)1, *gimbal_feed_sub=(void *)2;
# eafd2b0旧版 | static void *chassis_cmd_pub=(void *)3, *gimbal_cmd_pub=(void *)4;
# eafd2b0旧版 | static int hcan1;
# eafd2b0旧版 | // 原测试固定返回1，现增加可注入CAN1故障。
# eafd2b0旧版 | static int lower_bus_ready=1;
# eafd2b0旧版 | static int CANBusReady(void *handle){(void)handle;return lower_bus_ready;}
# eafd2b0旧版 | static BPLowerArm arm;
# eafd2b0旧版 | static BPUpperArm upper_arm;
# eafd2b0旧版 | static BPUpper peer={.boot=22};
# eafd2b0旧版 | static BPLower sent;
# eafd2b0旧版 | static uint32_t tick;
# eafd2b0旧版 | static uint8_t rc_online=1, link_online=1, nav_online=1, nav_status=NAVIGATION_STATUS_OK;
# eafd2b0旧版 | static uint16_t remote_seq;
# eafd2b0旧版 | static uint32_t HAL_GetTick(void) { return tick; }
# eafd2b0旧版 | static void BoardLinkPoll(void) {}
# eafd2b0旧版 | static int BoardLinkUpper(BPUpper *out,uint32_t *age) {
# eafd2b0旧版 |     *out=peer; *age=0; return link_online;
# eafd2b0旧版 | }
# eafd2b0旧版 | static int RemoteControlSnapshot(RC_ctrl_t *out,uint16_t *seq,uint16_t *age) {
# eafd2b0旧版 |     *out=receiver; *seq=++remote_seq; *age=rc_online?0:100; return rc_online;
# eafd2b0旧版 | }
# eafd2b0旧版 | static void RefereeGetBoardStatus(RefereeBoardStatus *out) { memset(out,0,sizeof(*out)); }
# eafd2b0旧版 | static int NavigationUSARTIsOnline(void) { return nav_online; }
# eafd2b0旧版 | static int NavigationUSARTGetStatus(void) { return nav_status; }
# eafd2b0旧版 | static void SubGetMessage(void *sub,void *out) {
# eafd2b0旧版 |     (void)out;
# eafd2b0旧版 |     if(sub==gimbal_feed_sub) {
# eafd2b0旧版 |         gimbal_fetch_data.yaw_follow_ready=1;
# eafd2b0旧版 |         gimbal_fetch_data.yaw_encoder_relative_angle=0;
# eafd2b0旧版 |     }
# eafd2b0旧版 | }
# eafd2b0旧版 | static void PubPushMessage(void *pub,void *message) { (void)pub;(void)message; }
# eafd2b0旧版 | static void BoardLinkSendLower(BPLower *out) {
# eafd2b0旧版 |     sent=*out;sent.boot=11;
# eafd2b0旧版 |     int enabled=BPUpperArmStep(&upper_arm,&sent,link_online,0,1);
# eafd2b0旧版 |     peer.status=BP_U_HEALTHY|BP_U_HOMED;
# eafd2b0旧版 |     if(upper_arm.safe_seen) peer.status|=BP_U_SAFE_SEEN;
# eafd2b0旧版 |     if(enabled) peer.status|=BP_U_ENABLED;
# eafd2b0旧版 |     peer.ack_arm_epoch=upper_arm.epoch;
# eafd2b0旧版 | }
# eafd2b0旧版 | '''
# eafd2b0旧版 |
# eafd2b0旧版 | tests = r'''
# eafd2b0旧版 | static void step(void) { tick+=5; RobotCMDTask(); }
# eafd2b0旧版 | static void run(unsigned ms) { for(unsigned i=0;i<ms;i+=5) step(); }
# eafd2b0旧版 | static void near(float a,float b) { assert(fabsf(a-b)<0.001f); }
# eafd2b0旧版 | static void centered(void) {
# eafd2b0旧版 |     receiver.rc.rocker_l_=receiver.rc.rocker_l1=0;
# eafd2b0旧版 |     receiver.rc.rocker_r_=receiver.rc.rocker_r1=receiver.rc.dial=0;
# eafd2b0旧版 | }
# eafd2b0旧版 | int main(void) {
# eafd2b0旧版 |     receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
# eafd2b0旧版 |     run(300);assert(arm.phase==2 && upper_arm.enabled);
# eafd2b0旧版 |     const uint8_t lefts[]={RC_SW_DOWN,RC_SW_MID};
# eafd2b0旧版 |     const uint8_t rights[]={RC_SW_UP,RC_SW_MID,RC_SW_DOWN};
# eafd2b0旧版 |     navigation[0].vx=0.2f;navigation[0].vy=-0.3f;
# eafd2b0旧版 |     // Both working left positions share independent right-switch chassis selection.
# eafd2b0旧版 |     for(unsigned l=0;l<2;l++) for(unsigned r=0;r<3;r++) {
# eafd2b0旧版 |         receiver.rc.switch_left=lefts[l];receiver.rc.switch_right=rights[r];
# eafd2b0旧版 |         receiver.rc.rocker_r_=100;receiver.rc.rocker_r1=-200;
# eafd2b0旧版 |         receiver.rc.rocker_l_=120;step();
# eafd2b0旧版 |         assert(arm.phase==2 && !(sent.flags&BP_ESTOP));
# eafd2b0旧版 |         assert(sent.mode==(l?BP_MODE_VISION:BP_MODE_MANUAL));
# eafd2b0旧版 |         if(r==1) {
# eafd2b0旧版 |             assert(chassis_cmd_send.chassis_mode==CHASSIS_NO_FOLLOW);
# eafd2b0旧版 |             near(chassis_cmd_send.vx,-200);near(chassis_cmd_send.vy,300);
# eafd2b0旧版 |             near(gimbal_cmd_send.yaw_speed_cmd,0);
# eafd2b0旧版 |         } else {
# eafd2b0旧版 |             assert(chassis_cmd_send.chassis_mode==(r==0?CHASSIS_FOLLOW_GIMBAL_YAW:CHASSIS_ROTATE));
# eafd2b0旧版 |             near(chassis_cmd_send.vx,-300);near(chassis_cmd_send.vy,150);
# eafd2b0旧版 |             near(gimbal_cmd_send.yaw_speed_cmd,l?0:120);
# eafd2b0旧版 |         }
# eafd2b0旧版 |     }
# eafd2b0旧版 |     // Positive dial no longer acts as an artificial whole-robot stop.
# eafd2b0旧版 |     receiver.rc.switch_left=RC_SW_DOWN;receiver.rc.switch_right=RC_SW_UP;
# eafd2b0旧版 |     receiver.rc.dial=660;step();
# eafd2b0旧版 |     assert(arm.phase==2 && upper_arm.enabled && !(sent.flags&BP_ESTOP));
# eafd2b0旧版 |     // A missing navigation stream zeros navigation targets while the upper mode remains selected.
# eafd2b0旧版 |     receiver.rc.switch_left=RC_SW_MID;receiver.rc.switch_right=RC_SW_MID;
# eafd2b0旧版 |     nav_online=0;step();near(chassis_cmd_send.vx,0);near(chassis_cmd_send.vy,0);
# eafd2b0旧版 |     assert(sent.mode==BP_MODE_VISION && arm.phase==2);nav_online=1;
# eafd2b0旧版 |     // Repeated physical left-up stops and rearming must work, without rebooting either board.
# eafd2b0旧版 |     for(unsigned i=0;i<3;i++) {
# eafd2b0旧版 |         uint16_t previous_epoch=arm.epoch;
# eafd2b0旧版 |         receiver.rc.switch_left=RC_SW_UP;receiver.rc.switch_right=rights[i];step();
# eafd2b0旧版 |         assert(arm.phase==0 && !upper_arm.enabled && (sent.flags&BP_ESTOP));
# eafd2b0旧版 |         assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
# eafd2b0旧版 |         assert(gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
# eafd2b0旧版 |         receiver.rc.switch_left=i==1?RC_SW_MID:RC_SW_DOWN;
# eafd2b0旧版 |         centered();receiver.rc.rocker_r_=100;run(300);assert(arm.phase==0);
# eafd2b0旧版 |         centered();receiver.rc.dial=101;run(300);assert(arm.phase==0);
# eafd2b0旧版 |         centered();run(300);
# eafd2b0旧版 |         assert(arm.phase==2 && upper_arm.enabled && BPSequenceNew(arm.epoch,previous_epoch));
# eafd2b0旧版 |         assert(!(sent.flags&BP_ESTOP));
# eafd2b0旧版 |     }
# eafd2b0旧版 |     // Removing the dial stop must not remove remote-loss or link-loss output gates.
# eafd2b0旧版 |     rc_online=0;step();assert(arm.phase==0 && chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
# eafd2b0旧版 |     rc_online=1;centered();run(300);assert(arm.phase==0);
# eafd2b0旧版 |     receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
# eafd2b0旧版 |     assert(arm.phase==2);
# eafd2b0旧版 |     link_online=0;step();assert(arm.phase==0 && gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
# eafd2b0旧版 |     link_online=1;run(300);assert(arm.phase==0);
# eafd2b0旧版 |     receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
# eafd2b0旧版 |     assert(arm.phase==2 && upper_arm.enabled);
# eafd2b0旧版 |     // CAN1 failure revokes both-board authorization; recovery requires deliberate rearm.
# eafd2b0旧版 |     lower_bus_ready=0;step();
# eafd2b0旧版 |     assert((sent.flags&BP_LOWER_FAULT) && arm.phase==0 && !upper_arm.enabled);
# eafd2b0旧版 |     assert(chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
# eafd2b0旧版 |     lower_bus_ready=1;run(300);assert(arm.phase==0);
# eafd2b0旧版 |     receiver.rc.switch_left=RC_SW_UP;step();receiver.rc.switch_left=RC_SW_DOWN;run(300);
# eafd2b0旧版 |     assert(arm.phase==2 && upper_arm.enabled);
# eafd2b0旧版 |     puts("PASS: production lower CMD right-switch mapping, left-up stop/rearm, positive dial and loss gates");
# eafd2b0旧版 | }
# eafd2b0旧版 | '''
# eafd2b0旧版 |
# eafd2b0旧版 | parts = ['#include "board_protocol.h"', '#include "nse_board_config.h"', '#include "stability_control.h"', 'NSEHealthSnapshot nse_health;',
# eafd2b0旧版 |          enums, constants, switches, stubs]
# eafd2b0旧版 | parts += [function(name) for name in ("CalcOffsetAngle", "RemoteControlSet",
# eafd2b0旧版 |                                     "NavigationControlSet", "ControlSourceIdleSet", "RobotCMDTask")]
# eafd2b0旧版 | parts.append(tests)
# eafd2b0旧版 | with tempfile.TemporaryDirectory(prefix="nse_lower_cmd_") as directory:
# eafd2b0旧版 |     cfile = Path(directory) / "lower_cmd.c"
# eafd2b0旧版 |     exe = Path(directory) / "lower_cmd.exe"
# eafd2b0旧版 |     cfile.write_text("\n".join(parts), encoding="utf-8")
# eafd2b0旧版 |     subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
# eafd2b0旧版 |                     "-I" + str(COMMON), str(cfile), str(COMMON / "board_protocol.c"),
# eafd2b0旧版 |                     "-lm", "-o", str(exe)], check=True)
# eafd2b0旧版 |     subprocess.run([str(exe)], check=True)
# eafd2b0旧版 |
