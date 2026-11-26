"""对照e563b96真实控制段，验证恢复后的自旋公式、角度跨零和模式切换。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PATH = "NSE-AI-Roboat/application/chassis/chassis.c"
source = (ROOT / PATH).read_text(encoding="utf-8")
source = source.split("/* =============================================================================")[0]
baseline = subprocess.run(["git", "show", "e563b96:" + PATH], cwd=ROOT,
                          capture_output=True, encoding="utf-8", check=True).stdout
definitions = (ROOT / "NSE-AI-Roboat/application/robot_def.h").read_text(encoding="utf-8")
# 来源e4bc9eb旧提取：definitions.split("/* 稳定性改造前完整实现")[0]
# 该标记遗漏更早的历史快照；当前只读首个完整历史区之前的活动配置。
definitions = definitions.split("/* =============================================================================")[0]
constants = "\n".join(line for line in definitions.splitlines()
                      if re.match(r"#define CHASSIS_ROTATE_", line))
enums = re.search(r"typedef enum\s*\{[^}]*\}\s*chassis_mode_e;", definitions).group(0)
start = source.index("    if(chassis_cmd_recv.chassis_mode!=CHASSIS_ROTATE)")
current_control = source[start:source.index("    /* 逆解当前X型全向轮", start)]
start = baseline.index("    // 根据控制模式设定旋转速度")
old_control = baseline[start:baseline.index("    // 根据云台和底盘的角度offset", start)]
stubs = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "stability_control.h"
#define LIMIT_MIN_MAX(x,lo,hi) ((x)=((x)<(lo)?(lo):((x)>(hi)?(hi):(x))))
#define HAL_GetTick() ((uint32_t)now_ms)
'''
state = r'''
static struct {
    chassis_mode_e chassis_mode;
    float wz,offset_angle,follow_wz_feedforward;
    uint8_t gimbal_yaw_follow_ready;
} chassis_cmd_recv;
static float now_ms,chassis_spin_command_deg_s;
#if !CHASSIS_ROTATE_USE_RELATIVE_PI
static NSERamp spin_ramp;
#endif
static float DWT_GetTimeline_ms(void) { return now_ms; }
static void ChassisFollowReset(void) {}
static float ChassisFollowCalculate(float offset,float feed,uint8_t ready) {
    (void)offset;return ready?feed:0;
}
'''
tests = r'''
static void compare(chassis_mode_e mode,float angle,float elapsed) {
    now_ms+=elapsed;
    chassis_cmd_recv.chassis_mode=mode;chassis_cmd_recv.offset_angle=angle;
    chassis_cmd_recv.follow_wz_feedforward=45;chassis_cmd_recv.gimbal_yaw_follow_ready=1;
    chassis_cmd_recv.wz=123;
    float expected=baseline_step();
    chassis_cmd_recv.wz=123;
    float actual=current_step();
    assert(isfinite(actual) && fabsf(expected-actual)<.001f);
    if(mode==CHASSIS_ROTATE)assert(chassis_spin_command_deg_s==actual);
    else assert(chassis_spin_command_deg_s==0);
    if(mode==CHASSIS_ZERO_FORCE)assert(actual==0);
    if(mode==CHASSIS_NO_FOLLOW)assert(actual==123);
    if(mode==CHASSIS_FOLLOW_GIMBAL_YAW)assert(actual==45);
}
int main(void) {
    assert(CHASSIS_ROTATE_USE_RELATIVE_PI==1);
    assert(CHASSIS_ROTATE_TARGET_WZ_DEG_S==500);
    compare(CHASSIS_ROTATE,0,5);
    // 确认原PI确实生效，没有被备用斜坡/1000命令钳位替代。
    // 来源e4bc9eb旧预期>3000（1000目标）；减半后当前预期>1500。
    assert(chassis_cmd_recv.wz>1500);
    float angle=0;
    // 来源e4bc9eb旧频段{1000,700,1300,-200,0}；按减半目标验证稳态及欠/超速。
    const float rates[]={500,350,650,-100,0};
    for(unsigned r=0;r<5;r++)for(unsigned i=0;i<200;i++) {
        angle-=rates[r]*.005f;
        while(angle>180)angle-=360;
        while(angle<-180)angle+=360;
        compare(CHASSIS_ROTATE,angle,5);
    }
    compare(CHASSIS_ROTATE,179,5);compare(CHASSIS_ROTATE,-179,5);
    compare(CHASSIS_ROTATE,179,5);compare(CHASSIS_ROTATE,179,0);
    compare(CHASSIS_FOLLOW_GIMBAL_YAW,10,5);
    compare(CHASSIS_NO_FOLLOW,10,5);
    compare(CHASSIS_ZERO_FORCE,10,5);
    // 按原实现保留切档后的时间/积分状态，不额外混入另一套复位策略。
    compare(CHASSIS_ROTATE,5,500);
    compare(CHASSIS_ZERO_FORCE,5,5);
    puts("PASS: production spin control matches e563b96 PI through wrap, target rates and mode/stop transitions");
}
'''
code = "\n".join([stubs, constants, enums, state,
                    "static float baseline_step(void) {\n" + old_control + "\nreturn chassis_cmd_recv.wz;\n}",
                    "static float current_step(void) {\n" + current_control + "\nreturn chassis_cmd_recv.wz;\n}", tests])
with tempfile.TemporaryDirectory(prefix="nse_spin_restore_") as directory:
    cfile=Path(directory)/"spin.c";exe=Path(directory)/"spin.exe"
    cfile.write_text(code,encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
                    "-I"+str(ROOT/"common/board_link"),str(cfile),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
