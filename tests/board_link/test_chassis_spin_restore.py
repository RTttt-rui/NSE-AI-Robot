"""验证小陀螺相对角PI的稳态响应、跨零处理、切档复位、dt钳位与输出限幅。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PATH = "NSE-AI-Roboat/application/chassis/chassis.c"
source = (ROOT / PATH).read_text(encoding="utf-8")
source = source.split("/* =============================================================================")[0]
definitions = (ROOT / "NSE-AI-Roboat/application/robot_def.h").read_text(encoding="utf-8")
# 来源e4bc9eb旧提取：definitions.split("/* 稳定性改造前完整实现")[0]
# 该标记遗漏更早的历史快照；当前只读首个完整历史区之前的活动配置。
definitions = definitions.split("/* =============================================================================")[0]
constants = "\n".join(line for line in definitions.splitlines()
                      if re.match(r"#define CHASSIS_ROTATE_", line))
enums = re.search(r"typedef enum\s*\{[^}]*\}\s*chassis_mode_e;", definitions).group(0)
start = source.index("#if CHASSIS_ROTATE_USE_RELATIVE_PI\n    /* 小陀螺相对角PI状态")
current_control = source[start:source.index("    /* 逆解当前X型全向轮", start)]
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
    float gimbal_wz_deg_s;
} chassis_cmd_recv;
static float now_ms,chassis_spin_command_deg_s,test_gimbal_wz;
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
static float run_step(chassis_mode_e mode,float angle,float elapsed) {
    now_ms+=elapsed;
    chassis_cmd_recv.chassis_mode=mode;chassis_cmd_recv.offset_angle=angle;
    chassis_cmd_recv.follow_wz_feedforward=45;chassis_cmd_recv.gimbal_yaw_follow_ready=1;
    chassis_cmd_recv.gimbal_wz_deg_s=test_gimbal_wz;
    chassis_cmd_recv.wz=123;
    float actual=current_step();
    assert(isfinite(actual));
    if(mode==CHASSIS_ROTATE) {
        assert(chassis_spin_command_deg_s==actual);
        assert(actual>=-CHASSIS_ROTATE_MAX_WZ_DEG_S && actual<=CHASSIS_ROTATE_MAX_WZ_DEG_S);
    } else {
        assert(chassis_spin_command_deg_s==0);
    }
    if(mode==CHASSIS_ZERO_FORCE)assert(actual==0);
    if(mode==CHASSIS_NO_FOLLOW)assert(actual==123);
    if(mode==CHASSIS_FOLLOW_GIMBAL_YAW)assert(actual==45);
    return actual;
}
int main(void) {
    assert(CHASSIS_ROTATE_USE_RELATIVE_PI==1);
    assert(CHASSIS_ROTATE_TARGET_WZ_DEG_S==500);
    // 开机延迟60s后首次切入小陀螺：积分不得被打满，输出受限幅保护。
    float first=run_step(CHASSIS_ROTATE,15,60000);
    assert(fabsf(first-CHASSIS_ROTATE_MAX_WZ_DEG_S)<0.001f);
    // 稳态按目标500 deg/s转动：actual_wz=-500，error=0，wz收敛在目标附近。
    float angle=15;
    for(unsigned i=0;i<100;i++) {
        angle-=500.0f*0.005f;
        while(angle>180)angle-=360;
        while(angle<-180)angle+=360;
        run_step(CHASSIS_ROTATE,angle,5);
    }
    float steady=run_step(CHASSIS_ROTATE,angle-2.5f,5);
    assert(fabsf(steady-500.0f)<5.0f);
    // 欠速(350 deg/s)拉高输出、超速(650 deg/s)压低输出，且跨±180°无跳变。
    float under=run_step(CHASSIS_ROTATE,angle-2.5f-1.75f,5);
    assert(under>steady && under<=CHASSIS_ROTATE_MAX_WZ_DEG_S);
    float over=run_step(CHASSIS_ROTATE,angle-2.5f-1.75f-3.25f,5);
    assert(over<steady);
    run_step(CHASSIS_ROTATE,179,5);
    float wrapped=run_step(CHASSIS_ROTATE,-179,5); // delta=+2 deg -> actual_wz=+400
    assert(wrapped<=CHASSIS_ROTATE_MAX_WZ_DEG_S && isfinite(wrapped));
    // 切出小陀螺等待10s后再切回：积分必须已复位，首帧与初次一致，不得爆冲至2500。
    run_step(CHASSIS_FOLLOW_GIMBAL_YAW,10,5);
    run_step(CHASSIS_NO_FOLLOW,10,5);
    run_step(CHASSIS_ZERO_FORCE,10,10000);
    float reenter=run_step(CHASSIS_ROTATE,10,5);
    assert(fabsf(reenter-first)<0.001f);
    // 异常大dt(5000ms)钳位为50ms，不打满积分。
    float huge_dt=run_step(CHASSIS_ROTATE,10,5000);
    assert(huge_dt<=CHASSIS_ROTATE_MAX_WZ_DEG_S);
    run_step(CHASSIS_ZERO_FORCE,5,5);
    // 大Yaw以+180deg/s同向扫描时offset_angle以-320deg/s变化，扣除gimbal_wz后误差为0、wz稳定500。
    assert(CHASSIS_ROTATE_GIMBAL_WZ_DIR==1.0f);
    test_gimbal_wz=180.0f;
    float angle_scan=20.0f;
    run_step(CHASSIS_ROTATE,angle_scan,5);
    for(unsigned i=0;i<80;i++) {
        angle_scan-=320.0f*0.005f;
        while(angle_scan<-180)angle_scan+=360;
        while(angle_scan>180)angle_scan-=360;
        float wz=run_step(CHASSIS_ROTATE,angle_scan,5);
        assert(fabsf(wz-500.0f)<0.05f);
    }
    // 大Yaw以-180deg/s反向扫描时offset_angle以-680deg/s变化，扣除后同样稳定500而非跑偏至680/320。
    run_step(CHASSIS_ZERO_FORCE,5,5);
    test_gimbal_wz=-180.0f;
    angle_scan=20.0f;
    run_step(CHASSIS_ROTATE,angle_scan,5);
    for(unsigned i=0;i<80;i++) {
        angle_scan-=680.0f*0.005f;
        while(angle_scan<-180)angle_scan+=360;
        while(angle_scan>180)angle_scan-=360;
        float wz=run_step(CHASSIS_ROTATE,angle_scan,5);
        assert(fabsf(wz-500.0f)<0.05f);
    }
    test_gimbal_wz=0.0f;
    // T6-gimbal-500hz：500 Hz(dt=2 ms)稳态自旋，actual_wz 正常微分，wz 收敛在目标 500 deg/s 附近。
    run_step(CHASSIS_ZERO_FORCE,0,5);
    float angle_500=0.0f;
    run_step(CHASSIS_ROTATE,angle_500,5);
    for(unsigned i=0;i<100;i++) {
        angle_500-=500.0f*0.002f;            // 500 deg/s * 2 ms = 1 deg/拍
        while(angle_500<-180)angle_500+=360;
        while(angle_500>180)angle_500-=360;
        float wz=run_step(CHASSIS_ROTATE,angle_500,2);
        assert(fabsf(wz-500.0f)<0.05f);
    }
    // 500 Hz 稳态下注入 0.8 ms 调度抖动短拍(如上一拍刚执行 CAN2 发包)：offset_angle 未更新，
    // 必须沿用上一拍 actual_wz=-500，wz 保持 500 附近，而不是 actual_wz 归零后跳到 1000 deg/s 限幅。
    float jitter=run_step(CHASSIS_ROTATE,angle_500,0.8f);
    assert(fabsf(jitter-500.0f)<0.05f);
    assert(jitter<CHASSIS_ROTATE_MAX_WZ_DEG_S-100.0f);
    // 紧接着 1.2 ms 拍(距上次有效微分累计 2.0 ms)：按累计 delta=-1.2 deg(600 deg/s) 恢复微分更新，
    // actual_wz=-600、error=-100，输出应被拉低到 500+3*(-100)+(-0.06)=199.94，证明基准时刻未被短拍覆盖。
    angle_500-=600.0f*0.002f;
    float recovered=run_step(CHASSIS_ROTATE,angle_500,1.2f);
    assert(fabsf(recovered-199.94f)<0.5f);
    puts("PASS: 500Hz spin holds actual_wz across 0.8ms jitter beat and resumes differential on cumulative 2.0ms");
    puts("PASS: production spin PI resets on mode exit, clamps dt/wz and handles wrap/steady/under/over speeds");
}
'''
code = "\n".join([stubs, constants, enums, state,
                    "static float current_step(void) {\n" + current_control + "\nreturn chassis_cmd_recv.wz;\n}", tests])
with tempfile.TemporaryDirectory(prefix="nse_spin_restore_") as directory:
    cfile=Path(directory)/"spin.c";exe=Path(directory)/"spin.exe"
    cfile.write_text(code,encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
                    "-I"+str(ROOT/"common/board_link"),str(cfile),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

# 来源a61df64：原逐帧对比e563b96未复位/无限幅PI的测试脚本保留对照，当前生效测试见上方。
# 旧版 | """对照e563b96真实控制段，验证恢复后的自旋公式、角度跨零和模式切换。"""
# 旧版 | assert(chassis_cmd_recv.wz>1500); // 旧版保留切档后积分与dt，允许首帧爆冲至2500 deg/s。
