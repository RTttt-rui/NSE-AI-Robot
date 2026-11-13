"""Exercise the actual upper ShootTask with fake motor feedback; no hardware I/O."""
from pathlib import Path
import re
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/"NSEonLu/application/shoot/shoot.c").read_text(encoding="utf-8")
def function(name):
    return re.search(r"^(?:static )?(?:void|uint8_t|uint16_t|uint32_t) "+name+r"\([^\n]*\)\s*\{.*?^\}",source,re.M|re.S).group(0)
definitions=(ROOT/"NSEonLu/application/robot_def.h").read_text(encoding="utf-8")
# 来源acac6b4：旧抽取会连同默认关闭历史快照一起读取，七槽派生宏还依赖NUM_PER_CIRCLE。
# constants="\n".join(line for line in definitions.splitlines() if line.startswith(("#define ONE_BULLET_DELTA_ANGLE ","#define REDUCTION_RATIO_LOADER ")))
active_definitions=definitions.split("#endif // !ROBOT_DEF_H",1)[0]
constants="\n".join(line for line in active_definitions.splitlines() if line.startswith(("#define ONE_BULLET_DELTA_ANGLE ","#define REDUCTION_RATIO_LOADER ","#define NUM_PER_CIRCLE ")))
enums="\n".join(re.search(r"typedef enum\s*\{[^}]*\}\s*"+name+r";",definitions).group(0) for name in ("shoot_mode_e","loader_mode_e","friction_mode_e","lid_mode_e"))
command=re.search(r"typedef struct\s*\{[^}]*\}\s*Shoot_Ctrl_Cmd_s;",definitions).group(0)
stubs=r"""
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nse_board_config.h"
typedef int Bullet_Speed_e;
#define MOTOR_DIRECTION_REVERSE 1
#define ANGLE_LOOP 4
#define SPEED_LOOP 2
"""
backend=r"""
typedef struct { struct {float speed_aps,total_angle;} measure; struct {int motor_reverse_flag;} motor_settings; unsigned feed_cnt; int daemon,stop;float ref; } DJIMotorInstance;
static DJIMotorInstance left_motor,right_motor,loader_motor;
static DJIMotorInstance *friction_l=&left_motor,*friction_r=&right_motor,*loader=&loader_motor;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv,command;
static void *shoot_sub=(void*)1,*shoot_pub=(void*)2;
static int shoot_feedback_data;
static uint32_t active_since,completed_cycles,last_boot,tick;
static uint16_t last_token;
static uint8_t active,fault;
static float loader_target;
static unsigned writes;
static uint32_t HAL_GetTick(void){return tick;}
static int DaemonIsOnline(int d){return d;}
static void SubGetMessage(void *p,void *out){(void)p;*(Shoot_Ctrl_Cmd_s*)out=command;}
static void PubPushMessage(void *p,void *out){(void)p;(void)out;}
static void DJIMotorStop(DJIMotorInstance *m){m->stop=1;}
static void DJIMotorEnable(DJIMotorInstance *m){m->stop=0;}
static void DJIMotorSetRef(DJIMotorInstance *m,float ref){m->ref=ref;writes++;}
static void DJIMotorOuterLoop(DJIMotorInstance *m,int l){(void)m;(void)l;}
"""
tests=r"""
static void ResetShooter(int reverse){
    memset(&left_motor,0,sizeof(left_motor));memset(&right_motor,0,sizeof(right_motor));
    memset(&loader_motor,0,sizeof(loader_motor));memset(&command,0,sizeof(command));
    active=fault=0;active_since=completed_cycles=last_boot=tick=0;last_token=0;loader_target=0;writes=0;
    left_motor.feed_cnt=right_motor.feed_cnt=loader_motor.feed_cnt=1;
    left_motor.daemon=right_motor.daemon=loader_motor.daemon=1;
    right_motor.motor_settings.motor_reverse_flag=MOTOR_DIRECTION_REVERSE;
    loader_motor.motor_settings.motor_reverse_flag=reverse;
    left_motor.measure.speed_aps=8000;right_motor.measure.speed_aps=-8000;
    loader_motor.measure.total_angle=100;
    command.source_boot=11;command.shoot_mode=SHOOT_ON;command.fire_authorized=1;
    command.friction_mode=FRICTION_ON;command.load_mode=LOAD_BURSTFIRE;command.fire_count=1;
    /* 先用真实停止包建立本次boot；生产实现会丢弃新会话携带的首个动作token。 */
    command.shoot_mode=SHOOT_OFF;ShootTask();command.shoot_mode=SHOOT_ON;
}
static void TestSevenSlots(int reverse){
    ResetShooter(reverse);
    assert(NUM_PER_CIRCLE==7u);
    assert(fabsf(ONE_BULLET_DELTA_ANGLE-360.0f/7.0f)<0.0001f);
    const float origin=loader_motor.measure.total_angle;
    const float sign=reverse?-1.0f:1.0f;
    for(unsigned i=0;i<7;i++){
        command.fire_id=(uint16_t)(i+1u);ShootTask();assert(active);
        float expected=origin+sign*(float)(i+1u)*(360.0f*36.0f/7.0f);
        assert(fabsf(loader_target-expected)<0.02f);
        assert(fabsf(loader_motor.ref-sign*expected)<0.02f);
        float accepted=loader_target;ShootTask();
        assert(active&&loader_target==accepted&&completed_cycles==i);
        loader_motor.measure.total_angle=loader_target;loader_motor.measure.speed_aps=0;
        ShootTask();assert(!active&&completed_cycles==i+1u);
        ShootTask();assert(!active&&completed_cycles==i+1u);
    }
    /* 七次真实生产动作累计输出轴一圈、电机轴36圈，不接受每步整数取整漂移。 */
    assert(fabsf(loader_motor.measure.total_angle-origin-sign*12960.0f)<0.02f);
    assert(fabsf((loader_motor.measure.total_angle-origin)/REDUCTION_RATIO_LOADER-sign*360.0f)<0.001f);
}
int main(void){
#if defined(_WIN32)
    _set_error_mode(_OUT_TO_STDERR); /* 断言写stderr，避免无人值守回归停在CRT弹窗。 */
#endif
    TestSevenSlots(0);TestSevenSlots(MOTOR_DIRECTION_REVERSE);
    ResetShooter(MOTOR_DIRECTION_REVERSE);
    left_motor.feed_cnt=right_motor.feed_cnt=loader_motor.feed_cnt=1;
    left_motor.daemon=right_motor.daemon=loader_motor.daemon=1;
    right_motor.motor_settings.motor_reverse_flag=1;loader_motor.motor_settings.motor_reverse_flag=1;
    left_motor.measure.speed_aps=8000;right_motor.measure.speed_aps=-8000;loader_motor.measure.total_angle=100;
    command.source_boot=11;command.shoot_mode=SHOOT_OFF;ShootTask();assert(writes==0);
    command.shoot_mode=SHOOT_ON;command.fire_authorized=1;command.friction_mode=FRICTION_ON;command.load_mode=LOAD_BURSTFIRE;
    assert(ShootCanAccept());command.fire_id=1;command.fire_count=1;ShootTask();
    /* 来源acac6b4旧精确比较：assert(active&&loader_motor.ref==-(100-ONE_BULLET_DELTA_ANGLE*REDUCTION_RATIO_LOADER));
     * 七槽分度为非整数，当前以电机轴角度容差验证。 */
    assert(active&&fabsf(loader_motor.ref+(100-ONE_BULLET_DELTA_ANGLE*REDUCTION_RATIO_LOADER))<0.001f);
    assert(left_motor.ref==8000&&right_motor.ref==8000);float ref=loader_motor.ref;
    ShootTask();assert(loader_motor.ref==ref&&completed_cycles==0); /* 重复token不增加角度。 */
    loader_motor.measure.total_angle=loader_target;loader_motor.measure.speed_aps=0;ShootTask();assert(completed_cycles==1);
    ShootTask();assert(!active&&completed_cycles==1); /* 同一token在动作完成后也不能重复执行。 */
    command.fire_id=2;ShootTask();assert(active);
    command.load_mode=LOAD_STOP;ShootTask();assert(!active&&loader_motor.ref==0);
    command.load_mode=LOAD_BURSTFIRE;command.fire_id=3;ShootTask();assert(active);
    writes=0;command.shoot_mode=SHOOT_OFF;ShootTask();assert(!active&&writes==0);
    assert(left_motor.stop&&right_motor.stop&&loader_motor.stop); /* STOP后不能继续写旧速度/位置。 */
    command.shoot_mode=SHOOT_ON;command.fire_id=4;ShootTask();assert(active);tick=10001;ShootTask();assert(ShootFault()&&loader_motor.stop);
    /* 来源acac6b4旧输出：real ShootTask token deduplication, signed motor mapping, original 8000 reference, encoder completion and stop/fault gating */
    puts("PASS: real ShootTask seven-slot full turns in both directions, token deduplication, original 8000 reference, encoder completion and stop/fault gating");
}
"""
parts=[stubs,constants,enums,command,backend,*[function(n) for n in ("ShootFeedbackOnline","ShootCanAccept","ShootFault","ShootCompletedCycles","ShootTask")],tests]
with tempfile.TemporaryDirectory(prefix="nse_shoot_") as directory:
    path=Path(directory)/"test.c";path.write_text("\n".join(parts),encoding="utf-8");exe=Path(directory)/"test.exe"
    subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror","-I"+str(ROOT/"common/board_link"),str(path),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
