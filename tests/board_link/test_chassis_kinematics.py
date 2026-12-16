"""编译生产全向轮正逆解、估速和功率适配层；硬件边界使用mock。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CHASSIS = ROOT / "NSE-AI-Roboat/application/chassis"
definitions = (CHASSIS.parent / "robot_def.h").read_text(encoding="utf-8")
config = "\n".join(line for line in definitions.split("/* =============================================================================")[0].splitlines()
                   if re.match(r"#define (?:RADIUS_WHEEL|REDUCTION_RATIO_WHEEL|CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS|CHASSIS_OMNI_|CHASSIS_MOTOR_CURRENT_LIMIT_RAW)", line))
# 只提取当前活动功率值；80W历史行仍留在生产头文件的#if 0。
config += "\n" + re.search(r"^#define NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT 100u[^\n]*", definitions, re.M).group(0)
source = (CHASSIS / "chassis.c").read_text(encoding="utf-8")
estimate = re.search(r"^static void EstimateSpeed\(\)\s*\{.*?^\}", source, re.S | re.M).group(0)
power_limit = re.search(r"^static void ChassisSetPowerLimit\(void\)\s*\{.*?^\}", source, re.S | re.M).group(0)

motor_header = r'''
#pragma once
#include <stdint.h>
#define MOTOR_DIRECTION_REVERSE 1
typedef enum { MOTOR_STOP = 0, MOTOR_ENALBED = 1 } Motor_Working_Type_e;
typedef struct { int online; } DaemonInstance;
typedef struct {
    struct { float speed_aps; int16_t real_current; } measure;
    struct { int motor_reverse_flag; } motor_settings;
    struct { struct { float Ref; } speed_PID; } motor_controller;
    struct { float current_a,electrical_power_w,predict_power_w,predict_power_after_w,power_budget_w; } power_data;
    struct { float speed_loop_current, current_loop_output; } runtime;
    Motor_Working_Type_e stop_flag;
    DaemonInstance *daemon;
    unsigned feed_cnt;
    float output_current, ref;
} DJIMotorInstance;
static inline int DaemonIsOnline(DaemonInstance *d) { return d && d->online; }
void DJIMotorSetRef(DJIMotorInstance *motor,float ref);
'''
power_header = r'''
#pragma once
#include "dji_motor.h"
void ChassisPower_Init(DJIMotorInstance*,DJIMotorInstance*,DJIMotorInstance*,DJIMotorInstance*);
void ChassisPower_SetLimit(float);
void ChassisPower_UpdateError(int,float);
void ChassisPower_Update(void);
float ChassisPower_GetPredictPower(void);
float ChassisPower_GetLimit(void);
'''
test = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "chassis.h"
#include "chassis_power_adapter.h"
#define OMNI_DRIVE 1
static DJIMotorInstance wheels[4];
static DJIMotorInstance *motor_lf=&wheels[0],*motor_rf=&wheels[1],*motor_lb=&wheels[2],*motor_rb=&wheels[3];
ChassisVelocityDebug_s chassis_velocity_debug;
static uint8_t chassis_observer_valid;
static float chassis_observed_wz_deg_s;
uint32_t HAL_GetTick(void) { return 100; }
static unsigned critical_depth,inject,pending,writes,cycle_reads;
static float expected_refs[4];
static void ObserveMotorCycle(void);
void EnterCritical(void) { assert(!critical_depth);critical_depth=1; }
void ExitCritical(void) {
    assert(critical_depth==1);critical_depth=0;
    if(pending){pending=0;ObserveMotorCycle();}
}
uint32_t __get_PRIMASK(void) { return critical_depth; }
void __disable_irq(void) { critical_depth=1; }
void __set_PRIMASK(uint32_t mask) { assert(critical_depth);critical_depth=mask; }
static float limit=80, errors[4];
void DJIMotorSetRef(DJIMotorInstance *motor,float ref) {
    assert(critical_depth==1);motor->ref=ref;
    if(inject && ++writes==2)pending=1;
}
void ChassisPower_Init(DJIMotorInstance *a,DJIMotorInstance *b,DJIMotorInstance *c,DJIMotorInstance *d) {
    assert(a==motor_lf && b==motor_rf && c==motor_lb && d==motor_rb);
}
void ChassisPower_SetLimit(float power) { limit=power; }
void ChassisPower_UpdateError(int i,float error) { errors[i]=error; }
void ChassisPower_Update(void) {
    for(unsigned i=0;i<4;i++) {
        wheels[i].power_data.power_budget_w=limit/4;
        wheels[i].output_current=fmaxf(-123,fminf(123,wheels[i].output_current));
    }
}
float ChassisPower_GetPredictPower(void) { assert(critical_depth==1);return 42; }
float ChassisPower_GetLimit(void) { return limit; }
static void near(float a,float b) { assert(fabsf(a-b)<.01f); }
static void ObserveMotorCycle(void) {
    assert(!critical_depth);
    for(unsigned i=0;i<4;i++)near(wheels[i].ref,expected_refs[i]);
    for(unsigned i=0;i<4;i++)wheels[i].motor_controller.speed_PID.Ref=wheels[i].ref;
    cycle_reads++;ChassisPowerAdapter_LimitCurrent();
}
'''
checks = r'''
int main(void) {
    near(RADIUS_WHEEL,75);near(REDUCTION_RATIO_WHEEL,19);near(CHASSIS_OMNI_LEVER_MM,232.5f);
    const ChassisBodyVelocity_s bodies[]={
        {1000,0,0},{-1000,0,0},{0,1000,0},{0,-1000,0},
        {700,700,0},{-700,700,0},{0,0,90},{0,0,-90},{-230,420,123}
    };
    DaemonInstance online={1},offline={0};
    for(unsigned n=0;n<sizeof(bodies)/sizeof(bodies[0]);n++) {
        float linear[4];ChassisBodyVelocity_s actual;
        assert(ChassisOmniInverse(&bodies[n],CHASSIS_OMNI_LEVER_MM,linear));
        if(n==0) { near(linear[0],707.10678f);near(linear[1],707.10678f);
            near(linear[2],-707.10678f);near(linear[3],-707.10678f);
            near(linear[0]*CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS,10263.606f); }
        if(n==6)for(unsigned i=0;i<4;i++)near(linear[i],365.21015f);
        assert(ChassisOmniForward(linear,CHASSIS_OMNI_LEVER_MM,&actual));
        near(actual.vx_mm_s,bodies[n].vx_mm_s);near(actual.vy_mm_s,bodies[n].vy_mm_s);near(actual.wz_deg_s,bodies[n].wz_deg_s);
        for(unsigned mask=0;mask<16;mask++) {
            for(unsigned i=0;i<4;i++) {
                wheels[i].motor_settings.motor_reverse_flag=(mask>>i)&1;
                wheels[i].measure.speed_aps=linear[i]*CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS*((mask>>i)&1?-1:1);
                wheels[i].motor_controller.speed_PID.Ref=wheels[i].measure.speed_aps; // 模拟本周期真实速度PID已执行。
                wheels[i].daemon=&online;wheels[i].stop_flag=MOTOR_ENALBED;wheels[i].feed_cnt=1;
            }
            ChassisPowerAdapter_Init(motor_lf,motor_rf,motor_lb,motor_rb);
            ChassisSetPowerLimit();
            ChassisPowerAdapter_SetMotorRef(linear[0]*CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS,
                linear[1]*CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS,linear[2]*CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS,
                linear[3]*CHASSIS_WHEEL_LINEAR_TO_MOTOR_APS);
            ChassisPowerAdapter_UpdateError();
            for(unsigned i=0;i<4;i++)near(errors[i],0);
            EstimateSpeed();assert(chassis_observer_valid && chassis_velocity_debug.valid);
            near(chassis_velocity_debug.body.vx_mm_s,bodies[n].vx_mm_s);
            near(chassis_velocity_debug.body.vy_mm_s,bodies[n].vy_mm_s);
            near(chassis_observed_wz_deg_s,bodies[n].wz_deg_s);
            // 反馈在200Hz应用之后改变，1kHz限流入口必须自行更新误差。
            wheels[0].measure.speed_aps+=50;
            ChassisPowerAdapter_LimitCurrent();near(errors[0],-50);
            ChassisPowerAdapterDebug_s debug;ChassisPowerAdapter_GetSnapshot(&debug);
            near(debug.motor[0].speed_error_aps,-50);
            near(debug.motor[0].motor_target_speed_aps,wheels[0].ref*((mask&1)?-1:1));
            near(debug.power_limit_w,100);
            assert(!chassis_velocity_debug.power_limit_from_referee);
        }
    }
    wheels[2].daemon=&offline;EstimateSpeed();assert(!chassis_velocity_debug.valid);
    wheels[2].measure.speed_aps+=200;ChassisPowerAdapter_UpdateError();near(errors[2],0);
    near(chassis_observed_wz_deg_s,0);near(chassis_velocity_debug.body.vx_mm_s,0);
    wheels[2].daemon=&online;wheels[1].feed_cnt=0;EstimateSpeed();assert(!chassis_velocity_debug.valid);
    wheels[1].feed_cnt=1;wheels[3].measure.speed_aps=NAN;EstimateSpeed();assert(!chassis_velocity_debug.valid);
    float invalid[4]={NAN};ChassisBodyVelocity_s body;
    assert(!ChassisOmniForward(invalid,232.5f,&body));near(body.vx_mm_s,0);
    assert(!ChassisOmniForward(invalid,0,&body));
    assert(!ChassisOmniInverse(NULL,232.5f,invalid));
    for(unsigned i=0;i<4;i++)near(invalid[i],0);
    // 导航到轮速端到端保留原符号，覆盖前后、左右、斜向及协议上限，绝不偷偷乘速度倍率。
    const float navigation[][2]={{1,0},{-1,0},{0,1},{0,-1},{1,1},{-1,1},{2.5f,0},{0,0}};
    for(unsigned n=0;n<sizeof(navigation)/sizeof(navigation[0]);n++) {
        assert(ChassisNavigationToBody(navigation[n][0],navigation[n][1],&body));
        near(body.vx_mm_s,-navigation[n][0]*1000);
        near(body.vy_mm_s,-navigation[n][1]*1000);
        assert(ChassisOmniInverse(&body,CHASSIS_OMNI_LEVER_MM,invalid));
        if(n==0) { near(invalid[0],-707.10678f);near(invalid[1],-707.10678f);
            near(invalid[2],707.10678f);near(invalid[3],707.10678f); }
    }
    assert(!ChassisNavigationToBody(NAN,0,&body));near(body.vx_mm_s,0);
    // 来源e4bc9eb旧预期16384；运动保护问题降额后，当前应为10000。
    near(CHASSIS_MOTOR_CURRENT_LIMIT_RAW,10000);
    for(unsigned i=0;i<4;i++) {
        expected_refs[i]=100+(float)i*100;
        wheels[i].motor_settings.motor_reverse_flag=0;
        wheels[i].measure.speed_aps=expected_refs[i];
    }
    // 模拟四轮更新中途发生任务切换；真正读取只能在整组发布后执行。
    inject=1;writes=0;ChassisPowerAdapter_SetMotorRef(100,200,300,400);
    assert(cycle_reads==1 && writes==4 && !pending && !critical_depth);
    for(unsigned i=0;i<4;i++)near(errors[i],0);
    // CMD已发布下一组引用、但本周期PID仍是上一组时，功率权重必须沿用实际执行的PID Ref。
    inject=0;ChassisPowerAdapter_SetMotorRef(999,999,999,999);
    ChassisPowerAdapter_LimitCurrent();for(unsigned i=0;i<4;i++)near(errors[i],0);
    // Getter不得刷新或改写电机周期发布的数据。
    ChassisPowerAdapterDebug_s before=*ChassisPowerAdapter_GetDebug();
    wheels[0].measure.speed_aps=999;
    (void)ChassisPowerAdapter_GetPredictPower();(void)ChassisPowerAdapter_GetActualPower();
    assert(memcmp(&before,ChassisPowerAdapter_GetDebug(),sizeof(before))==0);
    ChassisPowerAdapter_GetSnapshot(NULL);
    // 初始化时本来就可能关中断；发布侧必须保留原PRIMASK而不是无条件开中断。
    critical_depth=1;ChassisPowerAdapter_Init(motor_lf,motor_rf,motor_lb,motor_rb);
    assert(critical_depth==1);critical_depth=0;
    puts("PASS: production omni signs/scales/roundtrip, estimator invalidity and power errors for all 16 reversal masks");
}
'''
with tempfile.TemporaryDirectory(prefix="nse_chassis_") as directory:
    temp = Path(directory)
    for name, content in {"dji_motor.h": motor_header, "power_manager_api.h": power_header,
                          "FreeRTOS.h":"#pragma once\n#include <stdint.h>\nuint32_t __get_PRIMASK(void);\nvoid __disable_irq(void);\nvoid __set_PRIMASK(uint32_t);\n",
                          "task.h":"#pragma once\nvoid EnterCritical(void);\nvoid ExitCritical(void);\n#define taskENTER_CRITICAL() EnterCritical()\n#define taskEXIT_CRITICAL() ExitCritical()\n"}.items():
        (temp / name).write_text(content, encoding="utf-8")
    cfile = temp / "test.c"
    cfile.write_text(config + "\n" + test + "\n" + estimate + "\n" + power_limit + "\n" + checks, encoding="utf-8")
    exe = temp / "test.exe"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(temp), "-I" + str(CHASSIS), str(cfile),
                    str(CHASSIS / "chassis_kinematics.c"), str(CHASSIS / "chassis_power_adapter.c"),
                    "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
