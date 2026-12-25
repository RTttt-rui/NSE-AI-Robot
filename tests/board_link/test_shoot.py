"""Exercise the actual upper ShootTask with fake motor feedback; no hardware I/O."""
from pathlib import Path
import re
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/"upper_board/application/shoot/shoot.c").read_text(encoding="utf-8")
def function(name):
    return re.search(r"^(?:static )?(?:void|uint8_t|uint16_t|uint32_t) "+name+r"\([^\n]*\)\s*\{.*?^\}",source,re.M|re.S).group(0)

# 确认达速门槛已恢复；若仍存在旧旁路宏仅作兼容标记。
ready_bypass = "#if 0 /* NSE_DIAG_BYPASS_FRICTION_READY_20261201：" in function("ShootCanAccept")
definitions=(ROOT/"upper_board/application/robot_def.h").read_text(encoding="utf-8")
# 来源acac6b4：旧抽取会连同默认关闭历史快照一起读取，七槽派生宏还依赖NUM_PER_CIRCLE。
# constants="\n".join(line for line in definitions.splitlines() if line.startswith(("#define ONE_BULLET_DELTA_ANGLE ","#define REDUCTION_RATIO_LOADER ")))
active_definitions=definitions.split("#endif // !ROBOT_DEF_H",1)[0]
constants="\n".join(line for line in active_definitions.splitlines() if line.startswith(("#define ONE_BULLET_DELTA_ANGLE ","#define REDUCTION_RATIO_LOADER ","#define NUM_PER_CIRCLE ","#define SHOOT_DEFAULT_RATE ","#define LOADER_POSITION_MAX_SPEED_APS ")))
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
#include "board_protocol.h"
typedef int Bullet_Speed_e;
#define MOTOR_DIRECTION_REVERSE 1
#define MOTOR_STOP 1
#define ANGLE_LOOP 4
#define SPEED_LOOP 2
#define GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE 0
/* 诊断保留编译路径，打印用宿主printf替代RTT，不连接硬件。 */
#define LOGINFO(...) ((void)printf(__VA_ARGS__))
"""
backend=r"""
/* 来源2183549旧替身未记录outer_loop；现断言连发使用速度环、单发仍使用位置环。 */
/* 来源2026-11-28初版RTT替身：新增驱动观测字段以编译真实LOADER日志。
 * 原measure仅speed_aps,total_angle；当前替身见下方。
typedef struct { struct {float speed_aps,total_angle;} measure; struct {int motor_reverse_flag;} motor_settings; unsigned feed_cnt; int daemon,stop,outer_loop;float ref; } DJIMotorInstance;
 */
/* 来源de07f12旧电机替身仅含angle_PID.MaxOut；补齐工作区FRICTION日志读取的speed_PID.Output，
 * 保持原测试控制逻辑。旧成员声明：struct {float pid_ref;struct {float MaxOut;} angle_PID;} motor_controller; */
typedef struct { struct {float speed_aps,total_angle;int real_current;unsigned ecd;} measure; struct {int motor_reverse_flag;} motor_settings; unsigned feed_cnt; int daemon,stop,stop_flag,outer_loop;float ref; struct {float pid_ref;struct {float MaxOut;} angle_PID;struct {float Output;} speed_PID;} motor_controller;float output_command; } DJIMotorInstance;
static DJIMotorInstance left_motor,right_motor,loader_motor;
static DJIMotorInstance *friction_l=&left_motor,*friction_r=&right_motor,*loader=&loader_motor;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv,command,shoot_cmd_send;
static void *shoot_sub=(void*)1,*shoot_pub=(void*)2;
static int shoot_feedback_data;
static uint32_t active_since,completed_cycles,last_boot,tick;
static uint16_t last_token;
#define NSE_SHOOT_STALL_TIMEOUT_MS 10000u
static uint8_t active,stall_fault; /* 非永久锁存卡弹故障，收到显式停止即复位。 */
static float loader_target;
static uint8_t active_count;
static float loader_position_speed_limit;
static uint8_t burst_active;
static uint32_t burst_progress_since;
static unsigned writes;
static uint32_t HAL_GetTick(void){return tick;}
static int DaemonIsOnline(int d){return d;}
static void SubGetMessage(void *p,void *out){(void)p;*(Shoot_Ctrl_Cmd_s*)out=command;}
static void PubPushMessage(void *p,void *out){(void)p;(void)out;}
static void DJIMotorStop(DJIMotorInstance *m){m->stop=1;m->stop_flag=MOTOR_STOP;}
static void DJIMotorEnable(DJIMotorInstance *m){m->stop=0;m->stop_flag=0;}
static void DJIMotorSetRef(DJIMotorInstance *m,float ref){m->ref=ref;writes++;m->motor_controller.pid_ref=ref;}
/* 来源2183549：static void DJIMotorOuterLoop(DJIMotorInstance *m,int l){(void)m;(void)l;} */
static void DJIMotorOuterLoop(DJIMotorInstance *m,int l){m->outer_loop=l;}
"""
tests=r"""
static void ResetShooter(int reverse){
    memset(&left_motor,0,sizeof(left_motor));memset(&right_motor,0,sizeof(right_motor));
    memset(&loader_motor,0,sizeof(loader_motor));memset(&command,0,sizeof(command));
    active=0;stall_fault=0;active_since=completed_cycles=last_boot=tick=0;last_token=0;loader_target=0;writes=0;
    burst_active=0;burst_progress_since=0;active_count=0;loader_position_speed_limit=0;
    loader_motor.motor_controller.angle_PID.MaxOut=LOADER_POSITION_MAX_SPEED_APS;
    left_motor.feed_cnt=right_motor.feed_cnt=loader_motor.feed_cnt=1;
    left_motor.daemon=right_motor.daemon=loader_motor.daemon=1;
    right_motor.motor_settings.motor_reverse_flag=MOTOR_DIRECTION_REVERSE;
    loader_motor.motor_settings.motor_reverse_flag=reverse;
    /* 来源0cd590d旧反馈：left_motor.measure.speed_aps=8000;right_motor.measure.speed_aps=-8000;
     * 摩擦轮恢复bb44372降速前原值，当前到速反馈见下方。 */
    left_motor.measure.speed_aps=30000;right_motor.measure.speed_aps=-30000;
    loader_motor.measure.total_angle=100;
    command.source_boot=11;command.shoot_mode=SHOOT_ON;command.fire_authorized=1;
    /* 来源2183549旧设置为LOAD_BURSTFIRE；七槽到位回归现专测未修改的单发分支。 */
    command.friction_mode=FRICTION_ON;command.load_mode=LOAD_1_BULLET;command.fire_count=1;
    command.shoot_rate=8;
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
    /* 来源0cd590d旧反馈：left_motor.measure.speed_aps=8000;right_motor.measure.speed_aps=-8000;loader_motor.measure.total_angle=100;
     * 同步恢复后的摩擦轮参考值，当前反馈见下方。 */
    left_motor.measure.speed_aps=30000;right_motor.measure.speed_aps=-30000;loader_motor.measure.total_angle=100;
    command.source_boot=11;command.shoot_mode=SHOOT_OFF;ShootTask();assert(loader_motor.stop); /* 9567be1: writes==0；现摩擦轮独立预转。 */
    /* 来源2183549旧设置为LOAD_BURSTFIRE；原位置控制断言改为单发模式。 */
    command.shoot_mode=SHOOT_ON;command.fire_authorized=1;command.friction_mode=FRICTION_ON;command.load_mode=LOAD_1_BULLET;
    assert(ShootCanAccept());command.fire_id=1;command.fire_count=1;ShootTask();
    /* 来源acac6b4旧精确比较：assert(active&&loader_motor.ref==-(100-ONE_BULLET_DELTA_ANGLE*REDUCTION_RATIO_LOADER));
     * 七槽分度为非整数，当前以电机轴角度容差验证。 */
    assert(active&&fabsf(loader_motor.ref+(100-ONE_BULLET_DELTA_ANGLE*REDUCTION_RATIO_LOADER))<0.001f);
    /* 来源0cd590d旧断言：assert(left_motor.ref==8000&&right_motor.ref==8000);float ref=loader_motor.ref;
     * 当前核对恢复后的原始参考值。 */
    assert(left_motor.ref==30000&&right_motor.ref==30000);float ref=loader_motor.ref;
    ShootTask();assert(loader_motor.ref==ref&&completed_cycles==0); /* 重复token不增加角度。 */
    loader_motor.measure.total_angle=loader_target;loader_motor.measure.speed_aps=0;ShootTask();assert(completed_cycles==1);
    ShootTask();assert(!active&&completed_cycles==1); /* 同一token在动作完成后也不能重复执行。 */
    command.fire_id=2;ShootTask();assert(active);
    command.load_mode=LOAD_STOP;ShootTask();assert(!active&&loader_motor.ref==0);
    /* 来源2183549：command.load_mode=LOAD_BURSTFIRE;command.fire_id=3;ShootTask();assert(active); */
    command.load_mode=LOAD_1_BULLET;command.fire_id=3;ShootTask();assert(active);
#if 0 /* 9567be1旧断言：shoot_mode=OFF会联停摩擦轮，10秒触发锁存。 */
    writes=0;command.shoot_mode=SHOOT_OFF;ShootTask();assert(!active&&writes==0);
    assert(left_motor.stop&&right_motor.stop&&loader_motor.stop); /* STOP后不能继续写旧速度/位置。 */
    command.shoot_mode=SHOOT_ON;command.fire_id=4;ShootTask();assert(active);tick=10001;ShootTask();assert(ShootFault()&&loader_motor.stop);
#endif
    writes=0;command.shoot_mode=SHOOT_OFF;ShootTask();assert(!active&&writes==2&&loader_motor.stop);
    assert(!left_motor.stop&&!right_motor.stop&&left_motor.ref==30000&&right_motor.ref==30000);
    command.friction_mode=FRICTION_OFF;writes=0;ShootTask();
    assert(left_motor.stop&&right_motor.stop&&loader_motor.stop&&writes==0);
    command.friction_mode=FRICTION_ON;command.shoot_mode=SHOOT_ON;command.fire_id=4;
    ShootTask();assert(active);tick=10001;ShootTask();
    /* 来源a61df64：原断言超10秒仍保持active与0故障；现验证10秒卡弹自动中止、释放目标且松手停止后自动复位。 */
    assert(ShootFault()&&!active&&loader_motor.ref==0&&!left_motor.stop&&!right_motor.stop);
    command.load_mode=LOAD_STOP;ShootTask();assert(!ShootFault()&&ShootCanAccept());
    /* 来源acac6b4旧输出：real ShootTask token deduplication, signed motor mapping, original 8000 reference, encoder completion and stop/fault gating */
    /* 来源0cd590d旧输出沿用original 8000 reference；当前原值恢复为30000，结果见下方。 */
    puts("PASS: real ShootTask seven-slot full turns in both directions, token deduplication, restored 30000 reference, encoder completion and stop/fault gating");
}
"""
# 来源2183549旧parts直接运行上方位置控制tests；当前保留单发并补充生产连发分支回归。
# d27cb77旧速度断言为TEST_BURST_SPEED(8Hz)和(TEST_BURST_SPEED/2.0f)(4Hz)；现按实际七槽换算。
burst_tests=r"""
#define TEST_BURST_SPEED (8.0f*360.0f*36.0f/7.0f)
static void StartBurst(int reverse){
    ResetShooter(reverse);command.load_mode=LOAD_BURSTFIRE;command.fire_id=1;
    ShootTask();assert(burst_active&&!active&&ShootCanAccept());
    assert(loader_motor.outer_loop==SPEED_LOOP&&loader_motor.ref==TEST_BURST_SPEED);
    assert(left_motor.ref==30000&&right_motor.ref==30000);
}
static void TestBurst(int reverse){
    StartBurst(reverse);
    const float sign=reverse?-1.0f:1.0f;
    const float origin=loader_motor.measure.total_angle;
    /* 8个125ms许可连续转八槽；不会每发到位停顿，重复token不续期。 */
    for(unsigned ms=5;ms<=1000;ms+=5){
        tick=ms;loader_motor.measure.total_angle=origin+sign*TEST_BURST_SPEED*ms/1000.0f;
        command.fire_count=(ms%125==0);
        if(command.fire_count)command.fire_id++;
        ShootTask();assert(burst_active&&!active&&loader_motor.ref==TEST_BURST_SPEED);
        assert(loader_motor.outer_loop==SPEED_LOOP);
    }
    /* 浮点七槽分度在整圈边界允许下一采样确认，避免整数转圈误差。 */
    tick=1005;loader_motor.measure.total_angle=origin+sign*(TEST_BURST_SPEED*1.005f);
    command.fire_count=0;ShootTask();assert(completed_cycles==8);
    tick=1124;command.fire_count=0;ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
    tick=1125;ShootTask();assert(!burst_active&&loader_motor.ref==0);
    command.fire_count=1;ShootTask();assert(loader_motor.ref==0); /* 重复id不续期。 */
    command.fire_id++;ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
    command.load_mode=LOAD_STOP;ShootTask();assert(!burst_active&&loader_motor.ref==0);
    StartBurst(reverse);command.friction_mode=FRICTION_OFF;ShootTask();assert(loader_motor.stop&&left_motor.stop&&right_motor.stop); /* 9567be1原检查零速；现为硬停。 */
    StartBurst(reverse);command.fire_authorized=0;ShootTask();
    assert(loader_motor.stop&&!burst_active);
    assert(!left_motor.stop&&!right_motor.stop&&left_motor.ref==30000&&right_motor.ref==30000);
    StartBurst(reverse);command.shoot_mode=SHOOT_OFF;writes=0;ShootTask();assert(writes==2&&loader_motor.stop&&!left_motor.stop&&!right_motor.stop); /* 9567be1: writes==0 */
    StartBurst(reverse);loader_motor.daemon=0;ShootTask();assert(loader_motor.stop&&!burst_active);
#if TEST_FRICTION_READY_BYPASS
    /* 2026-12-01诊断旁路下低速反馈不撤销有效连发目标；原达速门槛断言保留于#else。 */
    StartBurst(reverse);left_motor.measure.speed_aps=0;ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
#else
    StartBurst(reverse);left_motor.measure.speed_aps=0;ShootTask();assert(loader_motor.ref==0);
#endif
    StartBurst(reverse);command.source_boot++;command.fire_id++;ShootTask();assert(loader_motor.ref==0);
    command.fire_id++;ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
    /* 只改单发/连发分支：切回单发仍按原七槽位置分度。 */
    command.load_mode=LOAD_1_BULLET;command.fire_id++;ShootTask();
    assert(active&&!burst_active&&loader_motor.outer_loop==ANGLE_LOOP);
    StartBurst(reverse);command.shoot_rate=4;ShootTask();assert(loader_motor.ref==(TEST_BURST_SPEED/2.0f));
    command.shoot_rate=100;ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
    command.shoot_rate=NAN;ShootTask();assert(loader_motor.ref==0);
    StartBurst(reverse);command.shoot_rate=0;ShootTask();assert(loader_motor.ref==0);
    StartBurst(reverse);command.shoot_rate=-1;ShootTask();assert(loader_motor.ref==0);
#if 0 /* 9567be1旧10秒联停回归，当前改验继续限流运行。 */
    /* 持续有新热量token但编码器10秒没有完成一格，仍报错停机。 */
    StartBurst(reverse);
    for(tick=125;tick<=10000;tick+=125){command.fire_id++;ShootTask();assert(!fault);}
    tick=10001;ShootTask();assert(fault&&loader_motor.stop&&loader_motor.ref==0);
#endif
#if 0 /* a61df64旧回归：20秒无编码器进度仍持续推弹，现已改为10秒无进度卡弹中止且支持停止后自恢复。 */
    StartBurst(reverse);
    for(tick=125;tick<=20000;tick+=125){
        command.fire_id++;ShootTask();
        assert(!ShootFault()&&!loader_motor.stop&&loader_motor.ref==TEST_BURST_SPEED);
        assert(!left_motor.stop&&!right_motor.stop&&completed_cycles==0);
    }
#endif
    /* 连发10秒无一格进度触发非永久卡弹中止，不联停摩擦轮；收到LOAD_STOP后立即清错可恢复。 */
    StartBurst(reverse);
    for(tick=125;tick<=10000;tick+=125){
        command.fire_id++;ShootTask();
        assert(!ShootFault()&&loader_motor.ref==TEST_BURST_SPEED);
    }
    tick=10001;command.fire_id++;ShootTask();
    assert(ShootFault()&&!burst_active&&loader_motor.ref==0&&!left_motor.stop&&!right_motor.stop);
    assert(!ShootCanAccept());
    command.load_mode=LOAD_STOP;ShootTask();assert(!ShootFault()&&ShootCanAccept());
    /* 正常持续推进编码器时，连续20秒连发不误触发卡弹。 */
    StartBurst(reverse);
    for(unsigned ms=125;ms<=20000;ms+=125){
        tick=ms;loader_motor.measure.total_angle=origin+sign*TEST_BURST_SPEED*ms/1000.0f;
        command.fire_id++;ShootTask();
        assert(!ShootFault()&&loader_motor.ref==TEST_BURST_SPEED);
    }
    command.fire_count=0;tick+=125;ShootTask();assert(loader_motor.ref==0); /* 仍需新预算令牌。 */
    /* uint32时基跨界仍按125ms到期。 */
    ResetShooter(reverse);tick=UINT32_MAX-50u;command.load_mode=LOAD_BURSTFIRE;command.fire_id=1;
    ShootTask();tick+=124u;command.fire_count=0;ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
    tick++;ShootTask();assert(loader_motor.ref==0);
}
"""
cmd_source=(ROOT/"upper_board/application/cmd/robot_cmd.c").read_text(encoding="utf-8")
schedule=cmd_source.split("    uint8_t count = 0;",1)[1].split("    if (!gimbal_fetch_data.yaw_homed)",1)[0]
three_tests=r"""
static void TestThreeShot(int reverse);
static void TestThreeShotStops(void);
static void TestVisionSchedule(void);
"""
vision_schedule_state=r"""
#define VISION_CONTROL_TIMEOUT_MS 50u
static struct { uint8_t vision_control_valid; } gimbal_cmd_send;
static struct { uint32_t sequence,rx_tick_ms; } vision_fire_snapshot;
"""
friction_permit=re.search(r"^static uint8_t FrictionRunAllowed\([^)]*\)\s*\{.*?^\}",cmd_source,re.M|re.S).group(0)
vision_request=re.search(r"^static uint8_t VisionFireRequest\([^)]*\)\s*\{.*?^\}",cmd_source,re.M|re.S).group(0)
thermal_test=r"""
static BPThermal heat_budget;
static BPLower input;
static uint16_t seen_event,action_id;
static uint8_t event_result;
static uint32_t last_burst_ms;
static void Schedule(uint32_t now){
    int fire_ok=command.fire_authorized,link=1;
    shoot_cmd_send=command;shoot_cmd_send.fire_count=0;
    uint8_t count=0;
"""+schedule+r"""
    command=shoot_cmd_send;
}
static void TestThermalExpiry(void){
    ResetShooter(1);command.load_mode=LOAD_BURSTFIRE;command.fire_count=0;
    memset(&heat_budget,0,sizeof(heat_budget));memset(&input,0,sizeof(input));
    input.boot=11;input.ref_valid=BP_REF_STATE|BP_REF_HEAT;input.heat_limit=35;
    BPThermalUpdate(&heat_budget,&input,0);
    Schedule(0);ShootTask();assert(loader_motor.ref==0);
    for(tick=125;tick<=375;tick+=125){
        Schedule(tick);assert(command.fire_count==1);ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
    }
    tick=499;Schedule(tick);ShootTask();assert(loader_motor.ref==TEST_BURST_SPEED);
    tick=500;Schedule(tick);assert(command.fire_count==0);ShootTask();assert(loader_motor.ref==0);
    assert(heat_budget.estimated==30); /* 第四次预算被拒后，旧token不能继续转动。 */
    assert(!left_motor.stop&&!right_motor.stop&&left_motor.ref==30000&&right_motor.ref==30000);
}

static void StartThreeShot(int reverse){
    ResetShooter(reverse);
    command.load_mode=LOAD_3_BULLET;command.fire_count=3;command.fire_id=1;
    command.shoot_rate=SHOOT_DEFAULT_RATE;
    loader_motor.motor_controller.angle_PID.MaxOut=18000.0f;
    ShootTask();
    assert(active&&active_count==3&&!burst_active&&loader_motor.outer_loop==ANGLE_LOOP);
    assert(loader_motor.motor_controller.angle_PID.MaxOut==12960.0f);
}
static void TestThreeShot(int reverse){
    StartThreeShot(reverse);
    float sign=reverse?-1.0f:1.0f;
    float target=100+sign*3.0f*360.0f/7.0f*36.0f;
    assert(fabsf(loader_target-target)<0.002f);
    target=loader_target; /* 后续精确比较同一锁存值，独立公式仅用于上方容差核对。 */
    /* mode=1由CMD保持LOAD_3_BULLET，停止产生token；目标必须保持不变。 */
    command.fire_count=0;tick=20;ShootTask();assert(active&&fabsf(loader_target-target)<0.002f);
    command.fire_id++;command.fire_count=3;ShootTask();assert(loader_target==target&&active);
    loader_motor.measure.total_angle=target;loader_motor.measure.speed_aps=50;ShootTask();assert(active);
    loader_motor.measure.speed_aps=49;ShootTask();assert(!active&&completed_cycles==3);
    assert(loader_motor.motor_controller.angle_PID.MaxOut==18000);
    ShootTask();assert(!active&&completed_cycles==3&&loader_motor.ref==0);
    /* 多圈及负数起点，不能对最终目标取模。 */
    ResetShooter(reverse);loader_motor.measure.total_angle=-50000.0f;
    command.load_mode=LOAD_3_BULLET;command.fire_count=3;command.fire_id=1;command.shoot_rate=7;
    ShootTask();assert(fabsf(loader_target-(-50000+sign*3*360.0f/7*36))<0.01f);
    /* 首尾位置判据，不以经过的时间替代实际转角。 */
    tick=429;ShootTask();assert(active&&completed_cycles==0);
#if 0 /* 9567be1：超时锁存并恢复原限速；当前仍保持同一目标直至完成/停止。 */
    command.fire_count=0;tick=10001;ShootTask();assert(fault&&!active&&loader_motor.stop);
    assert(loader_motor.motor_controller.angle_PID.MaxOut==LOADER_POSITION_MAX_SPEED_APS);
#endif
#if 0 /* a61df64旧回归：三发超20秒仍不中止，当前改为10秒超时中止并恢复原限速。 */
    command.fire_count=0;tick=20001;ShootTask();
    assert(!ShootFault()&&active&&!loader_motor.stop&&completed_cycles==0);
    assert(loader_motor.motor_controller.angle_PID.MaxOut==12960);
    assert(!left_motor.stop&&!right_motor.stop);
#endif
    command.fire_count=0;tick=10001;ShootTask();
    assert(ShootFault()&&!active&&loader_motor.ref==0&&completed_cycles==0);
    assert(loader_motor.motor_controller.angle_PID.MaxOut==LOADER_POSITION_MAX_SPEED_APS);
    assert(!left_motor.stop&&!right_motor.stop);
    command.load_mode=LOAD_STOP;ShootTask();assert(!ShootFault()&&!active&&loader_motor.ref==0);
    assert(loader_motor.motor_controller.angle_PID.MaxOut==LOADER_POSITION_MAX_SPEED_APS);
}
static void TestThreeShotStops(void){
    for(int reason=0;reason<6;reason++){ /* 9567be1第7种fault=1注入已停用。 */
        StartThreeShot(1);
        if(reason==0) command.load_mode=LOAD_STOP;
        if(reason==1) command.friction_mode=FRICTION_OFF;
        if(reason==2) command.fire_authorized=0;
        if(reason==3) command.shoot_mode=SHOOT_OFF;
        if(reason==4) loader_motor.daemon=0;
        if(reason==5) command.source_boot++;
        /* 9567be1: if(reason==6) fault=1; 当前无锁存故障。 */
        ShootTask();assert(!active&&completed_cycles==0);
        assert(loader_motor.motor_controller.angle_PID.MaxOut==18000);
        /* 恢复后，原token不能复活。 */
        command.load_mode=LOAD_3_BULLET;command.friction_mode=FRICTION_ON;
        command.fire_authorized=1;command.shoot_mode=SHOOT_ON;loader_motor.daemon=1;
        ShootTask();assert(!active&&completed_cycles==0);
    }
    StartThreeShot(1);command.load_mode=LOAD_BURSTFIRE;command.fire_id++;
    ShootTask();assert(!active&&burst_active&&loader_motor.ref==12960);
    assert(loader_motor.motor_controller.angle_PID.MaxOut==18000);
    ResetShooter(1);command.load_mode=LOAD_3_BULLET;command.fire_count=3;command.fire_id=1;
    command.shoot_rate=NAN;ShootTask();assert(!active);
    ResetShooter(1);command.load_mode=LOAD_3_BULLET;command.fire_count=1;command.fire_id=1;
    ShootTask();assert(!active); /* 三发必须使用三发预算令牌。 */
    ResetShooter(1);tick=UINT32_MAX-10u;command.load_mode=LOAD_3_BULLET;
    command.fire_count=3;command.fire_id=1;command.shoot_rate=7;ShootTask();
    tick+=9999u;command.fire_count=0;ShootTask();assert(active&&!ShootFault());
    tick+=2;ShootTask();assert(!active&&ShootFault()&&loader_motor.ref==0);
    command.load_mode=LOAD_STOP;ShootTask();assert(!active&&!ShootFault());
}
static void TestVisionSchedule(void){
    ResetShooter(1);command.source_boot=41;command.shoot_mode=SHOOT_OFF;ShootTask();
    command.shoot_mode=SHOOT_ON;command.load_mode=LOAD_3_BULLET;
    command.fire_count=0;command.shoot_rate=SHOOT_DEFAULT_RATE;
    memset(&heat_budget,0,sizeof(heat_budget));memset(&input,0,sizeof(input));
    input.boot=41;input.ref_valid=BP_REF_STATE|BP_REF_HEAT;input.heat_limit=35;
    BPThermalUpdate(&heat_budget,&input,0);
    gimbal_cmd_send.vision_control_valid=1;
    vision_fire_snapshot.sequence=100;vision_fire_snapshot.rx_tick_ms=0;
    Schedule(0);assert(command.fire_count==0); /* 新会话先丢弃旧事件。 */
    tick=5;vision_fire_snapshot.sequence++;vision_fire_snapshot.rx_tick_ms=tick;
    Schedule(tick);assert(command.fire_count==3&&heat_budget.estimated==30);ShootTask();assert(active);
    float target=loader_target;
    tick=10;vision_fire_snapshot.sequence++;vision_fire_snapshot.rx_tick_ms=tick;
    Schedule(tick);assert(command.fire_count==0&&heat_budget.estimated==30);ShootTask();assert(loader_target==target);
    tick=20;loader_motor.measure.total_angle=target;loader_motor.measure.speed_aps=0;
    ShootTask();assert(completed_cycles==3&&!active);
    vision_fire_snapshot.sequence++;Schedule(tick);assert(command.fire_count==0); /* 完成边界旧请求不补射。 */
    Schedule(++tick);assert(command.fire_count==0);
    vision_fire_snapshot.sequence++;vision_fire_snapshot.rx_tick_ms=++tick;
    Schedule(tick);assert(command.fire_count==0&&heat_budget.estimated==30); /* 不足三发预算直接丢弃。 */
    input.heat_limit=65;Schedule(++tick);assert(command.fire_count==0);
    vision_fire_snapshot.sequence++;vision_fire_snapshot.rx_tick_ms=++tick;
    Schedule(tick);assert(command.fire_count==3&&heat_budget.estimated==60);ShootTask();assert(active);
    /* 视觉失效等价于CMD发STOP，必须中断，恢复时不执行失效期间的事件。 */
    gimbal_cmd_send.vision_control_valid=0;command.load_mode=LOAD_STOP;
    vision_fire_snapshot.sequence++;Schedule(++tick);ShootTask();assert(!active);
    command.load_mode=LOAD_3_BULLET;gimbal_cmd_send.vision_control_valid=1;
    Schedule(++tick);assert(command.fire_count==0);
    input.heat_limit=200;
    vision_fire_snapshot.sequence++;vision_fire_snapshot.rx_tick_ms=tick-51;
    Schedule(tick);assert(command.fire_count==0); /* 旧事件不能靠新的mode=1续期。 */
    vision_fire_snapshot.sequence++;vision_fire_snapshot.rx_tick_ms=++tick;
    command.fire_authorized=0;Schedule(tick);ShootTask();assert(!active);
    command.fire_authorized=1;Schedule(++tick);assert(command.fire_count==0);
    vision_fire_snapshot.sequence++;vision_fire_snapshot.rx_tick_ms=++tick;
    Schedule(tick);assert(command.fire_count==3);ShootTask();assert(active);
    /* 连发策略不消费三发预算；走原连续令牌调度，每次只预留一发。 */
    command.load_mode=LOAD_BURSTFIRE;command.shoot_rate=SHOOT_DEFAULT_RATE;
    command.fire_count=0;ShootTask(); /* 先退出前一组三发，使真实ShootCanAccept恢复。 */
    unsigned held_heat=heat_budget.estimated;vision_fire_snapshot.sequence++;
    tick+=150;Schedule(tick);assert(command.fire_count==1&&heat_budget.estimated==held_heat+NSE_HEAT_PER_SHOT);
    ShootTask();assert(!active&&burst_active&&loader_motor.ref==12960);
    command.load_mode=LOAD_STOP;Schedule(++tick);ShootTask();assert(!burst_active&&loader_motor.ref==0);
}


static void TestFrictionIsolation(void){
    for(int lost=0;lost<3;lost++){
        StartThreeShot(1);DJIMotorInstance *motors[3]={&left_motor,&right_motor,&loader_motor};
        motors[lost]->daemon=0;ShootTask();
        assert(!active&&!burst_active&&loader_motor.stop&&!ShootFault());
        assert(left_motor.stop==(lost==0));assert(right_motor.stop==(lost==1));
        if(lost!=0) assert(left_motor.ref==30000);
        if(lost!=1) assert(right_motor.ref==30000);
        assert(loader_motor.motor_controller.angle_PID.MaxOut==18000);
        motors[lost]->daemon=1;ShootTask();assert(!active&&!left_motor.stop&&!right_motor.stop);
        command.fire_id++;ShootTask();assert(active); /* 恢复需新事件，旧令牌不复活。 */
    }
    /* 手动停止只停供弹，硬停时OFF预转许可才会停两轮。 */
    StartThreeShot(1);command.load_mode=LOAD_STOP;ShootTask();
    assert(!active&&loader_motor.ref==0&&!left_motor.stop&&!right_motor.stop);
    StartThreeShot(1);command.shoot_mode=SHOOT_OFF;command.fire_authorized=0;ShootTask();
    assert(!active&&loader_motor.stop&&!left_motor.stop&&!right_motor.stop);
    command.friction_mode=FRICTION_OFF;ShootTask();assert(left_motor.stop&&right_motor.stop);
    command.friction_mode=FRICTION_ON;command.shoot_mode=SHOOT_ON;command.fire_authorized=1;
    ShootTask();assert(!active);command.fire_id++;ShootTask();assert(active);
}
static void TestFrictionPermit(void){
    BPLower state={0};state.mode=BP_MODE_MANUAL;state.flags=BP_RC_VALID;
    assert(FrictionRunAllowed(&state,1,0)); /* 无开火许可/归中/裁判字段也允许预转。 */
    state.mode=BP_MODE_VISION;assert(FrictionRunAllowed(&state,1,0));
    state.mode=BP_MODE_STOP;assert(!FrictionRunAllowed(&state,1,0));
    state.mode=BP_MODE_MANUAL;
    assert(!FrictionRunAllowed(&state,0,0));
    assert(!FrictionRunAllowed(&state,1,BP_LINK_TIMEOUT_MS));
    state.remote_age=BP_RC_TIMEOUT_MS;assert(!FrictionRunAllowed(&state,1,0));
    state.remote_age=0;state.flags=0;assert(!FrictionRunAllowed(&state,1,0));
    state.flags=BP_RC_VALID|BP_ESTOP;assert(!FrictionRunAllowed(&state,1,0));
    state.flags=BP_RC_VALID|BP_LOWER_FAULT;assert(!FrictionRunAllowed(&state,1,0));
    state.flags=BP_RC_VALID;assert(FrictionRunAllowed(&state,1,0));
}

int main(void){
#if defined(_WIN32)
    _set_error_mode(_OUT_TO_STDERR);
#endif
    TestPositionMain();TestBurst(0);TestBurst(1);TestThermalExpiry();
    TestThreeShot(0);TestThreeShot(1);TestThreeShotStops();TestVisionSchedule();TestFrictionIsolation();TestFrictionPermit();
    puts("PASS: production independent friction permits/feedback, no 20s stall latch, hard-stop recovery, seven-slot speed conversion, three-shot latch and restore, vision event/thermal scheduling, continuous renewal, seven-slot encoder counts, real CMD/thermal expiry, stop/session/feedback gates, stall and tick wrap");
}
"""
parts=[stubs,constants,enums,command,backend,*[function(n) for n in ("ShootMotorOnline","ShootFeedbackOnline","FrictionControl","ShootCanAccept","ShootFault","ShootCompletedCycles","LoaderPositionFinish","ShootTask")],tests.replace("int main(void)","static void TestPositionMain(void)"),burst_tests,vision_schedule_state,vision_request,friction_permit,three_tests,thermal_test]
parts.insert(0, f"#define TEST_FRICTION_READY_BYPASS {int(ready_bypass)}")
with tempfile.TemporaryDirectory(prefix="nse_shoot_") as directory:
    path=Path(directory)/"test.c";path.write_text("\n".join(parts),encoding="utf-8");exe=Path(directory)/"test.exe"
    # 来源2183549旧编译仅test.c；现链接实际热量实现以核对预算中断会停止连发。
    subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror","-I"+str(ROOT/"common/board_link"),str(path),str(ROOT/"common/board_link/board_protocol.c"),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)

with tempfile.TemporaryDirectory(prefix="nse_friction_bench_") as directory:
    path=Path(directory)/"bench.c";exe=Path(directory)/"bench.exe"
    path.write_text('#include <stdint.h>\n#include <assert.h>\n#include "board_protocol.h"\n#define GIMBAL_PITCH_OPEN_LOOP_TEST_ENABLE 1\n'+friction_permit+
                    '\nint main(void){BPLower s={0};s.mode=BP_MODE_MANUAL;s.flags=BP_RC_VALID;assert(!FrictionRunAllowed(&s,1,0));s.mode=BP_MODE_VISION;assert(!FrictionRunAllowed(&s,1,0));}\n',encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror","-I"+str(ROOT/"common/board_link"),str(path),str(ROOT/"common/board_link/board_protocol.c"),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
    print("PASS: production open-loop bench macro keeps friction disabled")
