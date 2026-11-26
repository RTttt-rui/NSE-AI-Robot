"""运行下板真实PID及电机控制函数，验证停机、反馈失效与发送边界。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / "NSE-AI-Roboat"


def read(path):
    text = (ROOT / path).read_text(encoding="utf-8")
    # 只提取活动实现；历史快照仍由固件编译器验证预处理语法。
    text = text.split("/* 稳定性改造前完整实现")[0]
    return re.sub(r"^#include[^\n]*", "", text, flags=re.M)


driver = read("modules/motor/DJImotor/dji_motor.c")
chassis_source = (ROOT / "application/chassis/chassis.c").read_text(encoding="utf-8")
definitions = (ROOT / "application/robot_def.h").read_text(encoding="utf-8")
limit_config = re.search(r"^#define CHASSIS_MOTOR_CURRENT_LIMIT_RAW[^\n]*", definitions, re.M).group(0)
# 提取真实四轮初始化参数，确保测试和固件两环的输出上限相同。
speed_config = re.search(r"\.speed_PID\s*=\s*\{([^}]+)\}", chassis_source).group(1)
current_config = re.search(r"\.current_PID\s*=\s*\{([^}]+)\}", chassis_source).group(1)


def function(name):
    return re.search(r"^void " + name + r"\([^\n]*\)\s*\{.*?^\}",
                     driver, re.M | re.S).group(0)


stubs = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
typedef struct { void *can_handle; uint32_t tx_id; } CAN_Init_Config_s;
typedef struct { uint8_t tx_buff[8]; } CANInstance;
typedef struct { int online; } DaemonInstance;
static float DWT_GetDeltaT(uint32_t *p) { *p += 1000; return .001f; }
static void (*control_hook)(void);
static int DaemonIsOnline(DaemonInstance *d) {
    if(control_hook){void(*hook)(void)=control_hook;control_hook=NULL;hook();}
    return d && d->online;
}
static uint32_t test_primask;
static uint32_t __get_PRIMASK(void){return test_primask;}
static void __disable_irq(void){test_primask=1;}
static void __set_PRIMASK(uint32_t mask){test_primask=mask;}
#define CANTransmit(sender, timeout) ((void)(sender), (void)(timeout))
'''
state = r'''
/* d8132b8旧状态仅有一个实例；现可在最后场景扩展为真实四轮周期。 */
static DJIMotorInstance motor,extra[3],*dji_motor_instance[] = {&motor,&extra[0],&extra[1],&extra[2]};
static size_t idx=1;
static CANInstance sender_assignment[6];
static uint8_t sender_enable_flag[6]={1};
static int command(void) {
    return (int16_t)((uint16_t)sender_assignment[0].tx_buff[0]<<8 |
                     sender_assignment[0].tx_buff[1]);
}
static void ReplaceCycleTargets(void) {
    for(unsigned i=0;i<4;i++)dji_motor_instance[i]->motor_controller.pid_ref=2000+(float)i;
}
'''
tests = r'''
int main(void) {
    DaemonInstance daemon={1};
    motor.daemon=&daemon;motor.feed_cnt=1;motor.motor_type=M3508;
    motor.motor_settings.close_loop_type=SPEED_LOOP;
    motor.motor_settings.outer_loop_type=SPEED_LOOP;
    PID_Init_Config_s cfg={.Kp=1,.Ki=1,.MaxOut=10000};
    PIDInit(&motor.motor_controller.speed_PID,&cfg);
    motor.motor_controller.pid_ref=100;
    DJIMotorEnable(&motor);DJIMotorControl();assert(motor.output_current>0);
    assert(motor.motor_controller.speed_PID.Iout>0);
    DJIMotorStop(&motor);
    assert(motor.motor_controller.speed_PID.Iout==0);
    assert(motor.motor_controller.speed_PID.Kp==1);
    for(unsigned i=0;i<1000;i++)DJIMotorControl();
    assert(motor.output_current==0 && motor.motor_controller.speed_PID.Iout==0);
    DJIMotorTransmit();assert(command()==0);
    DJIMotorEnable(&motor);daemon.online=0;DJIMotorControl();
    assert(motor.output_current==0 && motor.runtime.target_current==0);
    daemon.online=1;motor.feed_cnt=0;DJIMotorControl();assert(motor.output_current==0);
    motor.feed_cnt=1;DJIMotorControl();assert(motor.output_current>0);
    const float values[]={NAN,INFINITY,-INFINITY,1e20f,-1e20f,123};
    const int expected[]={0,0,0,16384,-16384,123};
    for(unsigned i=0;i<6;i++) {
        motor.output_current=values[i];DJIMotorTransmit();assert(command()==expected[i]);
    }
    motor.motor_type=GM6020;motor.output_current=1e20f;
    DJIMotorTransmit();assert(command()==30000);
    DJIMotorStop(&motor);motor.output_current=1000;
    DJIMotorTransmit();assert(command()==0);
    // 来源e4bc9eb旧回归验证放宽后的±16384；现验证降额后的±10000，串级和方向保持。
    motor.motor_type=M3508;motor.motor_settings.close_loop_type=SPEED_LOOP|CURRENT_LOOP;
    motor.motor_settings.outer_loop_type=SPEED_LOOP;
    motor.motor_settings.motor_reverse_flag=MOTOR_DIRECTION_REVERSE;
    PIDInit(&motor.motor_controller.speed_PID,&chassis_speed_config);
    PIDInit(&motor.motor_controller.current_PID,&chassis_current_config);
    motor.measure.speed_aps=0;motor.measure.real_current=0;
    DJIMotorEnable(&motor);
    for(unsigned i=0;i<2;i++) {
        motor.motor_controller.pid_ref=i?100000:-100000;
        DJIMotorControl();DJIMotorTransmit();assert(command()==(i?-10000:10000));
    }
    motor.motor_controller.pid_ref=-10263.606f;DJIMotorControl();
    assert(motor.motor_controller.pid_ref==-10263.606f); // 1m/s目标没有被误当成电流码钳位。
    daemon.online=0;DJIMotorControl();DJIMotorTransmit();assert(command()==0);
    daemon.online=1;DJIMotorStop(&motor);DJIMotorControl();DJIMotorTransmit();assert(command()==0);
    // PID第一轮检查反馈时模拟CMD切入发布新组。当前周期必须四轮都执行旧组，下周期才执行新组。
    idx=4;
    for(unsigned i=0;i<4;i++) {
        DJIMotorInstance *m=dji_motor_instance[i];m->daemon=&daemon;m->feed_cnt=1;
        m->motor_settings.close_loop_type=SPEED_LOOP;m->motor_settings.outer_loop_type=SPEED_LOOP;
        m->motor_settings.motor_reverse_flag=MOTOR_DIRECTION_NORMAL;
        cfg=(PID_Init_Config_s){.Kp=1,.MaxOut=20000};PIDInit(&m->motor_controller.speed_PID,&cfg);
        m->motor_controller.pid_ref=100+(float)i;DJIMotorEnable(m);
    }
    control_hook=ReplaceCycleTargets;DJIMotorControl();
    for(unsigned i=0;i<4;i++)assert(dji_motor_instance[i]->motor_controller.speed_PID.Ref==100+(float)i);
    DJIMotorControl();
    for(unsigned i=0;i<4;i++)assert(dji_motor_instance[i]->motor_controller.speed_PID.Ref==2000+(float)i);
    puts("PASS: production lower motor stop/reset, stale feedback and final CAN bounds");
}
'''
parts = [stubs, read("modules/algorithm/controller.h"),
         read("modules/motor/motor_def.h"), read("modules/motor/DJImotor/dji_motor.h"),
         read("modules/algorithm/controller.c"), limit_config,
         "static PID_Init_Config_s chassis_speed_config={" + speed_config + "};",
         "static PID_Init_Config_s chassis_current_config={" + current_config + "};", state]
parts += [function(name) for name in ("DJIMotorStop", "DJIMotorEnable", "DJIMotorControl", "DJIMotorTransmit")]
parts.append(tests)
with tempfile.TemporaryDirectory(prefix="nse_lower_motor_") as directory:
    cfile=Path(directory)/"motor.c";exe=Path(directory)/"motor.exe"
    cfile.write_text("\n".join(parts),encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
                    str(cfile),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
