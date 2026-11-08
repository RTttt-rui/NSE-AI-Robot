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
static int DaemonIsOnline(DaemonInstance *d) { return d && d->online; }
#define CANTransmit(sender, timeout) ((void)(sender), (void)(timeout))
'''
state = r'''
static DJIMotorInstance motor, *dji_motor_instance[] = {&motor};
static const size_t idx=1;
static CANInstance sender_assignment[6];
static uint8_t sender_enable_flag[6]={1};
static int command(void) {
    return (int16_t)((uint16_t)sender_assignment[0].tx_buff[0]<<8 |
                     sender_assignment[0].tx_buff[1]);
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
    puts("PASS: production lower motor stop/reset, stale feedback and final CAN bounds");
}
'''
parts = [stubs, read("modules/algorithm/controller.h"),
         read("modules/motor/motor_def.h"), read("modules/motor/DJImotor/dji_motor.h"),
         read("modules/algorithm/controller.c"), state]
parts += [function(name) for name in ("DJIMotorStop", "DJIMotorEnable", "DJIMotorControl", "DJIMotorTransmit")]
parts.append(tests)
with tempfile.TemporaryDirectory(prefix="nse_lower_motor_") as directory:
    cfile=Path(directory)/"motor.c";exe=Path(directory)/"motor.exe"
    cfile.write_text("\n".join(parts),encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",
                    str(cfile),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
