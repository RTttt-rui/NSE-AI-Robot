"""编译真实下板JScope发送器与导航/底盘映射，校验统一11通道、采样与互斥配置。"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOWER = ROOT / "NSE-AI-Roboat"
BSP = LOWER / "bsp/jscope"
CHASSIS = LOWER / "application/chassis"
NAV = LOWER / "modules/navigation"

HEADERS = {
    "SEGGER_RTT.h": "#pragma once\n#define SEGGER_RTT_MODE_NO_BLOCK_SKIP 0\nint SEGGER_RTT_ConfigUpBuffer(unsigned,const char*,void*,unsigned,unsigned);\nunsigned SEGGER_RTT_Write(unsigned,const void*,unsigned);\n",
    "bsp_dwt.h": "#pragma once\n#include <stdint.h>\nuint64_t DWT_GetTimeline_us(void);\n",
    "main.h": "#pragma once\n#include <stdint.h>\ntypedef struct { int index; } UART_HandleTypeDef;\n",
    "usart.h": '#pragma once\n#include "main.h"\n',
    "FreeRTOS.h": "#pragma once\n",
    "task.h": "#pragma once\nvoid EnterCritical(void);\nvoid ExitCritical(void);\n#define taskENTER_CRITICAL() EnterCritical()\n#define taskEXIT_CRITICAL() ExitCritical()\n",
    "dji_motor.h": r'''
#pragma once
#include <stdint.h>
typedef struct {
    struct { struct { float Err,Output; } speed_PID; } motor_controller;
    struct { float target_current; } runtime;
    struct { int16_t real_current; } measure;
    float output_current;
} DJIMotorInstance;
''',
}
MAIN = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bsp_jscope.h"
#include "chassis_jscope.h"
#include "chassis.h"
#include "chassis_power_adapter.h"
#include "navigation_usart.h"
ChassisVelocityDebug_s chassis_velocity_debug;
static DJIMotorInstance motors[4];
DJIMotorInstance *motor_lf=&motors[0],*motor_rf=&motors[1],*motor_lb=&motors[2],*motor_rb=&motors[3];
static Navigation_Debug_s nav;
static ChassisPowerAdapterDebug_s power;
static unsigned locks, calls;
static uint8_t packet[48];
static int fail_init=1,skip;
uint64_t DWT_GetTimeline_us(void) { return 0x12345678ULL; }
void EnterCritical(void) { assert(locks==0);locks++; }
void ExitCritical(void) { assert(locks==1);locks--; }
void NavigationUSARTGetDebug(Navigation_Debug_s *out) { *out=nav; }
const ChassisPowerAdapterDebug_s *ChassisPowerAdapter_GetDebug(void) { return &power; }
void ChassisPowerAdapter_GetSnapshot(ChassisPowerAdapterDebug_s *out) { *out=power; }
int SEGGER_RTT_ConfigUpBuffer(unsigned channel,const char *name,void *buffer,unsigned size,unsigned flags) {
    assert(channel==1 && buffer && size==8192 && flags==0);
    unsigned fields=0;for(const char *p=name;*p;p++)if(*p=='f')fields++;
    assert(fields==11 && strncmp(name,"JScope_t4",9)==0);
    return fail_init?-1:0;
}
unsigned SEGGER_RTT_Write(unsigned channel,const void *data,unsigned size) {
    calls++;assert(channel==1 && size==48 && locks==0);
    if(skip)return 0;
    memcpy(packet,data,48);return size;
}
static float channel(unsigned i) { float v;memcpy(&v,packet+4+4*i,4);return v; }
static void near(unsigned i,float expected) { assert(fabsf(channel(i)-expected)<.001f); }
#if CHASSIS_JSCOPE_ENABLE
static void sample(void) {
    unsigned before=calls;
    for(unsigned i=1;i<RTT_MONITOR_SAMPLE_DIVIDER;i++) {ChassisJScopeSample();assert(calls==before);}
    ChassisJScopeSample();assert(calls==before+1);
}
#endif
int main(void) {
    float signals[11];for(unsigned i=0;i<11;i++)signals[i]=(float)i+.25f;
    assert(JScopeSendSample(42,signals)==0 && calls==0);
    assert(jscope_stats.init_errors==1 && jscope_stats.dropped==1);
    fail_init=0;assert(JScopeSendSample(UINT32_MAX,signals)==48);
    uint32_t stamp;memcpy(&stamp,packet,4);assert(stamp==UINT32_MAX);
    for(unsigned i=0;i<11;i++)near(i,signals[i]);
    uint8_t previous[48];memcpy(previous,packet,48);skip=1;
    assert(JScopeSendSample(0,signals)==0 && memcmp(previous,packet,48)==0);
    skip=0;assert(JScopeSend4(1,2,3,4)==48);
    for(unsigned i=0;i<11;i++)near(i,i<4?(float)i+1:0);
#if CHASSIS_JSCOPE_ENABLE
    nav.command.vx=1;nav.command.vy=-.2f;nav.command.status=NAVIGATION_STATUS_OK;
    nav.command.error_count=9;nav.command.frame_count=30;nav.online=1;nav.has_valid_frame=1;
    nav.age_ms=13;nav.interval_ms=33;
    chassis_velocity_debug.body=(ChassisBodyVelocity_s){-800,150,0};chassis_velocity_debug.valid=1;
    power.predict_power_w=105;power.power_limit_w=100;
    for(unsigned i=0;i<4;i++) {
        power.motor[i].motor_target_speed_aps=1000+(float)i*100;
        power.motor[i].actual_speed_aps=900+(float)i*100;
        power.motor[i].power_budget_w=24.5f;
        power.motor[i].predict_power_w=30;power.motor[i].predict_power_after_w=24.5f;
        motors[i].motor_controller.speed_PID.Err=100;motors[i].motor_controller.speed_PID.Output=4000;
        motors[i].runtime.target_current=3000;motors[i].output_current=2500;motors[i].measure.real_current=2400;
    }
    ChassisJScopeCommand_s command={-1000,200,0,1,1,1,1};
    ChassisJScopeUpdateCommand(NULL);ChassisJScopeUpdateCommand(&command);sample();
    memcpy(&stamp,packet,4);assert(stamp==0x12345678);
    near(10,1+16+32+128+256+512+1024);
#if RTT_MONITOR_MODE == RTT_MONITOR_NAVIGATION
    near(0,1);near(1,-.2f);near(2,1);near(3,-.2f);near(4,.8f);near(5,-.15f);
    near(6,13);near(7,33);near(8,9);near(9,105);
    command.zero_force=1;ChassisJScopeUpdateCommand(&command);
    nav.has_valid_frame=0;chassis_velocity_debug.valid=0;sample();
    near(2,0);near(3,0);near(4,0);near(5,0);near(6,-1);
#elif RTT_MONITOR_MODE == RTT_MONITOR_CHASSIS_WHEEL
    near(0,1000+RTT_MONITOR_WHEEL*100);near(1,900+RTT_MONITOR_WHEEL*100);
    near(2,100);near(3,4000);near(4,3000);near(5,2500);near(6,2400);
    near(7,24.5f);near(8,30);near(9,24.5f);
#elif RTT_MONITOR_MODE == RTT_MONITOR_CHASSIS_ALL
    for(unsigned i=0;i<4;i++){near(2*i,1000+(float)i*100);near(2*i+1,900+(float)i*100);}
    near(8,105);near(9,100);
#else
    near(0,1);near(1,-.2f);near(2,1);near(3,-.2f);near(4,13);near(5,33);
    near(6,30);near(7,9);near(8,NAVIGATION_STATUS_OK);near(9,1);
    nav.command.status=NAVIGATION_STATUS_CHECKSUM_ERROR;nav.command.error_count=10;
    command.vx_mm_s=command.vy_mm_s=0;ChassisJScopeUpdateCommand(&command);sample();
    near(0,1);near(2,0);near(7,10);near(8,NAVIGATION_STATUS_CHECKSUM_ERROR);
#endif
    assert(locks==0);
#endif
    printf("PASS: lower RTT mode %d, 48-byte/11-float frames, drops, padding and diagnostic mapping\n",RTT_MONITOR_MODE);
}
'''

with tempfile.TemporaryDirectory(prefix="nse_rtt_monitor_") as directory:
    temp = Path(directory)
    for name, content in HEADERS.items():
        (temp / name).write_text(content, encoding="utf-8")
    (temp / "test.c").write_text(MAIN, encoding="utf-8")
    for mode in range(6):
        for wheel in (range(4) if mode == 2 else (0,)):
            exe = temp / "test.exe"
            subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                            f"-DRTT_MONITOR_MODE={mode}", f"-DRTT_MONITOR_WHEEL={wheel}",
                            "-I"+str(temp), "-I"+str(BSP), "-I"+str(CHASSIS), "-I"+str(NAV),
                            str(temp/"test.c"), str(BSP/"bsp_jscope.c"), str(CHASSIS/"chassis_jscope.c"),
                            "-lm", "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)
