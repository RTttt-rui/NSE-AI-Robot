"""编译真实导航模块，离线验证假裁判时序、UART帧和宏关闭兼容；不连接硬件。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOWER = ROOT / "NSE-AI-Roboat"
NAV = LOWER / "modules/navigation"
definitions = (LOWER / "application/robot_def.h").read_text(encoding="utf-8")
# 直接提取生产配置区，验证默认1及命令行覆盖0，而非在测试内复制默认值。
config = re.search(
    r"#ifndef NAVIGATION_FAKE_REFEREE_ENABLE\n.*?#endif\n"
    r"#if NAVIGATION_FAKE_REFEREE_ENABLE != 0.*?\n#endif",
    definitions, re.S,
).group(0)
yaw_limit = re.search(r"^#define CHASSIS_FOLLOW_MAX_WZ_DEG_S[^\n]*", definitions, re.M).group(0)

# 只替代硬件/RTOS边界；NavigationUSARTInit、发送任务、选择器和编码器均为真实源码。
headers = {
    "main.h": '#pragma once\n#include "bsp_usart.h"\n',
    "usart.h": '#pragma once\n#include "bsp_usart.h"\n',
    "bsp_usart.h": r'''
#pragma once
#include <stdint.h>
typedef struct { int index; } UART_HandleTypeDef;
typedef struct {
    UART_HandleTypeDef *usart_handle;
    uint16_t recv_len;
    uint8_t recv_buff[256];
} USARTInstance;
typedef struct {
    void (*module_callback)(void);
    UART_HandleTypeDef *usart_handle;
    uint16_t recv_buff_size;
} USART_Init_Config_s;
USARTInstance *USARTRegister(USART_Init_Config_s *config);
void USARTServiceInit(USARTInstance *instance);
uint32_t HAL_GetTick(void);
int HAL_UART_Transmit(UART_HandleTypeDef *handle, uint8_t *bytes, uint16_t size, uint32_t timeout);
''',
    "rm_referee.h": r'''
#pragma once
#include "navigation_usart.h"
uint8_t RefereeGetNavigationStatus(Navigation_Referee_Status_s *status);
''',
    "runtime_support.h": '#pragma once\nvoid NSECheckTask(void *task);\n',
    "task.h": r'''
#pragma once
void EnterCritical(void);
void ExitCritical(void);
#define taskENTER_CRITICAL() EnterCritical()
#define taskEXIT_CRITICAL() ExitCritical()
''',
    "cmsis_os.h": r'''
#pragma once
void osDelay(unsigned milliseconds);
void *osThreadCreate(void (*function)(void const *), void *argument);
#define osThreadDef(name, function, priority, count, stack) \
    void (*thread_##name)(void const *) = function
#define osThread(name) thread_##name
''',
}

test = r'''
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>

/* 单线程主机用计数器验证锁已配对，UART发送与真实裁判读取均不占用模拟临界区。 */
static unsigned critical_depth, sent_count, registrations, real_reads;
static uint32_t tick, started_at;
static uint8_t real_valid;
static uint8_t captured[NAVIGATION_REFEREE_FRAME_SIZE];
static USARTInstance uart;
static DaemonInstance daemon = {1};
static UART_HandleTypeDef handle = {1};
static jmp_buf task_iteration;
static const Navigation_Referee_Status_s real_status = {
    .hp=123.0f, .is_recover=0, .self_status=0, .zone_status=7, .is_defence=1
};

void EnterCritical(void) { assert(critical_depth==0); ++critical_depth; }
void ExitCritical(void) { assert(critical_depth==1); --critical_depth; }
uint32_t HAL_GetTick(void) { return tick; }
USARTInstance *USARTRegister(USART_Init_Config_s *config) {
    assert(config->usart_handle==&handle && config->recv_buff_size==64);
    assert(config->module_callback!=NULL); ++registrations;
    uart.usart_handle=config->usart_handle; return &uart;
}
void USARTServiceInit(USARTInstance *instance) { assert(instance==&uart); }
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config) {
    assert(config->reload_count==10 && config->callback!=NULL); return &daemon;
}
void DaemonReload(DaemonInstance *instance) { assert(instance==&daemon); }
uint8_t DaemonIsOnline(DaemonInstance *instance) { return instance && instance->online; }
void *osThreadCreate(void (*function)(void const *), void *argument) {
    assert(function==NavigationRefereeTxTask && argument==NULL); return &uart;
}
void NSECheckTask(void *task) { assert(task!=NULL); }
void osDelay(unsigned milliseconds) {
    assert(milliseconds==100 && critical_depth==0); longjmp(task_iteration,1);
}
int HAL_UART_Transmit(UART_HandleTypeDef *port,uint8_t *bytes,uint16_t size,uint32_t timeout) {
    assert(port==&handle && size==26 && timeout==10 && critical_depth==0);
    memcpy(captured,bytes,size); ++sent_count; return 0;
}
uint8_t RefereeGetNavigationStatus(Navigation_Referee_Status_s *status) {
    assert(critical_depth==0); ++real_reads;
    if (!real_valid) return 0;
    *status=real_status; return 1;
}

/* 每次只运行真实发送任务的一轮，通过RTOS延时边界返回，检查是否实际产生UART发送。 */
static void transmit_once(void) {
    if (setjmp(task_iteration)==0) NavigationRefereeTxTask(NULL);
    assert(critical_depth==0);
}
static void near(float actual,float expected) { assert(fabsf(actual-expected)<0.001f); }
static void assert_frame(float hp,uint8_t recover,uint8_t self,uint8_t zone,uint8_t defence) {
    uint8_t expected[26]={0xff}; uint32_t bits;
    expected[14]=recover; expected[15]=self; expected[16]=zone; expected[17]=defence;
    memcpy(&bits,&hp,sizeof(bits));
    for (unsigned i=0;i<4;++i) expected[18+i]=(uint8_t)(bits>>(8*i));
    assert(memcmp(captured,expected,sizeof(expected))==0); // 包括所有保留字节和小端float32。
}
static void assert_real(void) {
    Navigation_Referee_Status_s status;
    unsigned before=sent_count;
    assert(NavigationGetRefereeTxStatus(&status)==real_valid);
    if (real_valid) {
        near(status.hp,123); assert(status.self_status==0 && status.is_recover==0);
        assert(status.zone_status==7 && status.is_defence==1);
    }
    transmit_once();
    assert(sent_count==before+real_valid);
    if (real_valid) assert_frame(123,0,0,7,1);
}
static void start_at(uint32_t now) {
    tick=started_at=now;
    NavigationSetRefereeSimulationActive(0,tick);
    NavigationSetRefereeSimulationActive(1,tick);
}

static void check_navigation_diagnostics(void) {
    Navigation_Debug_s debug;
    NavigationUSARTGetDebug(NULL);
    NavigationUSARTGetDebug(&debug);assert(!debug.has_valid_frame && debug.age_ms==UINT32_MAX);
    // 固定协议帧vx=1、vy=vz=0，前13字节累加0x164；使用真实拆包解析入口。
    uint8_t frame[15]={0xa5,0,0,0x80,0x3f,0,0,0,0,0,0,0,0,0x64,1};
    tick=0;memcpy(uart.recv_buff,frame,7);uart.recv_len=7;NavigationRxCallback();
    NavigationUSARTGetDebug(&debug);assert(!debug.has_valid_frame);
    memcpy(uart.recv_buff,frame+7,8);uart.recv_len=8;NavigationRxCallback();
    NavigationUSARTGetDebug(&debug);assert(debug.has_valid_frame && debug.last_valid_ms==0);
    near(debug.command.vx,1);assert(debug.age_ms==0 && debug.command.frame_count==1);
    tick=33;memcpy(uart.recv_buff,frame,15);uart.recv_len=15;NavigationRxCallback();
    tick=38;NavigationUSARTGetDebug(&debug);assert(debug.age_ms==5 && debug.interval_ms==33);
    frame[14]^=1;memcpy(uart.recv_buff,frame,15);NavigationRxCallback();
    NavigationUSARTGetDebug(&debug);assert(debug.command.status==NAVIGATION_STATUS_CHECKSUM_ERROR);
    near(debug.command.vx,1);assert(debug.command.error_count==1 && debug.last_valid_ms==33);
    frame[14]^=1;tick=66;memcpy(uart.recv_buff,frame,15);NavigationRxCallback();
    NavigationUSARTGetDebug(&debug);assert(debug.interval_ms==33 && debug.command.frame_count==3);
    tick=170;daemon.online=0;NavigationLostCallback(NULL);NavigationUSARTGetDebug(&debug);
    assert(!debug.online && debug.command.status==NAVIGATION_STATUS_TIMEOUT);
    near(debug.command.vx,1);assert(debug.age_ms==104 && debug.command.error_count==1);
    tick=UINT32_MAX-10u;memcpy(uart.recv_buff,frame,15);NavigationRxCallback();
    tick=22;NavigationUSARTGetDebug(&debug);assert(debug.age_ms==33);
    assert(critical_depth==0);
    puts("PASS: real navigation read-only diagnostics, 30Hz interval, split RX, bad checksum, timeout retention and clock wrap");
}

static void check_navigation_continuity(void) {
    uint8_t frame[15]={0xa5,0,0,0x80,0x3f,0,0,0,0,0,0,0,0,0x64,1};
    Navigation_Ctrl_s command;Navigation_Debug_s debug;
    tick=1000;memcpy(uart.recv_buff,frame,15);uart.recv_len=15;NavigationRxCallback();
    assert(!NavigationUSARTGetCommand(NULL));
    for(unsigned n=0;n<300;n++) {
        uint32_t start=tick;unsigned interval=n%3==2?34:33;
        for(unsigned age=0;age<interval;age+=5) {
            tick=start+age;assert(NavigationUSARTGetCommand(&command));near(command.vx,1);
        }
        tick=start+interval;NavigationRxCallback();
    }
    uint32_t received=tick;NavigationUSARTGetDebug(&debug);
    uint32_t seq=debug.command.frame_count,errors=debug.command.error_count,timeouts=debug.timeout_count;
    tick=received+20;uart.recv_buff[14]^=1;NavigationRxCallback();
    assert(NavigationUSARTGetCommand(&command));near(command.vx,1);
    assert(command.status==NAVIGATION_STATUS_CHECKSUM_ERROR && command.error_count==errors+1);
    assert(command.frame_count==seq);
    tick=received+99;assert(NavigationUSARTGetCommand(&command));
    tick=received+100;assert(!NavigationUSARTGetCommand(&command));near(command.vx,0);near(command.vy,0);
    NavigationUSARTGetDebug(&debug);assert(debug.timeout_count==timeouts+1 && !debug.online);
    NavigationLostCallback(NULL);NavigationLostCallback(NULL);
    NavigationUSARTGetDebug(&debug);assert(debug.timeout_count==timeouts+1);
    uint8_t zero[15]={0xa5,0,0,0,0,0,0,0,0,0,0,0,0,0xa5,0};
    memcpy(uart.recv_buff,zero,15);NavigationRxCallback();NavigationLostCallback(NULL);
    assert(NavigationUSARTGetCommand(&command));near(command.vx,0);
    assert(command.status==NAVIGATION_STATUS_OK);
    daemon.online=0;memcpy(uart.recv_buff,frame,15);tick+=1;NavigationRxCallback();
    assert(NavigationUSARTGetCommand(&command));near(command.vx,1);
    memcpy(uart.recv_buff,frame,15);memcpy(uart.recv_buff+15,zero,15);uart.recv_len=30;NavigationRxCallback();
    assert(NavigationUSARTGetCommand(&command));near(command.vx,0);
    tick=UINT32_MAX-50u;memcpy(uart.recv_buff,frame,15);uart.recv_len=15;NavigationRxCallback();
    tick=48;assert(NavigationUSARTGetCommand(&command));
    tick=49;assert(!NavigationUSARTGetCommand(&command));
    tick=UINT32_MAX-40u;assert(!NavigationUSARTGetCommand(&command));
    puts("PASS: real navigation 30Hz held commands, bad frame isolation, zero, exact 99/100ms, delayed callback, coalescing and wrap latch");
}

/* 实际15字节帧第三个float传yaw角速度，校验和仍为前13字节之和。 */
static void receive_yaw(float yaw) {
    uint8_t frame[15]={0xa5};uint32_t bits;uint16_t checksum=0;
    memcpy(&bits,&yaw,sizeof(bits));
    for(unsigned i=0;i<4;i++)frame[9+i]=(uint8_t)(bits>>(8*i));
    for(unsigned i=0;i<13;i++)checksum+=frame[i];
    frame[13]=(uint8_t)checksum;frame[14]=(uint8_t)(checksum>>8);
    memcpy(uart.recv_buff,frame,15);uart.recv_len=15;NavigationRxCallback();
}
static void check_navigation_yaw(void) {
    Navigation_Ctrl_s command;Navigation_Debug_s debug;
    const float valid[]={1,-1,2,-2,0};
    for(unsigned i=0;i<sizeof(valid)/sizeof(valid[0]);i++) {
        tick+=5;receive_yaw(valid[i]);assert(NavigationUSARTGetCommand(&command));
        near(command.vz,valid[i]);assert(command.status==NAVIGATION_STATUS_OK);
    }
    tick+=5;receive_yaw(-1);uint32_t received=tick;
    NavigationUSARTGetDebug(&debug);uint32_t seq=debug.command.frame_count;
    const float invalid[]={2.3f,-2.3f,NAN,INFINITY,-INFINITY};
    for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);i++) {
        tick+=5;receive_yaw(invalid[i]);assert(NavigationUSARTGetCommand(&command));
        near(command.vz,-1);assert(command.status==NAVIGATION_STATUS_ILLEGAL_CMD);
        assert(command.frame_count==seq); // 非法角速度不刷新最后合法命令及有效期。
    }
    tick=received+99;assert(NavigationUSARTGetCommand(&command));near(command.vz,-1);
    tick=received+100;assert(!NavigationUSARTGetCommand(&command));
    near(command.vx,0);near(command.vy,0);near(command.vz,0);
    puts("PASS: real navigation yaw rad/s +/-/zero, existing 130deg/s bound, NaN/Inf rejection and exact timeout");
}

#if NAVIGATION_FAKE_REFEREE_ENABLE
/* 固定期望边界/中点，不复制生产插值公式；持续更新active检验不会每周期重启。 */
static void at(uint32_t elapsed,float hp,uint8_t recover) {
    Navigation_Referee_Status_s status;
    tick=started_at+elapsed;
    NavigationSetRefereeSimulationActive(1,tick);
    assert(NavigationGetRefereeTxStatus(&status)); near(status.hp,hp);
    assert(status.self_status==1 && status.is_recover==recover);
    assert(status.zone_status==(real_valid?7:0) && status.is_defence==real_valid);
    unsigned before=sent_count;
    transmit_once(); assert(sent_count==before+1);
    assert_frame(hp,recover,1,real_valid?7:0,real_valid);
}
#endif

int main(void) {
    assert(NavigationUSARTInit(&handle)!=NULL && registrations==1);
    // d8132b8旧断言将未收帧mock误判在线；现在必须有未过期合法命令。
    assert(!NavigationUSARTIsOnline() && NavigationUSARTGetStatus()==NAVIGATION_STATUS_OFFLINE);
    assert(!NavigationGetRefereeTxStatus(NULL));
    assert_real(); // 未进入导航且没有真实裁判，不凭空发出状态帧。
    real_valid=1; assert_real();

#if NAVIGATION_FAKE_REFEREE_ENABLE
    start_at(0); at(0,400,0); at(30000,400,0); at(30999,400,0);
    at(31000,400,0); at(35500,225,0);
    /* 紧邻边界用状态数值检查，UART精确字节另由整数端点和中点覆盖。 */
    tick=39999; Navigation_Referee_Status_s status;
    assert(NavigationGetRefereeTxStatus(&status)); near(status.hp,50.038889f);
    at(40000,50,0); at(40999,50,0); at(41000,50,0);
    at(60000,50,0); at(60999,50,0); at(61000,50,1); at(78000,210,1);
    tick=94999; assert(NavigationGetRefereeTxStatus(&status)); near(status.hp,369.990588f);
    at(95000,370,1); at(95999,370,1);
    /* 发送读取先到96秒也应结束，完成后即使时钟回绕到起点附近仍不自动重启。 */
    tick=96000; assert_real(); tick=5; assert_real();
    NavigationSetRefereeSimulationActive(1,tick); assert_real();

    // 重新进入从头开始；退出立即使用真实值，不把假数据写回真实裁判缓存。
    start_at(200000); at(35500,225,0);
    NavigationSetRefereeSimulationActive(0,tick); assert_real();
    start_at(tick); at(0,400,0);
    assert(real_status.hp==123 && real_status.self_status==0 && real_status.is_recover==0);

    // 无裁判仍可跑完整模拟，其余字段清零，96秒后不再发帧。
    real_valid=0; start_at(300000); at(0,400,0); at(35500,225,0);
    at(61000,50,1); at(78000,210,1); at(95000,370,1);
    tick=started_at+96000; NavigationSetRefereeSimulationActive(1,tick); assert_real();
    tick=started_at+1; assert_real();

    // 本轮跨HAL uint32回绕仍按真实经过时间执行，CMD侧也可锁存完成。
    real_valid=1; start_at(UINT32_MAX-500); at(1000,400,0); at(35500,225,0);
    at(78000,210,1); at(95999,370,1);
    tick=started_at+96000; NavigationSetRefereeSimulationActive(1,tick); assert_real();
    tick=started_at+2; NavigationSetRefereeSimulationActive(1,tick); assert_real();
    puts("PASS: real navigation module simulation timing/boundaries/reentry/wrap, 26-byte UART and real fallback");
#else
    // 宏关闭或取消定义：任何档位更新都不能覆盖真实值，也不能使无裁判状态发帧。
    start_at(0); assert_real(); tick=35500; assert_real(); tick=78000; assert_real();
    real_valid=0; assert_real(); start_at(UINT32_MAX-500); tick=500; assert_real();
    NavigationSetRefereeSimulationActive(0,tick); real_valid=1; assert_real();
    puts("PASS: disabled/undefined simulation preserves original real-referee UART behavior");
#endif

    // 原编码器继续拒绝负数/NaN/空指针，不因模拟增加而放宽协议检查。
    Navigation_Referee_Status_s invalid={.hp=-1}; uint8_t frame[26];
    assert(!NavigationEncodeRefereeFrame(&invalid,frame)); invalid.hp=NAN;
    assert(!NavigationEncodeRefereeFrame(&invalid,frame));
    assert(!NavigationEncodeRefereeFrame(NULL,frame));
    assert(!NavigationEncodeRefereeFrame(&real_status,NULL));
    assert(critical_depth==0 && real_reads>0);
    check_navigation_diagnostics();
    check_navigation_continuity();
    check_navigation_yaw();
}
'''

with tempfile.TemporaryDirectory(prefix="nse_navigation_referee_") as directory:
    temp = Path(directory)
    for name, content in headers.items():
        (temp / name).write_text(content, encoding="utf-8")
    source = temp / "test.c"
    source.write_text('#include "' + (NAV / "navigation_usart.c").as_posix() + '"\n' + test,
                      encoding="utf-8")
    # 默认开启、命令行关闭、取消宏定义三种编译，均运行同一真实模块的UART验证。
    for mode, flags in (("enabled", []), ("disabled", ["-DNAVIGATION_FAKE_REFEREE_ENABLE=0"]),
                        ("undefined", [])):
        # 来源f48c3da旧mock仅含假裁判配置；当前还需真实随动角速度上限。
        (temp / "robot_def.h").write_text(yaw_limit + "\n" + ("" if mode == "undefined" else config), encoding="utf-8")
        exe = temp / (mode + ".exe")
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", *flags,
                        "-I" + str(temp), "-I" + str(NAV),
                        "-I" + str(ROOT / "tests/board_link/mocks"),
                        str(source), "-lm", "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
