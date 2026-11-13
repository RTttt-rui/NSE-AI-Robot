"""Run production ShootInit and both OSTaskInit bodies against real message registration.

Only motor hardware, CMSIS task creation and MCU primitives are mocked. The real
upper robot_def.h controls message sizes, including default-off historical types.
Use --baseline [--tasks-only] to reproduce the pre-fix 8ce5853 startup assertions.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
UPPER = ROOT / "NSEonLu"
LOWER = ROOT / "NSE-AI-Roboat"
COMMON = ROOT / "common/board_link"
BASELINE = "--baseline" in sys.argv


def read(relative):
    if BASELINE:
        return subprocess.check_output(
            ["git", "show", "8ce5853:" + relative], cwd=ROOT
        ).decode("utf-8")
    return (ROOT / relative).read_text(encoding="utf-8")


def function(source, name):
    return re.search(r"^void " + name + r"\([^\n]*\)\s*\{.*?^\}",
                     source, re.M | re.S).group(0)


shoot_init = function(read("NSEonLu/application/shoot/shoot.c"), "ShootInit")
upper_tasks = function(read("NSEonLu/application/robot_task.h"), "OSTaskInit")
lower_tasks = function(read("NSE-AI-Roboat/application/robot_task.h"), "OSTaskInit")

MAIN_H = r'''
#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t mask) { (void)mask; }
#endif
'''
INS_H = r'''
#ifndef TEST_INS_H
#define TEST_INS_H
typedef struct { float Yaw, Pitch, Roll; } attitude_t;
#endif
'''
MASTER_H = r'''
#ifndef TEST_MASTER_H
#define TEST_MASTER_H
typedef int Bullet_Speed_e;
typedef int Enemy_Color_e;
#endif
'''
STUBS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "robot_def.h"
#include "message_center.h"
#include "nse_board_config.h"

enum { MOTOR_FEED, MOTOR_DIRECTION_NORMAL, MOTOR_DIRECTION_REVERSE,
       M3508, M2006, PID_Integral_Limit };
#define ANGLE_LOOP 4
#define SPEED_LOOP 2
#define CURRENT_LOOP 1
typedef struct {
    float Kp, Ki, Kd, IntegralLimit, MaxOut;
    unsigned Improve;
} TestPIDConfig;
typedef struct {
    struct { void *can_handle; unsigned tx_id; } can_init_config;
    struct { TestPIDConfig angle_PID, speed_PID, current_PID; } controller_param_init_config;
    struct {
        int angle_feedback_source, speed_feedback_source, outer_loop_type;
        int close_loop_type, motor_reverse_flag;
    } controller_setting_init_config;
    int motor_type;
} Motor_Init_Config_s;
typedef struct { unsigned hardware_id; } DJIMotorInstance;
static int hcan1;
static DJIMotorInstance motors[3], *friction_l, *friction_r, *loader;
static unsigned motor_count, check_count;
static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config) {
    assert(config && config->can_init_config.can_handle == &hcan1);
    assert(motor_count < 3);
    motors[motor_count].hardware_id = config->can_init_config.tx_id;
    return &motors[motor_count++];
}
static void NSECheckTask(void *task) {
    check_count++;
    if (!task) fprintf(stderr, "startup NULL check #%u, motor instances=%u, shoot feedback bytes=%u\n",
                       check_count, motor_count, (unsigned)sizeof(Shoot_Upload_Data_s));
    assert(task != NULL);
}

typedef void *osThreadId;
typedef struct {
    const char *name;
    void (*entry)(void const *);
    unsigned priority, stack_words;
} TestThreadDef;
enum { osPriorityNormal, osPriorityAboveNormal };
#define osThreadDef(name, entry, priority, instances, stack) \
    const TestThreadDef thread_##name = {#name, entry, priority, stack}
#define osThread(name) (&thread_##name)
static osThreadId insTaskHandle, motorTaskHandle, daemonTaskHandle, robotTaskHandle, uiTaskHandle;
static unsigned task_count, ht_init_count;
static TestThreadDef task_defs[8];
static osThreadId osThreadCreate(const TestThreadDef *definition, void *argument) {
    (void)argument;
    assert(definition && definition->entry && definition->stack_words);
    assert(task_count < 8);
    task_defs[task_count] = *definition;
    return &task_defs[task_count++];
}
void StartINSTASK(void const *argument) { (void)argument; }
void StartMOTORTASK(void const *argument) { (void)argument; }
void StartDAEMONTASK(void const *argument) { (void)argument; }
void StartROBOTTASK(void const *argument) { (void)argument; }
void StartUITASK(void const *argument) { (void)argument; }
static void HTMotorControlInit(void) { ht_init_count++; }
'''
TESTS = r'''
static void TestTasks(void (*initialize)(void)) {
    task_count = check_count = ht_init_count = 0;
    insTaskHandle = motorTaskHandle = daemonTaskHandle = robotTaskHandle = uiTaskHandle = NULL;
    initialize();
    assert(task_count == 4 && check_count == 4 && ht_init_count == 1);
    assert(insTaskHandle && motorTaskHandle && daemonTaskHandle && robotTaskHandle);
    assert(uiTaskHandle == NULL);
    const char *expected[] = {"instask", "motortask", "daemontask", "robottask"};
    for (unsigned i = 0; i < 4; i++) assert(!strcmp(task_defs[i].name, expected[i]));
}
int main(int argc, char **argv) {
    if (!(argc > 1 && !strcmp(argv[1], "tasks"))) {
        ShootInit();
        assert(motor_count == 3 && friction_l && friction_r && loader);
        assert(shoot_pub && shoot_sub && sizeof(Shoot_Upload_Data_s) > 0);
        assert(shoot_pub->data_len == sizeof(Shoot_Upload_Data_s));
        Subscriber_t *feedback = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
        assert(feedback);
        Shoot_Upload_Data_s sent, received;
        memset(&sent, 0, sizeof(sent));
        memset(&received, 0xff, sizeof(received));
        assert(PubPushMessage(shoot_pub, &sent) == 1);
        assert(SubGetMessage(feedback, &received) == 1);
        assert(!memcmp(&sent, &received, sizeof(sent)));
    }
    TestTasks(UpperOSTaskInit);
    TestTasks(LowerOSTaskInit);
    puts("PASS: production upper ShootInit, real nonzero shoot feedback registration, "
         "and both boards' four basic tasks with UI disabled");
}
'''

with tempfile.TemporaryDirectory(prefix="nse_upper_startup_") as directory:
    directory = Path(directory)
    (directory / "main.h").write_text(MAIN_H, encoding="utf-8")
    (directory / "ins_task.h").write_text(INS_H, encoding="utf-8")
    (directory / "master_process.h").write_text(MASTER_H, encoding="utf-8")
    if BASELINE:
        (directory / "robot_def.h").write_text(
            read("NSEonLu/application/robot_def.h"), encoding="utf-8")
    source = directory / "startup.c"
    source.write_text("\n".join((
        STUBS, shoot_init,
        upper_tasks.replace("void OSTaskInit(", "void UpperOSTaskInit(", 1),
        lower_tasks.replace("void OSTaskInit(", "void LowerOSTaskInit(", 1),
        TESTS,
    )), encoding="utf-8")
    executable = directory / "startup.exe"
    subprocess.run([
        "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-I" + str(directory), "-I" + str(UPPER / "application"),
        "-I" + str(UPPER / "modules/message_center"), "-I" + str(COMMON),
        str(source), str(UPPER / "modules/message_center/message_center.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable), *(["tasks"] if "--tasks-only" in sys.argv else [])], check=True)
