"""Run both production INS calibration paths with sensor/EKF hardware boundaries replaced."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMMON = ROOT / "common/board_link"


def function(source, name):
    return re.search(r"^(?:static )?(?:void|int|uint32_t|INSRezeroState) " + name +
                     r"\([^\n]*\)\s*\{.*?^\}", source, re.M | re.S).group(0)


stubs = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "rezero_control.h"
#include "stability_control.h"
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t mask) { (void)mask; }
static struct { float Gyro[3], GyroOffset[3], Accel[3], Temperature; } BMI088;
static struct { float MotionAccel_b[3], MotionAccel_n[3]; } INS;
static float RefTemp=40;
static int reset_ok=1;
static int IMU_QuaternionEKF_Reset(const float q[4]) {
    assert(fabsf(q[0]-1)<1e-5f); return reset_ok;
}
'''

tests = r'''
int main(void) {
    BMI088.Accel[2]=9.81f;BMI088.Temperature=25;
    BMI088.GyroOffset[0]=.01f;BMI088.Gyro[0]=.001f;
    INSRezeroRequest(6);
    for(uint32_t t=0;t<100;t++) INSRezeroCollect(t);
    assert(INSRezeroGetState(6)==INS_REZERO_SAMPLING && !rezero_window.count);
    BMI088.Temperature=40;
    for(uint32_t t=100;t<200;t++) INSRezeroCollect(t);
    assert(rezero_window.count==100);
    INSRezeroCollect(199);assert(rezero_window.count==100); // 同毫秒不重复计数。
    BMI088.Gyro[0]=.06f;INSRezeroCollect(200);
    assert(INSRezeroGetState(6)==INS_REZERO_SAMPLING && !rezero_window.count);
    BMI088.Gyro[0]=.001f;
    for(uint32_t t=300;t<=2300;t++) INSRezeroCollect(t);
    assert(INSRezeroGetState(6)==INS_REZERO_PREPARED);
    assert(fabsf(BMI088.GyroOffset[0]-.01f)<1e-6f); // 准备阶段不能提前改偏置。
    INSRezeroCommit(5);assert(!rezero_commit); // 错误事务不提交。
    INSRezeroCommit(6);
    BMI088.Accel[2]=0; // 重置取合格窗口均值，不取最后一个瞬时加速度样本。
    INSRezeroApplyCommit();
    assert(fabsf(BMI088.GyroOffset[0]-.011f)<1e-6f);
    assert(INSRezeroGetState(6)==INS_REZERO_PREPARED && INSRezeroGetGeneration()==0);
    INSRezeroPublishCommit(); // 真实INS_Task在q/gyro/角度发布后调用。
    assert(INSRezeroGetState(6)==INS_REZERO_DONE && INSRezeroGetGeneration()==1);
    INSRezeroPublishCommit();assert(INSRezeroGetGeneration()==1);
    INSRezeroCancel(6);assert(INSRezeroGetState(6)==INS_REZERO_IDLE);
    assert(INSRezeroGetGeneration()==1); // CMD清事务不能抹掉Gimbal尚未消费的提交记录。
    BMI088.Accel[2]=9.81f;reset_ok=0;
    INSRezeroRequest(7);
    for(uint32_t t=3000;t<=5000;t++) INSRezeroCollect(t);
    float old=BMI088.GyroOffset[0];INSRezeroCommit(7);INSRezeroApplyCommit();
    assert(BMI088.GyroOffset[0]==old && INSRezeroGetGeneration()==1);
    assert(INSRezeroGetState(7)==INS_REZERO_IDLE);
    assert(INSRezeroTakeFailure(7) && !INSRezeroTakeFailure(7));
    puts("PASS: production INS waits/retries sampling, validates commit, publishes new generation, preserves bias on EKF failure");
}
'''

with tempfile.TemporaryDirectory(prefix="nse_rezero_ins_") as directory:
    for board in ("upper_board", "lower_board"):
        source = (ROOT / board / "modules/imu/ins_task.c").read_text(encoding="utf-8")
        header = (ROOT / board / "modules/imu/ins_task.h").read_text(encoding="utf-8")
        enum = re.search(r"typedef enum\s*\{[^}]*\}\s*INSRezeroState;", header).group(0)
        state = re.search(r"static volatile uint32_t rezero_id;.*?static float rezero_candidate\[3\];",
                          source, re.S).group(0)
        names = ("INSRezeroLock", "INSRezeroUnlock", "INSRezeroGetGeneration", "INSRezeroPublishCommit",
                 "INSRezeroRequest", "INSRezeroCommit", "INSRezeroGetState", "INSRezeroTakeFailure",
                 "INSRezeroCancel", "INSRezeroClearLocked", "INSRezeroFailLocked",
                 "INSRezeroCollect", "INSRezeroApplyCommit")
        code = "\n".join([stubs, enum, state, *(function(source, n) for n in names), tests])
        cfile = Path(directory) / (board + ".c")
        exe = cfile.with_suffix(".exe")
        cfile.write_text(code, encoding="utf-8")
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I" + str(COMMON),
                        str(cfile), "-lm", "-o", str(exe)], check=True, timeout=30)
        subprocess.run([str(exe)], check=True, timeout=10)
