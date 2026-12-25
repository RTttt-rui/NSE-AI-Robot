"""Inject a receive interrupt into both production DaemonTask implementations's count decrement.

The decrement expression is instrumented to expose its read/write boundary. The
real PRIMASK critical sections decide whether that ISR runs now or after unlock;
the production state machine and callbacks are compiled unchanged otherwise.
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MODULE = ROOT / "upper_board/modules/daemon"
MAIN = r'''
#include <stdint.h>
extern uint32_t test_primask;
static inline uint32_t __get_PRIMASK(void){return test_primask;}
static inline void __disable_irq(void){test_primask=1;}
void TestRestore(uint32_t mask);
static inline void __set_PRIMASK(uint32_t mask){TestRestore(mask);}
void TestDecrement(volatile uint16_t *count);
'''
HARNESS = r'''
#include "daemon.h"
#include "main.h"
#include <assert.h>
#include <stdio.h>
uint32_t test_primask;
static DaemonInstance *target;
static unsigned inject,pending,reload_on_unlock,callbacks;
void TestRestore(uint32_t mask){
    test_primask=mask;
    if(!mask && (pending || reload_on_unlock)){
        pending=reload_on_unlock=0;DaemonReload(target);
    }
}
void TestDecrement(volatile uint16_t *count){
    uint16_t previous=*count;
    if(inject){
        inject=0;
        if(test_primask)pending=1;
        else DaemonReload(target);
    }
    *count=(uint16_t)(previous-1u);
}
static void Offline(void *owner){
    assert(owner==target && test_primask==0);callbacks++;
}
int main(void){
    DaemonReload(NULL);assert(!DaemonIsOnline(NULL));
    Daemon_Init_Config_s config={.reload_count=2,.callback=Offline};
    target=DaemonRegister(&config);assert(target && !DaemonIsOnline(target));
    target->owner_id=target;target->temp_count=1;
    inject=1;DaemonTask();
#ifdef EXPECT_LEGACY_RACE
    assert(!DaemonIsOnline(target) && target->temp_count==0);
    puts("PASS: preserved unlocked DaemonTask reproduces loss of a fresh ISR reload");
#else
    assert(DaemonIsOnline(target) && target->temp_count==2 && !pending && !callbacks);
    DaemonTask();DaemonTask();assert(!DaemonIsOnline(target) && !callbacks);
    DaemonTask();assert(callbacks==1);
    DaemonTask();assert(callbacks==1); /* One notification per offline episode. */
    DaemonReload(target);assert(DaemonIsOnline(target) && !target->offline_reported);
    DaemonTask();DaemonTask();DaemonTask();assert(callbacks==2);
    target->offline_reported=0;reload_on_unlock=1;
    DaemonTask();assert(DaemonIsOnline(target) && callbacks==2); /* Late fresh feedback cancels notification. */
    test_primask=1;DaemonReload(target);assert(test_primask==1 && target->temp_count==2);
    test_primask=0;
    puts("PASS: daemon ISR reload ordering, unlocked callbacks, one-shot recovery and PRIMASK preservation");
#endif
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="nse_daemon_irq_") as directory:
    folder = Path(directory)
    (folder / "main.h").write_text(MAIN, encoding="utf-8")
    (folder / "bsp_dwt.h").write_text('#include "main.h"\n', encoding="utf-8")
    for name in ("memory.h", "buzzer.h"):
        (folder / name).write_text("", encoding="utf-8")
    harness = folder / "test.c"
    harness.write_text(HARNESS, encoding="utf-8")
    for project, suffix in (("upper_board", "8CE5853"), ("lower_board", "D8132B8")):
        module = ROOT / project / "modules/daemon"
        source = (module / "daemon.c").read_text(encoding="utf-8")
        marker = "#if 0 /* NSE_DAEMON_TASK_UNGUARDED_" + suffix + " */"
        assert marker in source and "dins->temp_count--;" in source
        instrumented = source.replace("dins->temp_count--;", "TestDecrement(&dins->temp_count);")
        for legacy in (False, True):
            current = folder / ("legacy.c" if legacy else "current.c")
            current.write_text(instrumented.replace(marker, marker.replace("#if 0", "#if 1"))
                               if legacy else instrumented, encoding="utf-8")
            exe = folder / ("legacy.exe" if legacy else "current.exe")
            subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                            *(["-DEXPECT_LEGACY_RACE"] if legacy else []),
                            "-I"+str(folder), "-I"+str(module), str(harness), str(current),
                            "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)

# 来源d8132b8旧上板单工程入口，当前两板入口见上方。
#     source = (MODULE / "daemon.c").read_text(encoding="utf-8")
#     marker = "#if 0 /* NSE_DAEMON_TASK_UNGUARDED_8CE5853 */"
#     assert marker in source and "dins->temp_count--;" in source
#     instrumented = source.replace("dins->temp_count--;", "TestDecrement(&dins->temp_count);")
#     for legacy in (False, True):
#         current = folder / ("legacy.c" if legacy else "current.c")
#         current.write_text(instrumented.replace(marker, marker.replace("#if 0", "#if 1"))
#                            if legacy else instrumented, encoding="utf-8")
#         exe = folder / ("legacy.exe" if legacy else "current.exe")
#         subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
#                         *( ["-DEXPECT_LEGACY_RACE"] if legacy else [] ),
#                         "-I"+str(folder), "-I"+str(MODULE), str(harness), str(current),
#                         "-o", str(exe)], check=True)
#         subprocess.run([str(exe)], check=True)
