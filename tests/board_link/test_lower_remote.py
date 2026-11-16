"""真实下板遥控离线回调与快照，注入迟到回调/关中断前新帧，验证授权输入不被清除。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "NSE-AI-Roboat/modules/remote/remote_control.c").read_text(encoding="utf-8")
functions = "\n".join(re.search(r"^(?:static )?(?:void|uint8_t) " + name + r"\([^\n]*\)\s*\{.*?^\}",
                               source, re.M | re.S).group(0)
                        for name in ("RCLostCallback", "RemoteControlSnapshot"))
stubs = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define TEMP 0
typedef struct { int16_t channels[5];uint8_t switches[2]; } RC_ctrl_t;
typedef struct { int online; } DaemonInstance;
static DaemonInstance daemon,*rc_daemon_instance=&daemon;
static RC_ctrl_t rc_ctrl[2],fresh={{123,-321,0,0,0},{2,3}};
static uint16_t valid_rc_seq=7;
static uint32_t valid_rc_at,tick,primask;
static uint8_t valid_rc_seen=1,rc_init_flag=1;
static unsigned inject,warnings,restarts;
static void NewFrame(void) {rc_ctrl[0]=fresh;valid_rc_at=tick;valid_rc_seq++;daemon.online=1;}
static uint32_t __get_PRIMASK(void) {return primask;}
static void __disable_irq(void) {
    if(inject && !primask){inject=0;NewFrame();} // ISR在读原mask后、真正关中断前完成。
    primask=1;
}
static void __set_PRIMASK(uint32_t mask) {primask=mask;}
static int DaemonIsOnline(DaemonInstance *d) {return d&&d->online;}
static uint32_t HAL_GetTick(void) {return tick;}
#define taskENTER_CRITICAL() __disable_irq()
#define taskEXIT_CRITICAL() __set_PRIMASK(0)
#define LOGWARNING(...) ((void)++warnings)
'''
checks = r'''
int main(void) {
    RC_ctrl_t out,zero={0};uint16_t seq,age;
    tick=100;NewFrame();RCLostCallback(NULL);
    assert(RemoteControlSnapshot(&out,&seq,&age));assert(!memcmp(&out,&fresh,sizeof(out)) && !warnings);
    daemon.online=0;inject=1;RCLostCallback(NULL);
    assert(!inject && !primask && !warnings && RemoteControlSnapshot(&out,&seq,&age));
    assert(!memcmp(&out,&fresh,sizeof(out)));
    daemon.online=0;RCLostCallback(NULL);assert(warnings==1);
    assert(!RemoteControlSnapshot(&out,&seq,&age) && !memcmp(&out,&zero,sizeof(out)));
    assert(!primask && !restarts);
    NewFrame();primask=1;RCLostCallback(NULL);assert(primask==1);primask=0;
    tick=valid_rc_at+100;assert(!RemoteControlSnapshot(&out,&seq,&age));
    puts("PASS: production lower RC late callback/new-frame race, offline clearing, original 100ms snapshot and PRIMASK preservation");
}
'''
with tempfile.TemporaryDirectory(prefix="nse_lower_remote_") as directory:
    cfile=Path(directory)/"test.c";exe=Path(directory)/"test.exe"
    cfile.write_text(stubs+"\n"+functions+"\n"+checks,encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",str(cfile),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
