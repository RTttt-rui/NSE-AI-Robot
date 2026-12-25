"""Exercise actual bounded INS snapshot reader, with the writer's memory simulated."""
from pathlib import Path
import re
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/"upper_board/modules/imu/ins_task.c").read_text(encoding="utf-8")
def function(name):
    return re.search(r"(?:int|void) "+name+r"\([^\n]*\)\s*\{.*?\n\}",source,re.S).group(0)
code=r'''
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#define __DMB() ((void)0)
static struct {float q[4],Gyro[3];} INS={{1,0,0,0},{1,2,3}};
static volatile uint32_t INS_quaternion_seq;
static uint8_t ins_attitude_valid=1;
static uint32_t ins_updated_at=100,tick=100;
static uint32_t HAL_GetTick(void){return tick;}
'''
code+='\n'.join(function(name) for name in ('INS_IsValid','INS_TryGetSnapshot','INS_GetSnapshot'))
code+=r'''
int main(void){float q[4],g[3];
 assert(INS_TryGetSnapshot(q,g)&&q[0]==1&&g[2]==3);
 INS_quaternion_seq=1;assert(!INS_TryGetSnapshot(q,g));INS_GetSnapshot(q,g);
 assert(q[0]==1&&q[1]==0&&g[2]==0);
 INS_quaternion_seq=2;tick=120;assert(!INS_IsValid());
 tick=10;ins_updated_at=0xfffffff8u;assert(INS_IsValid());
 ins_attitude_valid=0;assert(!INS_TryGetSnapshot(q,g));
 puts("PASS: production INS bounded snapshot, stale data, fallback and tick wrap");}
'''
with tempfile.TemporaryDirectory(prefix="nse_ins_snapshot_") as directory:
    c=Path(directory)/"test.c";exe=Path(directory)/"test.exe"
    c.write_text(code,encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror",str(c),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
