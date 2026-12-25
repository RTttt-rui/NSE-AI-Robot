"""Compile the real RTT sender; check 11/4-channel frames and non-blocking drops."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BSP = ROOT / "bsp/jscope"

RTT_H = r'''
#include <stdint.h>
#define SEGGER_RTT_MODE_NO_BLOCK_SKIP 0
int SEGGER_RTT_ConfigUpBuffer(unsigned, const char *, void *, unsigned, unsigned);
unsigned SEGGER_RTT_Write(unsigned, const void *, unsigned);
'''
DWT_H = r'''
#include <stdint.h>
uint64_t DWT_GetTimeline_us(void);
'''
MAIN = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bsp_jscope.h"
static int fail_init=1, skip;
static unsigned calls;
static uint8_t packet[64];
uint64_t DWT_GetTimeline_us(void) { return 0x12345678ULL; }
int SEGGER_RTT_ConfigUpBuffer(unsigned channel, const char *name, void *buffer,
                             unsigned size, unsigned flags) {
    assert(channel==1 && buffer && size==8192 && flags==0);
    unsigned fields=0;
    for (const char *p=name; *p; ++p) if (*p=='f') ++fields;
    assert(fields==JSCOPE_SIGNAL_COUNT && strncmp(name,"JScope_t4",9)==0);
    return fail_init ? -1 : 0;
}
unsigned SEGGER_RTT_Write(unsigned channel, const void *data, unsigned size) {
    ++calls;
    assert(channel==1 && size==4*(1+JSCOPE_SIGNAL_COUNT));
    if(skip) return 0;  // NO_BLOCK_SKIP rejects the whole frame.
    memcpy(packet,data,size); return size;
}
int main(void) {
    float input[11], value;
    for(unsigned i=0;i<11;i++) input[i]=(float)i+0.25f;
    assert(JScopeSendSample(42,input)==0 && calls==0);
    assert(jscope_stats.attempted==1 && jscope_stats.dropped==1 && jscope_stats.init_errors==1);
    fail_init=0;
    assert(JScopeSendSample(UINT32_MAX,input)==4*(1+JSCOPE_SIGNAL_COUNT));
    uint32_t stamp;memcpy(&stamp,packet,4);assert(stamp==UINT32_MAX);
    for(unsigned i=0;i<JSCOPE_SIGNAL_COUNT;i++) {
        memcpy(&value,packet+4+4*i,4); assert(value==input[i]);
    }
    uint8_t previous[64];memcpy(previous,packet,sizeof(packet));skip=1;
    assert(JScopeSendSample(0,input)==0 && memcmp(previous,packet,sizeof(packet))==0);
    assert(jscope_stats.attempted==3 && jscope_stats.written==1 && jscope_stats.dropped==2);
    skip=0;
    assert(JScopeSend4(1,2,3,4)==4*(1+JSCOPE_SIGNAL_COUNT));
    memcpy(&stamp,packet,4);assert(stamp==0x12345678);
    for(unsigned i=0;i<JSCOPE_SIGNAL_COUNT;i++) {
        memcpy(&value,packet+4+4*i,4); assert(value==(i<4?(float)i+1:0));
    }
    printf("PASS: production JScope %u-channel layout, timestamp, legacy padding, init failure and full-frame drops\n",JSCOPE_SIGNAL_COUNT);
}
'''
with tempfile.TemporaryDirectory(prefix="nse_jscope_") as directory:
    tmp = Path(directory)
    (tmp / "SEGGER_RTT.h").write_text(RTT_H, encoding="utf-8")
    (tmp / "bsp_dwt.h").write_text(DWT_H, encoding="utf-8")
    (tmp / "test.c").write_text(MAIN, encoding="utf-8")
    for count in (11, 4):
        exe = tmp / "test.exe"
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        f"-DJSCOPE_SIGNAL_COUNT={count}", "-I"+str(tmp), "-I"+str(BSP),
                        str(tmp/"test.c"), str(BSP/"bsp_jscope.c"), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
