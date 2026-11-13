"""Run production BoardLink sends against timed CAN mailbox/arbitration models.

The other board's lower-ID burst competes with upper-board traffic. No hardware
is connected; 111/135us frame durations bracket unstuffed/stuffed 1Mbps traffic.
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
COMMON = ROOT / "common/board_link"
MOCKS = ROOT / "tests/board_link/mocks"
HARNESS = r'''
#include "board_link.h"
#include "bsp_can.h"
#include "rng.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static CAN_Type regs;
CAN_HandleTypeDef hcan2={&regs};
RNG_Type test_rng={RNG_SR_DRDY,42};
struct RNG_Handle hrng={&test_rng};
CANBusDiagnostics can_bus_diagnostics[2];
static CANInstance ins;
static uint64_t us;
static unsigned queued,frame_us,competitors,blocked,wire_size;
static uint8_t dlc,wire[64];
uint32_t HAL_GetTick(void){return (uint32_t)(us/1000u);}
uint64_t DWT_GetTimeline_us(void){return us;}
float DWT_GetTimeline_ms(void){return (float)us/1000.0f;}
CANInstance *CANRegister(CAN_Init_Config_s *p){ins.can_module_callback=p->can_module_callback;return &ins;}
void CANSetDLC(CANInstance *p,uint8_t n){(void)p;dlc=n;}
int CANBusReady(CAN_HandleTypeDef *p){(void)p;return 1;}
void CANServiceTask(void){}
uint8_t CANTransmit(CANInstance *p,float budget){
    assert(budget>0 && budget<=2.001f);
    if(queued>=3){
        uint64_t done=(uint64_t)(competitors+queued-2u)*frame_us;
        uint64_t deadline=us+(uint64_t)(budget*1000.0f+0.5f);
        if(blocked || done>deadline){us=deadline;return 0;}
        us=done;
    }
    assert(wire_size+dlc<=sizeof(wire));
    memcpy(wire+wire_size,p->tx_buff,dlc);wire_size+=dlc;queued++;return 1;
}
int main(int argc,char **argv){
    assert(argc==4);
    int lower=atoi(argv[1]);frame_us=(unsigned)atoi(argv[2]);blocked=(unsigned)atoi(argv[3]);
    competitors=lower?0u:8u; /* 0x311 lower burst wins arbitration over upper 0x312. */
    BoardLinkInit(lower?BOARD_LOWER:BOARD_UPPER);
    if(lower){BPLower out={.barrel=1};BoardLinkSendLower(&out);}
    else{BPUpper out={0};BoardLinkSendUpper(&out);}
#ifdef EXPECT_LEGACY_FAILURE
    assert(!lower && frame_us==111 && queued==4 && wire_size==32);
    assert(board_link_statistics.tx_failures==1 && !board_link_statistics.tx_packets && us==1000);
    puts("PASS: preserved 1ms production send reproduces upper 4/6-fragment failure");
#else
    if(blocked){
        assert(queued==3 && us<=2000 && board_link_statistics.tx_failures==1);
        assert(!board_link_statistics.tx_packets);
    }else{
        unsigned payload=lower?BP_LOWER_SIZE:BP_UPPER_SIZE;
        assert(queued==(lower?8u:6u) && wire_size==payload+4u && us<=2000);
        assert(board_link_statistics.tx_packets==1 && !board_link_statistics.tx_failures);
        assert(wire[0]==0x73 && wire[1]==payload && wire[payload+3]==0x65);
        assert(wire[payload+2]==BPCRC8(wire+2,payload));
    }
#endif
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="nse_transport_timing_") as directory:
    folder = Path(directory)
    harness = folder / "timing.c"
    harness.write_text(HARNESS, encoding="utf-8")
    production = (COMMON / "board_link.c").read_text(encoding="utf-8")
    marker = "#if 0 /* NSE_BOARD_TX_BUDGET_1MS_8CE5853 */"
    assert marker in production
    for legacy in (False, True):
        source = folder / ("legacy.c" if legacy else "current.c")
        source.write_text(production.replace(marker, marker.replace("#if 0", "#if 1"))
                          if legacy else production, encoding="utf-8")
        exe = folder / ("legacy.exe" if legacy else "current.exe")
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        *( ["-DEXPECT_LEGACY_FAILURE"] if legacy else [] ),
                        "-I"+str(COMMON), "-I"+str(MOCKS), str(harness), str(source),
                        str(COMMON / "board_protocol.c"), "-o", str(exe)], check=True)
        cases = [(0,111,0)] if legacy else [
            (0,111,0),(0,135,0),(1,111,0),(1,135,0),(0,135,1),(1,135,1)]
        for case in cases:
            subprocess.run([str(exe), *map(str,case)], check=True)
print("PASS: production two-way CAN arbitration, stuffed-frame timing and bounded 2ms failure")
