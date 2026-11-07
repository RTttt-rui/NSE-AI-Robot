"""Compile the real lower referee parser and CRC with fake UART I/O."""
from pathlib import Path
import re
import subprocess
import tempfile
ROOT = Path(__file__).resolve().parents[2]
header = (ROOT/"NSE-AI-Roboat/modules/referee/rm_referee.h").read_text(encoding="utf-8")
def block(name):
    return re.search(r"typedef struct\s*\{[^}]*\}\s*"+name+r";",header).group(0)
prefix = r'''
#define RM_REFEREE_H
#include "bsp_usart.h"
#include "board_protocol.h"
#include "referee_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef struct { uint8_t is_recover,self_status,zone_status,is_defence;float hp; } Navigation_Referee_Status_s;
'''
test = r'''

static USARTInstance uart;
static DaemonInstance daemon={1};
static unsigned registrations,restarts;
static uint32_t tick;
uint32_t HAL_GetTick(void){return tick;}
USARTInstance *USARTRegister(USART_Init_Config_s *cfg){(void)cfg;registrations++;return &uart;}
void USARTServiceInit(USARTInstance *u){(void)u;restarts++;}
void USARTSend(USARTInstance *u,uint8_t *b,uint16_t n,int m){(void)u;(void)b;(void)n;(void)m;}
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *c){(void)c;return &daemon;}
void DaemonReload(DaemonInstance *d){d->online=1;}
uint8_t DaemonIsOnline(DaemonInstance *d){return d&&d->online;}
static void emit(uint16_t id,const void *payload,uint16_t n,int corrupt){
    uint8_t bytes[128]={0xa5};bytes[1]=(uint8_t)n;bytes[2]=(uint8_t)(n>>8);bytes[3]=1;
    Append_CRC8_Check_Sum(bytes,5);bytes[5]=(uint8_t)id;bytes[6]=(uint8_t)(id>>8);memcpy(bytes+7,payload,n);
    Append_CRC16_Check_Sum(bytes,n+9);if(corrupt)bytes[n+8]^=0x80;
    /* Deliberate partial-UART delivery exercises the real buffered production parser. */
    uart.recv_len=3;memcpy(uart.recv_buff,bytes,3);RefereeRxCallback();
    uart.recv_len=n+6;memcpy(uart.recv_buff,bytes+3,n+6);RefereeRxCallback();
}
int main(void){
    UART_HandleTypeDef handle={6};RefereeBoardStatus r;
    RefereeInit(&handle);RefereeInit(&handle);assert(registrations==1);
    RefereeGetBoardStatus(&r);assert(r.valid==0);
    ext_game_robot_state_t state={0};state.robot_id=7;state.chassis_power_limit=80;
    state.shooter_barrel_cooling_value=30;state.shooter_barrel_heat_limit=300;
    state.power_management_gimbal_output=1;state.power_management_shooter_output=0;
    assert(sizeof(state)==LEN_game_robot_state);tick=100;emit(ID_game_robot_state,&state,sizeof(state),0);
    ext_power_heat_data_t heat={0};heat.shooter_17mm_1_barrel_heat=120;assert(sizeof(heat)==LEN_power_heat_data);
    emit(ID_power_heat_data,&heat,sizeof(heat),0);RefereeGetBoardStatus(&r);
    assert(r.valid==(BP_REF_STATE|BP_REF_HEAT)&&r.heat==120&&r.heat_limit==300&&r.cooling==30);
    assert(r.chassis_power_limit_w==80&&r.output_flags==BP_OUTPUT_GIMBAL&&r.heat_seq==1);
    tick=500;emit(ID_game_robot_state,&state,sizeof(state),0);RefereeGetBoardStatus(&r);
    assert(r.valid==BP_REF_STATE); /* 状态帧活跃不能延长旧热量。 */
    tick=501;heat.shooter_17mm_1_barrel_heat=121;emit(ID_power_heat_data,&heat,sizeof(heat),0);
    heat.shooter_17mm_1_barrel_heat=999;emit(ID_power_heat_data,&heat,sizeof(heat),1);
    RefereeGetBoardStatus(&r);assert(r.heat==121&&r.heat_seq==2);
    ext_shoot_data_t shot={0};shot.bullet_type=1;shot.shooter_id=1;shot.bullet_speed=18;
    emit(ID_shoot_data,&shot,sizeof(shot),0);RefereeGetBoardStatus(&r);
    assert((r.valid&BP_REF_SPEED)&&!(r.valid&BP_REF_SPEED_LIMIT)&&r.bullet_speed_cms==1800);
    RefereeLostCallback(0);RefereeGetBoardStatus(&r);assert(r.valid==0&&restarts==1);
    puts("PASS: real referee UART buffering/CRC, single registration, per-command freshness, heat sequence and measured speed separation");
}
'''
with tempfile.TemporaryDirectory(prefix="nse_referee_") as directory:
    source=Path(directory)/"test.c"
    source.write_text(prefix+block("referee_id_t")+block("referee_info_t")+block("RefereeBoardStatus")+
        '\n#include "'+(ROOT/"NSE-AI-Roboat/modules/referee/rm_referee.c").as_posix()+'"\n'+test,encoding="utf-8")
    exe=Path(directory)/"test.exe"
    subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror","-Wno-unused-parameter",
        "-I"+str(ROOT/"tests/board_link/mocks"),"-I"+str(ROOT/"common/board_link"),
        "-I"+str(ROOT/"NSE-AI-Roboat/modules/referee"),str(source),
        str(ROOT/"NSE-AI-Roboat/modules/referee/crc_ref.c"),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
