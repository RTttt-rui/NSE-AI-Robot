#include "board_protocol.h"
#include "stability_control.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    NSERamp ramp={0};float prior=0;
    for(unsigned ms=0;ms<=10000;ms+=5) {
        float v=NSERampStep(&ramp,1000,1000,300,500,ms,1);
        assert(v>=prior && v<=1000 && v-prior<=1.501f);prior=v;
    }
    assert(prior==1000);assert(NSERampStep(&ramp,1000,1000,300,500,10001,0)==0);
    assert(NSERampStep(&ramp,1000,1000,300,500,10002,1)==0);
    assert(NSERampStep(&ramp,1000,1000,300,500,20000,1)==0); // 不补跑暂停期间轨迹
    assert(NSERampStep(&ramp,NAN,1000,300,500,20005,1)==0);
    BPLowerArm a={.phase=2,.ever_armed=1,.peer_boot=7,.epoch=3};
    BPUpper p={.boot=7,.ack_arm_epoch=3,.status=BP_U_ENABLED|BP_U_SAFE_SEEN,.fault=BP_FAULT_SHOOTER};
    BPLowerArmStep(&a,&p,1,1,0,1,0);assert(a.phase==2);
    p.fault=BP_FAULT_GIMBAL;BPLowerArmStep(&a,&p,1,1,0,1,5);assert(a.phase==0);
    a.phase=2;p.fault=0x8000;BPLowerArmStep(&a,&p,1,1,0,1,10);assert(a.phase==0);
    NSELinkagePoint points[]={{0,0,10},{1,.5f,20},{2,1,30}};
    NSELinkageTable table={points,3,0};float q,j,u;
    assert(!NSELinkageLookup(&table,.5f,&q,&j,&u));table.enabled=1;
    assert(NSELinkageLookup(&table,.5f,&q,&j,&u));assert(q==.25f && j==.5f && u==15);
    assert(!NSELinkageLookup(&table,3,&q,&j,&u));points[2].output_rad=-1;
    assert(!NSELinkageLookup(&table,.5f,&q,&j,&u));
    puts("PASS: bounded spin ramp, immediate stop, shooter fault isolation and monotonic linkage table");
}
