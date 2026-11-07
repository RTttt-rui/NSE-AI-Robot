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
    float acc[3]={0,0,9.81f},quat[4];assert(NSEInitialQuaternion(acc,quat)&&quat[0]==1);
    acc[2]=-9.81f;assert(NSEInitialQuaternion(acc,quat)&&quat[1]==1);
    acc[2]=0;assert(!NSEInitialQuaternion(acc,quat)&&quat[0]==1);
    acc[0]=NAN;assert(!NSEInitialQuaternion(acc,quat));
    NSEPositionTrajectory trajectory={0};float previous_velocity=0;
    for(unsigned ms=0;ms<3000;ms+=5){
        float position=NSEPositionStep(&trajectory,30,0,ms,1,60,180);
        assert(isfinite(position)&&fabsf(trajectory.velocity)<=60.001f);
        assert(fabsf(trajectory.velocity-previous_velocity)<=.901f);previous_velocity=trajectory.velocity;
    }
    assert(fabsf(trajectory.position-30)<.02f);
    NSEPositionStep(&trajectory,0,12,3001,0,60,180);assert(trajectory.position==12&&!trajectory.active);
    NSEHomeTiming home_time={0};
    NSEHomeTimingUpdate(&home_time,UINT32_MAX-9u,0);
    NSEHomeTimingUpdate(&home_time,0,1);assert(home_time.waiting_ms==10);
    NSEHomeTimingUpdate(&home_time,100,2);assert(home_time.moving_ms==100);
    NSEHomeTimingUpdate(&home_time,150,3);assert(home_time.settling_ms==50 && home_time.total_ms==160);
    NSEHomeTimingUpdate(&home_time,200,3);assert(home_time.total_ms==160);
    NSEHomeTimingUpdate(&home_time,300,0);assert(home_time.total_ms==0 && home_time.attempts==2);
    puts("PASS: bounded spin ramp, immediate stop, shooter fault isolation and monotonic linkage table");
}

/* 本轮补充计时前完整实现，来源41ca41e。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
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
    float acc[3]={0,0,9.81f},quat[4];assert(NSEInitialQuaternion(acc,quat)&&quat[0]==1);
    acc[2]=-9.81f;assert(NSEInitialQuaternion(acc,quat)&&quat[1]==1);
    acc[2]=0;assert(!NSEInitialQuaternion(acc,quat)&&quat[0]==1);
    acc[0]=NAN;assert(!NSEInitialQuaternion(acc,quat));
    NSEPositionTrajectory trajectory={0};float previous_velocity=0;
    for(unsigned ms=0;ms<3000;ms+=5){
        float position=NSEPositionStep(&trajectory,30,0,ms,1,60,180);
        assert(isfinite(position)&&fabsf(trajectory.velocity)<=60.001f);
        assert(fabsf(trajectory.velocity-previous_velocity)<=.901f);previous_velocity=trajectory.velocity;
    }
    assert(fabsf(trajectory.position-30)<.02f);
    NSEPositionStep(&trajectory,0,12,3001,0,60,180);assert(trajectory.position==12&&!trajectory.active);
    puts("PASS: bounded spin ramp, immediate stop, shooter fault isolation and monotonic linkage table");
}
#endif
