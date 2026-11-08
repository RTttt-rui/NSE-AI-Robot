#ifndef NSE_STABILITY_CONTROL_H
#define NSE_STABILITY_CONTROL_H
#include <stdint.h>
#include <stddef.h>
#include <math.h>

/* 本地调试快照，不进入CAN线包。原因位可同时存在；无需在Watch里调用控制函数。 */
#define NSE_INHIBIT_LINK 1u
#define NSE_INHIBIT_REMOTE 2u
#define NSE_INHIBIT_GIMBAL 4u
#define NSE_INHIBIT_SHOOTER 8u
#define NSE_INHIBIT_HOME 16u
#define NSE_INHIBIT_HEAT 32u
#define NSE_INHIBIT_AUTH 64u
typedef struct {
    uint32_t tick, inhibit, link_age_ms, transitions;
    uint16_t faults;
    uint8_t gimbal_ready, shooter_ready, enabled, mode, previous_mode;
    float pitch_target, pitch_applied;
} NSEHealthSnapshot;

/* 归中观察阶段：0等待、1运动、2容差内稳定确认、3完成、4故障。
 * 只累计观测时间，不参与控制判定；转换周期归属前一阶段，误差不超过任务周期。
 * 等待包括未授权/未收到反馈；完成后冻结本次耗时，重新归中时自动开始新一轮。 */
typedef struct {
    uint32_t waiting_ms,moving_ms,settling_ms,total_ms,last_ms,attempts;
    uint8_t phase,initialized;
} NSEHomeTiming;
static inline void NSEHomeTimingUpdate(NSEHomeTiming *s,uint32_t now,uint8_t phase) {
    if(!s->initialized){s->initialized=1;s->last_ms=now;s->phase=phase;s->attempts=1;return;}
    if(s->phase>=3u && phase<3u){
        s->waiting_ms=s->moving_ms=s->settling_ms=s->total_ms=0;
        s->attempts++;s->last_ms=now;s->phase=phase;return;
    }
    uint32_t dt=now-s->last_ms;s->last_ms=now;
    if(s->phase<3u){
        s->total_ms+=dt;
        if(s->phase==0u)s->waiting_ms+=dt;
        else if(s->phase==1u)s->moving_ms+=dt;
        else s->settling_ms+=dt;
    }
    s->phase=phase;
}

/* 速度轨迹：停止立即清零；异常/过长dt不补跑积压运动。所有单位由调用者明确。 */
typedef struct { float value; uint32_t last_ms; uint8_t active; } NSERamp;
typedef struct {float position,velocity;uint32_t last_ms;uint8_t active;} NSEPositionTrajectory;
static inline float NSEClamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
static inline float NSERampStep(NSERamp *s,float target,float limit,float accel,float decel,
                               uint32_t now,int active) {
    if (!active || !isfinite(target) || !isfinite(limit) || !isfinite(accel) || !isfinite(decel) ||
        !(limit>0) || !(accel>0) || !(decel>0)) {
        s->value=0;s->active=0;s->last_ms=now;return 0;
    }
    if (!s->active) {s->value=0;s->last_ms=now;s->active=1;return 0;}
    uint32_t elapsed=now-s->last_ms;s->last_ms=now;
    if (!elapsed || elapsed>50u) return s->value;
    target=NSEClamp(target,-limit,limit);
    int braking=target*s->value<0 || fabsf(target)<fabsf(s->value);
    float step=(braking?decel:accel)*elapsed*0.001f;
    s->value=NSEClamp(s->value+NSEClamp(target-s->value,-step,step),-limit,limit);
    return s->value;
}
/* 输出轴角度轨迹（deg）：每步限制速度及加速度，按剩余距离提前制动。
 * 中途反向先减速，不以直接钳到目标的方式制造速度突变。 */
static inline float NSEPositionStep(NSEPositionTrajectory *s,float target,float measured,
                                    uint32_t now,int active,float speed,float accel) {
    if(!active||!isfinite(target)||!isfinite(measured)||!isfinite(speed)||!isfinite(accel)||!(speed>0)||!(accel>0)) {
        s->position=isfinite(measured)?measured:0;s->velocity=0;s->last_ms=now;s->active=0;return s->position;
    }
    if(!s->active){s->position=measured;s->velocity=0;s->last_ms=now;s->active=1;return s->position;}
    uint32_t ms=now-s->last_ms;s->last_ms=now;
    if(!ms)return s->position;
    if(ms>50u){s->position=measured;s->velocity=0;return s->position;}
    float dt=ms*.001f,error=target-s->position;
    float desired=copysignf(fminf(speed,sqrtf(2*accel*fabsf(error))),error);
    float previous_velocity=s->velocity;
    float velocity=s->velocity+NSEClamp(desired-s->velocity,-accel*dt,accel*dt);
    s->position+=(s->velocity+velocity)*.5f*dt;s->velocity=velocity;
    if(fabsf(target-s->position)<.005f && fabsf(velocity)<accel*dt &&
       fabsf(previous_velocity)<=accel*dt){s->position=target;s->velocity=0;}
    return s->position;
}

/* 连杆表使用弧度、最终驱动命令单位。只接受单调装配分支；默认调用方不启用表。 */
typedef struct {float motor_rad, output_rad, hold_command;} NSELinkagePoint;
/* 从静止重力方向建立初始姿态，显式处理零向量、平行和反平行；失败输出单位四元数。 */
static inline int NSEInitialQuaternion(const float a[3],float q[4]) {
    q[0]=1;q[1]=q[2]=q[3]=0;
    float norm=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
    if(!isfinite(norm)||norm<1e-4f)return 0;
    float x=a[0]/norm,y=a[1]/norm,z=NSEClamp(a[2]/norm,-1,1);
    if(z>0.999999f)return 1;
    if(z< -0.999999f){q[0]=0;q[1]=1;return 1;}
    float n=sqrtf((1+z)*(1+z)+x*x+y*y);
    q[0]=(1+z)/n;q[1]=y/n;q[2]=-x/n;return 1;
}
typedef struct {const NSELinkagePoint *points;size_t count;uint8_t enabled;} NSELinkageTable;
static inline int NSELinkageLookup(const NSELinkageTable *table,float motor_rad,
                                  float *output_rad,float *jacobian,float *hold) {
    if(!table || !table->enabled || !table->points || table->count<2 ||
       !isfinite(motor_rad) || !output_rad || !jacobian || !hold) return 0;
    const NSELinkagePoint *p=table->points;int direction=0;
    for(size_t i=0;i<table->count;i++) {
        if(!isfinite(p[i].motor_rad)||!isfinite(p[i].output_rad)||!isfinite(p[i].hold_command))return 0;
        if(i) {
            float dx=p[i].motor_rad-p[i-1].motor_rad,dy=p[i].output_rad-p[i-1].output_rad;
            if(!isfinite(dx)||!isfinite(dy)||dx<1e-5f || !isfinite(dy/dx) ||
               fabsf(dy/dx)<0.01f || fabsf(dy/dx)>100.0f)return 0;
            int next=dy>0?1:-1;if(direction && direction!=next)return 0;direction=next;
        }
    }
    if(motor_rad<p[0].motor_rad||motor_rad>p[table->count-1].motor_rad)return 0;
    for(size_t i=1;i<table->count;i++)if(motor_rad<=p[i].motor_rad) {
        float dx=p[i].motor_rad-p[i-1].motor_rad,t=(motor_rad-p[i-1].motor_rad)/dx;
        *output_rad=p[i-1].output_rad+t*(p[i].output_rad-p[i-1].output_rad);
        *jacobian=(p[i].output_rad-p[i-1].output_rad)/dx;
        *hold=p[i-1].hold_command+t*(p[i].hold_command-p[i-1].hold_command);return 1;
    }
    return 0;
}
#endif

/* 本轮补充计时前完整实现，来源41ca41e。停用原因：用上方经过边界检查的实现替换；仅供对照。 */
#if 0 /* NSE_STABILITY_LEGACY_E563B96 */
#ifndef NSE_STABILITY_CONTROL_H
#define NSE_STABILITY_CONTROL_H
#include <stdint.h>
#include <stddef.h>
#include <math.h>

/* 本地调试快照，不进入CAN线包。原因位可同时存在；无需在Watch里调用控制函数。 */
#define NSE_INHIBIT_LINK 1u
#define NSE_INHIBIT_REMOTE 2u
#define NSE_INHIBIT_GIMBAL 4u
#define NSE_INHIBIT_SHOOTER 8u
#define NSE_INHIBIT_HOME 16u
#define NSE_INHIBIT_HEAT 32u
#define NSE_INHIBIT_AUTH 64u
typedef struct {
    uint32_t tick, inhibit, link_age_ms, transitions;
    uint16_t faults;
    uint8_t gimbal_ready, shooter_ready, enabled, mode, previous_mode;
    float pitch_target, pitch_applied;
} NSEHealthSnapshot;

/* 速度轨迹：停止立即清零；异常/过长dt不补跑积压运动。所有单位由调用者明确。 */
typedef struct { float value; uint32_t last_ms; uint8_t active; } NSERamp;
typedef struct {float position,velocity;uint32_t last_ms;uint8_t active;} NSEPositionTrajectory;
static inline float NSEClamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
static inline float NSERampStep(NSERamp *s,float target,float limit,float accel,float decel,
                               uint32_t now,int active) {
    if (!active || !isfinite(target) || !isfinite(limit) || !isfinite(accel) || !isfinite(decel) ||
        !(limit>0) || !(accel>0) || !(decel>0)) {
        s->value=0;s->active=0;s->last_ms=now;return 0;
    }
    if (!s->active) {s->value=0;s->last_ms=now;s->active=1;return 0;}
    uint32_t elapsed=now-s->last_ms;s->last_ms=now;
    if (!elapsed || elapsed>50u) return s->value;
    target=NSEClamp(target,-limit,limit);
    int braking=target*s->value<0 || fabsf(target)<fabsf(s->value);
    float step=(braking?decel:accel)*elapsed*0.001f;
    s->value=NSEClamp(s->value+NSEClamp(target-s->value,-step,step),-limit,limit);
    return s->value;
}
/* 输出轴角度轨迹（deg）：每步限制速度及加速度，按剩余距离提前制动。
 * 中途反向先减速，不以直接钳到目标的方式制造速度突变。 */
static inline float NSEPositionStep(NSEPositionTrajectory *s,float target,float measured,
                                    uint32_t now,int active,float speed,float accel) {
    if(!active||!isfinite(target)||!isfinite(measured)||!isfinite(speed)||!isfinite(accel)||!(speed>0)||!(accel>0)) {
        s->position=isfinite(measured)?measured:0;s->velocity=0;s->last_ms=now;s->active=0;return s->position;
    }
    if(!s->active){s->position=measured;s->velocity=0;s->last_ms=now;s->active=1;return s->position;}
    uint32_t ms=now-s->last_ms;s->last_ms=now;
    if(!ms)return s->position;
    if(ms>50u){s->position=measured;s->velocity=0;return s->position;}
    float dt=ms*.001f,error=target-s->position;
    float desired=copysignf(fminf(speed,sqrtf(2*accel*fabsf(error))),error);
    float previous_velocity=s->velocity;
    float velocity=s->velocity+NSEClamp(desired-s->velocity,-accel*dt,accel*dt);
    s->position+=(s->velocity+velocity)*.5f*dt;s->velocity=velocity;
    if(fabsf(target-s->position)<.005f && fabsf(velocity)<accel*dt &&
       fabsf(previous_velocity)<=accel*dt){s->position=target;s->velocity=0;}
    return s->position;
}

/* 连杆表使用弧度、最终驱动命令单位。只接受单调装配分支；默认调用方不启用表。 */
typedef struct {float motor_rad, output_rad, hold_command;} NSELinkagePoint;
/* 从静止重力方向建立初始姿态，显式处理零向量、平行和反平行；失败输出单位四元数。 */
static inline int NSEInitialQuaternion(const float a[3],float q[4]) {
    q[0]=1;q[1]=q[2]=q[3]=0;
    float norm=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
    if(!isfinite(norm)||norm<1e-4f)return 0;
    float x=a[0]/norm,y=a[1]/norm,z=NSEClamp(a[2]/norm,-1,1);
    if(z>0.999999f)return 1;
    if(z< -0.999999f){q[0]=0;q[1]=1;return 1;}
    float n=sqrtf((1+z)*(1+z)+x*x+y*y);
    q[0]=(1+z)/n;q[1]=y/n;q[2]=-x/n;return 1;
}
typedef struct {const NSELinkagePoint *points;size_t count;uint8_t enabled;} NSELinkageTable;
static inline int NSELinkageLookup(const NSELinkageTable *table,float motor_rad,
                                  float *output_rad,float *jacobian,float *hold) {
    if(!table || !table->enabled || !table->points || table->count<2 ||
       !isfinite(motor_rad) || !output_rad || !jacobian || !hold) return 0;
    const NSELinkagePoint *p=table->points;int direction=0;
    for(size_t i=0;i<table->count;i++) {
        if(!isfinite(p[i].motor_rad)||!isfinite(p[i].output_rad)||!isfinite(p[i].hold_command))return 0;
        if(i) {
            float dx=p[i].motor_rad-p[i-1].motor_rad,dy=p[i].output_rad-p[i-1].output_rad;
            if(!isfinite(dx)||!isfinite(dy)||dx<1e-5f || !isfinite(dy/dx) ||
               fabsf(dy/dx)<0.01f || fabsf(dy/dx)>100.0f)return 0;
            int next=dy>0?1:-1;if(direction && direction!=next)return 0;direction=next;
        }
    }
    if(motor_rad<p[0].motor_rad||motor_rad>p[table->count-1].motor_rad)return 0;
    for(size_t i=1;i<table->count;i++)if(motor_rad<=p[i].motor_rad) {
        float dx=p[i].motor_rad-p[i-1].motor_rad,t=(motor_rad-p[i-1].motor_rad)/dx;
        *output_rad=p[i-1].output_rad+t*(p[i].output_rad-p[i-1].output_rad);
        *jacobian=(p[i].output_rad-p[i-1].output_rad)/dx;
        *hold=p[i-1].hold_command+t*(p[i].hold_command-p[i-1].hold_command);return 1;
    }
    return 0;
}
#endif
#endif
