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
static inline float NSEClamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
static inline float NSERampStep(NSERamp *s,float target,float limit,float accel,float decel,
                               uint32_t now,int active) {
    if (!active || !isfinite(target) || !(limit>0) || !(accel>0) || !(decel>0)) {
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

/* 连杆表使用弧度、最终驱动命令单位。只接受单调装配分支；默认调用方不启用表。 */
typedef struct {float motor_rad, output_rad, hold_command;} NSELinkagePoint;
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
            if(dx<1e-5f || fabsf(dy/dx)<0.01f || fabsf(dy/dx)>100.0f)return 0;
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
