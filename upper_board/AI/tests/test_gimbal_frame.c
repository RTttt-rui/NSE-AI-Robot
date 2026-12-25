/* Host-side geometry verification: gcc -std=c11 -O2 -Wall -Wextra -Werror
 * AI/tests/test_gimbal_frame.c -lm -o build/test_gimbal_frame.exe
 * Tests the same header used by the firmware, without HAL/RTOS dependencies. */
#include "../../modules/imu/gimbal_frame.h"
#include <assert.h>
#include <stdio.h>

static void rotation(const float q[4], float r[3][3])
{
    float w=q[0], x=q[1], y=q[2], z=q[3];
    r[0][0]=1-2*(y*y+z*z); r[0][1]=2*(x*y-w*z); r[0][2]=2*(x*z+w*y);
    r[1][0]=2*(x*y+w*z); r[1][1]=1-2*(x*x+z*z); r[1][2]=2*(y*z-w*x);
    r[2][0]=2*(x*z-w*y); r[2][1]=2*(y*z+w*x); r[2][2]=1-2*(x*x+y*y);
}

static float angle_delta(float a, float b)
{
    return atan2f(sinf(a-b), cosf(a-b));
}

int main(void)
{
    const float gyro[3]={0.2f,0.3f,-0.4f};
    float out[4], angles[3], rates[2];
    float q[4]={1,0,0,0};
    assert(GimbalFrameFromIMU(q,gyro,out,angles,rates));
    assert(out[0]==1 && angles[0]==0 && angles[1]==0 && angles[2]==0);
    assert(fabsf(rates[0]+0.4f)<1e-6f && fabsf(rates[1]+0.3f)<1e-6f);

    // Positive yaw stays left-positive; positive raw Y tilt becomes gun-up.
    for (int axis=1;axis<=3;++axis)
    {
        q[0]=cosf(0.25f); q[1]=q[2]=q[3]=0; q[axis]=sinf(0.25f);
        assert(GimbalFrameFromIMU(q,gyro,out,angles,rates));
        int slot=axis==1?2:(axis==2?1:0);
        assert(fabsf(angles[slot]-(axis==3?0.5f:-0.5f))<1e-5f);
    }

    // User's measured gun-up sample must point forward and upward after alignment.
    q[0]=0.95521f; q[1]=-0.0399f; q[2]=0.2930f; q[3]=0.01129f;
    assert(GimbalFrameFromIMU(q,gyro,out,angles,rates));
    float r[3][3]; rotation(out,r);
    assert(r[0][0]>0.8f && r[2][0]>0.55f);
    assert(fabsf(angles[1]*57.2957795f+34.10125f)<0.01f);
    assert(fabsf(angles[0]*57.2957795f+0.12543f)<0.01f);

    // Independent matrix composition and finite-difference angular rates
    // verify coupled rotations, multiplication order and gyro projection.
    for (int k=1;k<=1000;++k)
    {
        float norm=0;
        for (int i=0;i<4;++i) {q[i]=sinf(k*(i+1)*0.37f);norm+=q[i]*q[i];}
        for (int i=0;i<4;++i) q[i]/=sqrtf(norm);
        assert(GimbalFrameFromIMU(q,gyro,out,angles,rates));
        float raw[3][3]; rotation(q,raw); rotation(out,r);
        const float c[3]={-1,-1,1};
        for (int i=0;i<3;++i)
            for (int j=0;j<3;++j) assert(fabsf(r[i][j]-c[i]*raw[i][j]*c[j])<2e-5f);

        if (fabsf(cosf(angles[1]))<0.2f) continue;
        float w=q[0],x=q[1],y=q[2],z=q[3],h=0.00005f;
        float next[4]={w+h*(-x*gyro[0]-y*gyro[1]-z*gyro[2]),
                       x+h*(w*gyro[0]+y*gyro[2]-z*gyro[1]),
                       y+h*(w*gyro[1]+z*gyro[0]-x*gyro[2]),
                       z+h*(w*gyro[2]+x*gyro[1]-y*gyro[0])};
        float next_out[4],next_angles[3],next_rates[2];
        assert(GimbalFrameFromIMU(next,gyro,next_out,next_angles,next_rates));
        assert(fabsf(angle_delta(next_angles[0],angles[0])/(2*h)-rates[0])<0.02f);
        assert(fabsf((next_angles[1]-angles[1])/(2*h)-rates[1])<0.02f);
    }

    q[0]=NAN;
    assert(!GimbalFrameFromIMU(q,gyro,out,angles,rates));
    assert(out[0]==1 && out[1]==0 && angles[0]==0 && rates[0]==0);
    q[0]=0.70710678f;q[1]=0;q[2]=0.70710678f;q[3]=0;
    assert(GimbalFrameFromIMU(q,gyro,out,angles,rates));
    assert(isfinite(angles[1]) && rates[0]==0 && isfinite(rates[1]));
    puts("PASS: axis directions, measured q, 1000 matrix/rate cases, invalid q and pitch singularity");
    return 0;
}
