"""真实PID C回归：合成前馈抗饱和、反向制动余量及旧接口行为；不连接硬件。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
REPO = ROOT.parent


def read(name):
    return re.sub(r"^#include[^\n]*", "", (ROOT/name).read_text(encoding="utf-8"), flags=re.M)


old = subprocess.run(["git", "show", "3c0948f:NSEonLu/modules/algorithm/controller.c"],
                     cwd=REPO, check=True, capture_output=True, encoding="utf-8").stdout
legacy = re.search(r"^float PIDCalculate\([^\n]*\)\s*\{.*?^\}", old, re.M|re.S).group(0)
legacy = legacy.replace("float PIDCalculate(", "float PIDCalculate3c0948f(", 1)

stubs = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <float.h>
static float test_dt=.001f;
static float DWT_GetDeltaT(uint32_t *count) { ++*count; return test_dt; }
static void near(float a,float b) { assert(isfinite(a)&&isfinite(b)&&fabsf(a-b)<.01f); }
'''
cases = r'''
int main(void) {
    PIDInstance p;
    PID_Init_Config_s cfg={.Kp=3000,.Ki=0,.Kd=0,.MaxOut=10000,.DeadBand=.01f,
        .Improve=PID_Integral_Limit,.IntegralLimit=1500};
    // 相反方向的大反馈可以超过MaxOut，合成驱动需求仍合法；MaxOut从不被临时改写。
    PIDInit(&p,&cfg);
    near(PIDCalculateWithFeedforward(&p,0,-5,20000),-15000);
    near(p.Output+20000,5000);near(p.MaxOut,10000);
    PIDInit(&p,&cfg);
    near(PIDCalculateWithFeedforward(&p,0,5,-20000),15000);
    near(p.Output-20000,-5000);
    PIDInit(&p,&cfg);
    near(PIDCalculateWithFeedforward(&p,0,-10,20000),-30000);
    near(p.Output+20000,-10000);

    // 反馈自身已经超过MaxOut，只要合成未饱和，积分仍可发挥作用。
    cfg.Ki=100;
    PIDInit(&p,&cfg);
    near(PIDCalculateWithFeedforward(&p,0,-4,18000),-12000.4f);
    near(p.Iout,-.4f);near(p.ITerm,-.4f);near(p.Last_ITerm,-.4f);
    PIDInit(&p,&cfg);
    near(PIDCalculateWithFeedforward(&p,0,4,-18000),12000.4f);near(p.Iout,.4f);

    // 对正/负合成饱和分别冻结继续向外的I增量，反向增量仍释放。
    cfg.Kp=1;
    PIDInit(&p,&cfg);
    PIDCalculateWithFeedforward(&p,0,1,20000);near(p.Iout,0);near(p.ITerm,0);
    PIDInit(&p,&cfg);
    PIDCalculateWithFeedforward(&p,0,-1,-20000);near(p.Iout,0);near(p.ITerm,0);
    cfg.Kp=0;
    PIDInit(&p,&cfg);p.Iout=10;
    PIDCalculateWithFeedforward(&p,0,-1,20000);near(p.Iout,9.9f);
    PIDInit(&p,&cfg);p.Iout=-10;
    PIDCalculateWithFeedforward(&p,0,1,-20000);near(p.Iout,-9.9f);

    // I幅值钳位与最终驱动抗饱和独立；记录的ITerm是真正接受的增量。
    PIDInit(&p,&cfg);p.Iout=1499;
    PIDCalculateWithFeedforward(&p,0,50,0);near(p.Iout,1500);near(p.ITerm,1);
    PIDCalculateWithFeedforward(&p,0,50,0);near(p.Iout,1500);near(p.ITerm,0);
    PIDInit(&p,&cfg);p.Iout=-1499;
    PIDCalculateWithFeedforward(&p,0,-50,0);near(p.Iout,-1500);near(p.ITerm,-1);

    // 梯形积分过零后实际增量与当前误差可能方向不同，必须以delta_i判饱和。
    cfg.Improve|=PID_Trapezoid_Intergral;
    PIDInit(&p,&cfg);p.Last_Err=3;
    PIDCalculateWithFeedforward(&p,0,-1,20000);near(p.Iout,0);near(p.ITerm,0);
    PIDInit(&p,&cfg);p.Last_Err=-3;
    PIDCalculateWithFeedforward(&p,0,1,20000);assert(p.Iout<0);

    // 死区不能重构历史P/D；无效输入、dt或不支持的输出滤波清空增量历史。
    PIDInit(&p,&cfg);p.Pout=20000;p.Dout=123;p.Iout=80;
    near(PIDCalculateWithFeedforward(&p,0,0,20000),0);near(p.Output,0);near(p.ITerm,0);
    float invalid[]={NAN,INFINITY,-INFINITY};
    for(unsigned k=0;k<3;++k) {
        PIDInit(&p,&cfg);p.Iout=100;
        near(PIDCalculateWithFeedforward(&p,0,1,invalid[k]),0);near(p.Iout,0);near(p.Last_ITerm,0);
        PIDInit(&p,&cfg);p.Iout=100;
        near(PIDCalculateWithFeedforward(&p,invalid[k],1,0),0);near(p.Iout,0);
        PIDInit(&p,&cfg);p.Iout=100;
        near(PIDCalculateWithFeedforward(&p,0,invalid[k],0),0);near(p.Iout,0);
    }
    float bad_dt[]={0,1,NAN,-.001f};
    for(unsigned k=0;k<4;++k) {
        test_dt=bad_dt[k];PIDInit(&p,&cfg);p.Iout=100;
        near(PIDCalculateWithFeedforward(&p,0,1,0),0);near(p.Iout,0);near(p.MaxOut,10000);
    }
    test_dt=.001f;
    cfg.Improve|=PID_OutputFilter;
    PIDInit(&p,&cfg);p.Iout=100;
    near(PIDCalculateWithFeedforward(&p,0,1,0),0);near(p.Iout,0);
    cfg.Improve=PID_Integral_Limit;cfg.Kp=FLT_MAX;
    PIDInit(&p,&cfg);
    near(PIDCalculateWithFeedforward(&p,0,2,0),0);near(p.Iout,0);

    // 普通接口逐样本和3c0948f旧算法完整状态一致，包含死区、滤波和异常dt。
    cfg=(PID_Init_Config_s){.Kp=23,.Ki=17,.Kd=.2f,.MaxOut=200,.DeadBand=.03f,
        .Improve=PID_Integral_Limit|PID_Trapezoid_Intergral|PID_Derivative_On_Measurement|
                 PID_DerivativeFilter|PID_OutputFilter,
        .IntegralLimit=45,.Derivative_LPF_RC=.01f,.Output_LPF_RC=.002f};
    PIDInstance oldp,newp;PIDInit(&oldp,&cfg);PIDInit(&newp,&cfg);
    for(unsigned k=0;k<2000;++k) {
        test_dt=(k%173==0)?1.0f:.001f;
        float ref=(k%101==0)?0:12*sinf(k*.037f);
        float fb=(k%101==0)?0:7*cosf(k*.029f);
        float a=PIDCalculate3c0948f(&oldp,fb,ref),b=PIDCalculate(&newp,fb,ref);
        near(a,b);assert(memcmp(&oldp,&newp,sizeof(oldp))==0);
    }
    puts("PASS: unbounded feedback cancellation, merged-demand anti-windup/unwind, I bounds, deadband/invalid guards");
    puts("PASS: ordinary PID exactly matches 3c0948f over 2000 filtered/limited/guarded samples");
}
'''
with tempfile.TemporaryDirectory(prefix="nse_pid_ff_") as directory:
    tmp=Path(directory);source=tmp/"test.c";exe=tmp/"test.exe"
    source.write_text("\n".join([stubs,read("modules/algorithm/controller.h"),
                                read("modules/algorithm/controller.c"),legacy,cases]),encoding="utf-8")
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror",str(source),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=20)
