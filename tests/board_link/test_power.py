"""Check production C++ allocation/limiter, including a runtime heap-allocation counter."""
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
FOLDER=ROOT/"NSE-AI-Roboat/modules/powercontrol"
CODE=r'''
#include "power_manager.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <limits>
static unsigned allocations;
void*operator new(std::size_t n){allocations++;void*p=std::malloc(n);if(!p)std::abort();return p;}
void operator delete(void*p)noexcept{std::free(p);}
void operator delete(void*p,std::size_t)noexcept{std::free(p);}
int main(){
 motor_power_init_t linear{0,1,0,0,0,0,1};MotorPower m(linear);
 double current=10;double k=m.limiter(&current,0,5);
 assert(std::abs(k-.5)<1e-9&&std::abs(current-5)<1e-9);
 current=-10;m.limiter(&current,0,5);assert(std::abs(current+5)<1e-9);
 current=10;m.limiter(&current,0,0);assert(current==0);
 current=std::numeric_limits<double>::quiet_NaN();m.limiter(&current,0,5);assert(current==0);
 current=10;m.limiter(&current,std::numeric_limits<double>::infinity(),5);assert(current==0);
 MotorPower quadratic(motor_power_init_t{0,0,0,0,1,0,1});
 current=10;quadratic.limiter(&current,0,25);assert(std::abs(current-5)<1e-9);
 ChassisPowerManager manager(&m,&m,&m,&m);
 allocations=0;
 for(unsigned step=0;step<10000;step++){
  for(unsigned i=0;i<4;i++)manager.updateMotorError(i,(step+i)%900);
  manager.allocatePower(80);assert(manager.getTotalPowerLimit()<=80.000001);
 }
 assert(allocations==0);
 manager.allocatePower(std::numeric_limits<double>::quiet_NaN());assert(manager.getTotalPowerLimit()==0);
 manager.allocatePower(0);assert(manager.getTotalPowerLimit()==0);
 // 100W配置保留现有2%余量，分配之和为98W；不关闭模型或越过预算。
 manager.allocatePower(100);assert(std::abs(manager.getTotalPowerLimit()-98)<1e-9);
 puts("PASS: production power linear/quadratic limits, invalid inputs and zero periodic allocations");
}
'''
with tempfile.TemporaryDirectory(prefix="nse_power_") as directory:
    source=Path(directory)/"test.cpp";exe=Path(directory)/"test.exe"
    source.write_text(CODE,encoding="utf-8")
    subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror","-I"+str(FOLDER),
                    str(source),str(FOLDER/"power_manager.cpp"),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
