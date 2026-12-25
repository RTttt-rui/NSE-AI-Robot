"""验证相位符号、已知增益/延迟、低相干拒绝和停机分段；不连接硬件。"""
import importlib.util
from pathlib import Path

import numpy as np

root=Path(__file__).resolve().parents[3]
path=root/"skills/gimbal-feedforward-tuning/scripts/compare_waveforms.py"
spec=importlib.util.spec_from_file_location("waveforms",path)
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

fs=1000
t=np.arange(1000)/fs
r=np.sin(2*np.pi*6*t)+.1*np.sin(2*np.pi*23*t)
y=.7*(np.sin(2*np.pi*6*(t-.02))+.1*np.sin(2*np.pi*23*(t-.02)))
clip=np.c_[r,y]
result=module.pair_spectrum([clip]*12,(0,1),fs,1000)
k=6
assert result["supported"][k]
assert abs(result["gain"][k]-.7)<.001
assert abs(result["phase_deg"][k]-(-43.2))<.05
assert result["coherence"][k]>.999

# 每段只有96ms不能凭FFT或零填充声称得到6Hz相位。
short=module.pair_spectrum([clip[:96]]*20,(0,1),fs,96)
assert not np.any(short["supported"][short["frequency_hz"]<3/.096])

# 相同输入而输出半数反相，互谱相干性必须拒绝。
bad=module.pair_spectrum([clip]*10+[np.c_[r,-y]]*10,(0,1),fs,1000)
assert bad["coherence"][k]<1e-10 and not bad["supported"][k]

timestamp=np.r_[np.arange(100)*.001,1+np.arange(100)*.001]
assert module.continuous_spans(timestamp,np.ones(200,bool))==[(0,100),(100,200)]
valid=np.ones(200,bool);valid[30:40]=False
assert module.continuous_spans(timestamp,valid)==[(0,30),(40,100),(100,200)]

# 短缺样同属一个运行段，只有超过2秒的有效观测间隔才分开。
assert len(module.operation_groups(timestamp,valid,2))==1
timestamp2=np.r_[np.arange(100)*.001,3+np.arange(100)*.001]
assert len(module.operation_groups(timestamp2,np.ones(200,bool),2))==2

# 模拟每240ms仅观察前120ms：实际时间非均匀拟合仍恢复6Hz的已知幅相。
tt=np.arange(15_000)/fs
mask=(np.arange(len(tt))%240)<120
tt=tt[mask]
xx=np.c_[np.sin(2*np.pi*6*tt),.7*np.sin(2*np.pi*6*(tt-.02))]
groups=module.operation_groups(tt,np.ones(len(tt),bool),2)
sparse=module.sparse_harmonic_spectrum(tt,xx,groups,(0,1),np.array([6.]),1)
assert sparse["supported"][0]
assert abs(sparse["gain"][0]-.7)<1e-6
assert abs(sparse["phase_deg"][0]+43.2)<1e-6

# 自动频带扫描恢复非6Hz目标，避免把默认关注频点误当成实际激励。
xx2=np.c_[np.sin(2*np.pi*4*tt),.8*np.sin(2*np.pi*4*(tt-.01))]
scan=module.sparse_harmonic_spectrum(tt,xx2,groups,(0,1),np.arange(1.,13.),1)
assert scan["frequency_hz"][np.argmax(scan["ref_psd"])]==4
assert np.all(scan["frequency_hz"][np.argmax(scan["window_ref_r2"],axis=1)]==4)

grid=np.arange(1000)/fs
trace=np.zeros((len(grid),11));trace[:,0]=np.rad2deg(np.floor(np.arange(1000)/10)*.01*.2)
trace[:,4]=.2
consistent=module.trajectory_consistency(grid,trace,[(0,1000)])
assert consistent["transitions"]>50 and consistent["residual_gt_2deg_count"]==0
trace[500:,0]+=10
assert module.trajectory_consistency(grid,trace,[(0,1000)])["residual_gt_2deg_count"]==1
print("PASS: known 0.7 gain / -43.2deg phase; short-window and low-coherence refusal; no bridging stops")
print("PASS: >2s operation grouping; sparse true-time 6Hz phase recovery without interpolating gaps")
print("PASS: automatic scan identifies 4Hz instead of forcing 6Hz")
print("PASS: continuous reference ramp accepted; unexplained 10deg target jump detected")
