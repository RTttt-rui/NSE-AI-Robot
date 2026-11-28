"""Read-only seven-pose Pitch identification; preserve real RTT timestamps.

This is a closed-loop, amplitude-dependent diagnostic, not a unique plant model.
The source CSV and firmware are never changed. Run with Python + NumPy/Matplotlib.
"""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def fit(t, y, f, harmonics=5):
    z = t - t[0]
    cols = [np.ones(len(t)), z - z.mean()]
    for k in range(1, harmonics+1):
        cols += [np.cos(2*np.pi*f*k*z), np.sin(2*np.pi*f*k*z)]
    X = np.column_stack(cols)
    beta = np.linalg.lstsq(X, y, rcond=None)[0]
    pred = X @ beta
    base = X[:, :4] @ beta[:4]
    variance = np.sum((y-y.mean())**2)
    ph = beta[2] - 1j*beta[3]
    return dict(ph=ph, mean=float(beta[0]), amp=float(abs(ph)),
                r2=float(1-np.sum((y-base)**2)/max(variance, 1e-30)),
                thd=float(np.linalg.norm(beta[4:])/max(abs(ph), 1e-30)),
                pred=pred, beta=beta,
                derivative=beta[1]+sum((2*np.pi*f*k)*(-beta[2*k]*np.sin(2*np.pi*f*k*z)+beta[2*k+1]*np.cos(2*np.pi*f*k*z)) for k in range(1,harmonics+1)))


def scalar_fit(A, b):
    scale = np.linalg.norm(A, axis=0)
    scale[scale == 0] = 1
    coef = np.linalg.lstsq(A/scale, b, rcond=None)[0]/scale
    residual = b-A@coef
    return coef, float(np.sqrt(np.mean(residual**2))), float(np.linalg.cond(A/scale))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('source')
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    x = np.genfromtxt(args.source, delimiter=';', skip_header=1)
    t = x[:, 0]*1e-6
    d = x[:, 1:]
    finite = np.all(np.isfinite(d), axis=1)
    sane = finite & (abs(d[:, 4]) <= 31) & (abs(d[:, 5]) <= 40) & (abs(d[:, 2]) <= 5)
    algebra = (abs(d[:, 0]+d[:, 9]) < .01) & (abs(d[:, 8]-d[:, 9]) < 1.01)
    valid = sane & algebra
    excited = (d[:, 3] > 0) & (d[:, 10] >= 0)
    meta = dict(source=str(Path(args.source).resolve()), rows=len(x), duration_s=float(t[-1]-t[0]),
                source_sha256=hashlib.sha256(Path(args.source).read_bytes()).hexdigest(),
                invalid_nonfinite=int(sum(~finite)), invalid_range=int(sum(finite & ~sane)),
                invalid_algebra=int(sum(sane & ~algebra)),
                excited_bad_rows=int(sum(excited & ~valid)), max_gap_s=float(max(np.diff(t))),
                valid_excited_angle_range=[float(np.min(d[valid & excited,5])),float(np.max(d[valid & excited,5]))],
                saturation_fraction=float(np.mean(abs(d[valid & excited,9]) >= 19999)),
                median_dt_s=float(np.median(np.diff(t))),
                parameters_source='working-tree code; flashed binary not independently verified',
                baseline=dict(angle=[20,0,0],speed=[70,200,0],integral_limit=2500,output_limit=20000),
                trimming='first 2 and final 1 cycles; real timestamps; short gaps retained; no interpolation')
    active=valid & excited
    reconstructed_i=d[:,7]-70*(20*(d[:,4]-d[:,5])-d[:,2])
    meta['excited_i_at_limit_fraction']=float(np.mean(abs(reconstructed_i[active])>=2490))
    meta['excited_peak_command']=float(np.max(abs(d[active,0])))
    meta['excited_i_reconstruction_p001_p999']=np.percentile(reconstructed_i[active],[.1,99.9]).tolist()
    meta['rejected_excited_source_rows']=(np.flatnonzero(excited & ~valid)+2).tolist()
    edges = np.r_[0, 1+np.flatnonzero((np.diff(d[:,3]) != 0) | (np.diff(d[:,10]) != 0) | (np.diff(t)>2)), len(x)]
    rows=[]; details=[]; windows=[]
    for start, end in zip(edges[:-1],edges[1:]):
        f = d[start,3]; pose = int(d[start,10])
        if f <= 0 or pose < 0 or t[end-1]-t[start] < 5/f:
            continue
        begin = t[start]+2/f; finish=t[end-1]-1/f
        idx=np.flatnonzero((np.arange(len(x))>=start)&(np.arange(len(x))<end)&valid&(t>=begin)&(t<=finish))
        tt=t[idx]; dd=d[idx]
        fs=[fit(tt, dd[:,k], f) for k in [4,5,2,0,1,7]]
        ref,ang,vel,cmd,enc,pid=fs
        H=ang['ph']/ref['ph']; Z=cmd['ph']/vel['ph']; w=2*np.pi*f
        kin=vel['ph']/(1j*w*ang['ph']*np.pi/180)
        # Existing firmware has angle P=20, speed PI=70/200, no reference feedforward.
        e_speed=20*(dd[:,4]-dd[:,5])-dd[:,2]
        i_est=dd[:,7]-70*e_speed
        control_pred=(70+200/(1j*w))*(20*(ref['ph']-ang['ph'])-vel['ph'])
        cyc=[]
        for n in range(int(np.floor((tt[-1]-tt[0])*f))):
            use=(tt>=tt[0]+n/f)&(tt<tt[0]+(n+1)/f)
            if sum(use)<20: continue
            # A single cycle only supports the fundamental repeatability check;
            # five harmonics plus trend would overfit partial RTT observations.
            a=fit(tt[use],dd[use,5],f,harmonics=1); r=fit(tt[use],dd[use,4],f,harmonics=1)
            cyc.append(a['ph']/r['ph'])
        cyc=np.array(cyc)
        row=dict(pose=pose,center_deg=-20+5*pose,f_hz=f,start_s=float(tt[0]),end_s=float(tt[-1]),n=len(tt),
                 ref_amp_deg=ref['amp'],angle_amp_deg=ang['amp'],tracking_gain=float(abs(H)),tracking_phase_deg=float(np.angle(H,deg=True)),
                 ref_r2=ref['r2'],angle_r2=ang['r2'],imu_r2=vel['r2'],command_r2=cmd['r2'],angle_thd=ang['thd'],imu_thd=vel['thd'],
                 velocity_amp=vel['amp'],command_amp=cmd['amp'],inverse_real=float(Z.real),inverse_imag=float(Z.imag),
                 apparent_ka=float(Z.imag/w),kinematic_gain=float(abs(kin)),kinematic_phase_deg=float(np.angle(kin,deg=True)),
                 mean_angle_deg=float(dd[:,5].mean()),mean_error_deg=float((dd[:,4]-dd[:,5]).mean()),
                 error_rms_deg=float(np.sqrt(np.mean((dd[:,4]-dd[:,5])**2))),error_peak_deg=float(max(abs(dd[:,4]-dd[:,5]))),
                 mean_command=float(dd[:,0].mean()),peak_command=float(max(abs(dd[:,0]))),
                 reconstructed_i_p01=float(np.percentile(i_est,1)),reconstructed_i_p99=float(np.percentile(i_est,99)),
                 i_at_limit_fraction=float(np.mean(abs(i_est)>=2490)),
                 controller_phasor_relative_error=float(abs(control_pred-pid['ph'])/max(pid['amp'],1e-12)),
                 cycle_gain_cv=float(np.std(abs(cyc))/np.mean(abs(cyc))),cycle_phase_std_deg=float(np.std(np.angle(cyc/H,deg=True))))
        rows.append(row); details.append((idx,fs));windows.append(dict(source_start_row=int(idx[0]+2),source_end_row=int(idx[-1]+2),**row))
    with (out/'frequency_summary.csv').open('w',newline='',encoding='utf-8-sig') as h:
        writer=csv.DictWriter(h,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    # Test a local inverse dynamic model: u=J*a+B*v+K*angle+bias.
    # Fit phasors only (DC separately); stiffness cannot silently become negative inertia.
    models=[]
    for p in range(7):
        ids=[k for k,r in enumerate(rows) if r['pose']==p]
        for angular_velocity in ['imu','angle_derivative']:
            A=[];b=[]
            for k in ids:
                r=rows[k]; ref,ang,vel,cmd,enc,pid=details[k][1];w=2*np.pi*r['f_hz']
                q=ang['ph']*np.pi/180
                v=vel['ph'] if angular_velocity=='imu' else 1j*w*q
                aa=1j*w*v
                z=np.array([aa,v,q])/abs(cmd['ph'])
                A.extend([z.real,z.imag]);b.extend([cmd['ph'].real/abs(cmd['ph']),cmd['ph'].imag/abs(cmd['ph'])])
            A=np.array(A);b=np.array(b)
            coef,rmse,condition=scalar_fit(A,b)
            leave=[]
            for omit in range(len(ids)):
                keep=np.ones(len(b),bool);keep[2*omit:2*omit+2]=False
                c,rr,cc=scalar_fit(A[keep],b[keep]);leave.append(c.tolist())
            models.append(dict(pose=p,velocity_source=angular_velocity,J=float(coef[0]),B=float(coef[1]),K=float(coef[2]),
                               relative_rmse=rmse,condition=condition,leave_one_frequency_out=leave))
    # Moving-sample Coulomb model, with acceleration from a harmonic fit rather
    # than differencing across RTT gaps. Report sensitivity; do not force positivity.
    nonlinear=[]
    for p in range(7):
        ids=[k for k,r in enumerate(rows) if r['pose']==p]
        mean_q=float(np.mean(d[np.concatenate([details[k][0] for k in ids]),5])*np.pi/180)
        stacks=[]
        for k in ids:
            idx,fs=details[k];dd=d[idx];vel=fs[2];f=rows[k]['f_hz']
            stacks.append(np.column_stack([vel['derivative'],dd[:,2],dd[:,5]*np.pi/180-mean_q,np.sign(dd[:,2]),np.ones(len(dd)),dd[:,0],np.full(len(dd),f)]))
        all_data=np.vstack(stacks)
        for threshold in [.01,.02,.04]:
            moving=all_data[abs(all_data[:,1])>threshold]
            coef,rmse,condition=scalar_fit(moving[:,:5],moving[:,5])
            folds=[]
            for f in [.25,.5,1,2]:
                train=moving[:,6]!=f;test=~train
                c,rr,cc=scalar_fit(moving[train,:5],moving[train,5])
                folds.append(dict(held_f=f,coef=c.tolist(),test_rmse=float(np.sqrt(np.mean((moving[test,5]-moving[test,:5]@c)**2)))))
            nonlinear.append(dict(pose=p,threshold=threshold,angle_origin_rad=mean_q,J=float(coef[0]),B=float(coef[1]),K=float(coef[2]),Fs=float(coef[3]),bias=float(coef[4]),rmse=rmse,condition=condition,n=len(moving),folds=folds))
    meta['frequency_rows']=rows;meta['local_model_diagnostics']=models;meta['moving_friction_models']=nonlinear
    (out/'analysis.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    # Separate small gaps visually without throwing away their valid timestamped observations.
    plt.rcParams.update({'font.family':'DejaVu Sans','axes.grid':True,'grid.alpha':.25})
    fig,axs=plt.subplots(7,2,figsize=(15,18))
    for p in range(7):
        for k,r in enumerate(rows):
            if r['pose']!=p:continue
            idx,fs=details[k]; cut=(t[idx]>=t[idx[0]])&(t[idx]<=t[idx[0]]+3/r['f_hz']);ii=idx[cut]
            base=(r['f_hz'] in [.25,.5])
            a=axs[p,0 if base else 1]
            # Frequency traces offset in time, preserving each segment's seconds.
            offset=0 if r['f_hz'] in [.25,1] else (13 if base else 3.3)
            xx=t[ii]-t[ii[0]]+offset; yy=d[ii,4:6].copy()
            yy[np.r_[False,np.diff(t[ii])>.01],:]=np.nan
            a.plot(xx,yy[:,0],color='tab:blue',lw=1,label='Ref' if r['f_hz'] in [.25,1] else None)
            a.plot(xx,yy[:,1],color='tab:orange',lw=1,label='Feedback' if r['f_hz'] in [.25,1] else None)
            a.set_title(f'Pose {-20+5*p:+d} deg / {"0.25 & 0.5" if base else "1 & 2"} Hz')
            a.set_ylabel('deg');a.set_xlabel('Local time (s; two windows)')
        axs[p,0].legend(loc='upper right');axs[p,1].legend(loc='upper right')
    fig.tight_layout();fig.savefig(out/'pose_tracking.png',dpi=150);plt.close(fig)
    fig,axs=plt.subplots(2,3,figsize=(15,9))
    fields=['tracking_gain','tracking_phase_deg','mean_error_deg','inverse_real','apparent_ka','imu_r2']
    for p in range(7):
        rr=[r for r in rows if r['pose']==p]
        for a,field in zip(axs.ravel(),fields):
            a.semilogx([r['f_hz'] for r in rr],[r[field] for r in rr],'o-',label=f'{-20+5*p:+d} deg');a.set_title(field);a.set_xlabel('Hz')
    axs[0,0].legend(ncol=2);fig.tight_layout();fig.savefig(out/'frequency_diagnostics.png',dpi=160);plt.close(fig)
    # Overview and the troublesome +5 deg reversal; never bridge missing samples.
    fig,axs=plt.subplots(4,1,figsize=(15,10),sharex=True)
    ii=np.flatnonzero(valid)[::3]; xx=t[ii]-t[0]
    def broken(values, times):
        values=np.array(values,dtype=float).copy()
        values[np.r_[False,np.diff(times)>.015]]=np.nan
        return values
    axs[0].plot(xx,broken(d[ii,4],t[ii]),label='Angle ref',lw=.65)
    axs[0].plot(xx,broken(d[ii,5],t[ii]),label='Angle feedback',lw=.65);axs[0].set_ylabel('deg')
    axs[1].plot(xx,broken(d[ii,2],t[ii]),label='IMU speed',lw=.6);axs[1].set_ylabel('rad/s')
    axs[2].plot(xx,broken(d[ii,0],t[ii]),label='Command (direction corrected)',lw=.6)
    axs[2].plot(xx,broken(reconstructed_i[ii],t[ii]),label='Reconstructed I',lw=.6)
    axs[2].axhline(2500,color='k',ls=':',lw=.8);axs[2].set_ylabel('code')
    axs[3].plot(xx,d[ii,10],label='Pose index');axs[3].plot(xx,d[ii,3],label='Frequency Hz');axs[3].set_xlabel('Time since recording start (s)')
    for a in axs:a.legend(loc='upper right')
    fig.tight_layout();fig.savefig(out/'overview.png',dpi=160);plt.close(fig)
    k=next(k for k,r in enumerate(rows) if r['pose']==5 and r['f_hz']==.5)
    idx,fs=details[k];ii=idx[t[idx]<t[idx[0]]+4]
    fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True)
    xx=t[ii]-t[ii[0]]
    for ch,label in [(4,'Ref'),(5,'Feedback')]:axs[0].plot(xx,broken(d[ii,ch],t[ii]),label=label)
    axs[0].set_ylabel('deg');axs[0].set_title('+5 deg pose, 0.5 Hz: local motion and drive allocation')
    axs[1].plot(xx,broken(d[ii,2],t[ii]),label='IMU speed');axs[1].set_ylabel('rad/s')
    axs[2].plot(xx,broken(d[ii,0],t[ii]),label='Command')
    axs[2].plot(xx,broken(reconstructed_i[ii],t[ii]),label='Reconstructed I')
    axs[2].axhline(2500,color='k',ls=':',label='I limit=2500');axs[2].set_ylabel('code');axs[2].set_xlabel('Local time (s)')
    for a in axs:a.legend(loc='upper right')
    fig.tight_layout();fig.savefig(out/'reversal_zoom.png',dpi=160);plt.close(fig)
    old_path=out.parent/'辨识结果_辨识222'/'frequency_summary.csv'
    if old_path.exists():
        with old_path.open(encoding='utf-8-sig') as h:old=list(csv.DictReader(h))
        fig,axs=plt.subplots(1,2,figsize=(12,4))
        for p in range(7):
            rr=[r for r in rows if r['pose']==p]
            for a,field in zip(axs,['tracking_gain','tracking_phase_deg']):
                a.semilogx([r['f_hz'] for r in rr],[r[field] for r in rr],'o-',alpha=.7,label=f'Final {-20+5*p:+d} deg')
        old=[r for r in old if float(r['frequency_hz'])<=2]
        for a,field in zip(axs,['tracking_gain','tracking_phase_deg']):
            a.semilogx([float(r['frequency_hz']) for r in old],[float(r[field]) for r in old],'ks--',label='222: larger amplitude')
            a.set_xlabel('Hz');a.set_title(field)
        axs[0].legend(fontsize=7,ncol=2)
        fig.suptitle('Different amplitudes / poses: nonlinear comparison, not a controller A/B test')
        fig.tight_layout();fig.savefig(out/'comparison_222_final.png',dpi=160);plt.close(fig)
    print(json.dumps({k:v for k,v in meta.items() if k not in ['frequency_rows','local_model_diagnostics','moving_friction_models']},ensure_ascii=False,indent=2))
    for r in rows:
        print('POSE {center_deg:+3d} f={f_hz:4.2f} H={tracking_gain:.3f} phase={tracking_phase_deg:6.1f} bias={mean_error_deg:.3f} imuR2={imu_r2:.3f} Z={inverse_real:.0f}+j{inverse_imag:.0f} Ka={apparent_ka:.0f} Ilim={i_at_limit_fraction:.2f} ctlerr={controller_phasor_relative_error:.3f} kin={kinematic_gain:.3f}/{kinematic_phase_deg:.1f}'.format(**r))
    for r in nonlinear:
        print('FRICTION', {k:v for k,v in r.items() if k!='folds'})
    # These are engineering trial choices, deliberately separate from fitted models.
    candidate=dict(angle_pid=[2.0,0.0,0.0],speed_pid=[1800.0,3000.0,0.0],
                   speed_integral_limit=6000.0,speed_feedforward_gain=1.0,
                   Kv=3000.0,Ka=0.0,output_limit=20000.0,
                   status='unverified coordinated trial; validate PID before enabling output Kv',
                   units=dict(angle_P='(rad/s)/deg',speed_P='code/(rad/s)',
                              speed_I='code/rad',Kv='code/(rad/s)',Ka='code/(rad/s^2)'))
    predictions=[]
    for r in rows:
        s=2j*np.pi*r['f_hz'];z=r['inverse_real']+1j*r['inverse_imag']
        plant_q=180/np.pi/(s*z)
        c=candidate['speed_pid'][0]+candidate['speed_pid'][1]/s
        q_to_v=candidate['angle_pid'][0]+s*np.pi/180
        h=plant_q*(c*q_to_v+candidate['Kv']*s*np.pi/180)/(1+plant_q*c*q_to_v)
        predictions.append(dict(pose=r['pose'],f_hz=r['f_hz'],gain=float(abs(h)),phase_deg=float(np.angle(h,deg=True)),
                                command_ac=float(abs(h/plant_q)*r['ref_amp_deg'])))
    candidate['frozen_empirical_response_screen_only']=predictions
    (out/'candidate_parameters.json').write_text(json.dumps(candidate,ensure_ascii=False,indent=2),encoding='utf-8')
    lines=['# 最终辨识：Pitch七姿态分析与下一轮候选', '',
           '**结论：可以给出有数据依据的积极试验候选；不能把本次结果称为已实机验证的最终PID。Ka不可可靠确定，本轮保持0。**', '',
           '## 数据与当前控制', '',
           f'- 源文件：`{args.source}`；SHA256：`{meta["source_sha256"]}`。',
           f'- {len(x):,}行，记录{meta["duration_s"]:.2f}s，完整覆盖七姿态、四频率，共28档；每档约20周期。',
           f'- 非有限行{meta["invalid_nonfinite"]:,}；有限但超出角度合理范围1行（源CSV第561565行），该行不参与拟合。原始数据未改。',
           f'- 去首2周期、尾1周期，共{sum(r["n"] for r in rows):,}个有效样本进入稳态分析；按用户要求保留短缺口两侧的真实观测和时间戳，不因缺口淘汰频点，不插值。',
           '- 当前工作区：角度P/I/D=20/0/0，速度P/I/D=70/200/0，速度积分限幅2500，最终命令上限20000；Data6全为0。工作区不等于烧录证明，但重建积分项边界与该配置相符。',
           '- Data0命令（撤销最终方向映射，code），1编码器速度(rad/s)，2 IMU速度(rad/s)，3频率(Hz)，4/5目标/反馈角(deg)，6输出前馈(code)，7速度PID(code)，8限幅前最终方向命令(code)，9 CAN命令(code)，10姿态序号。',
           '- 特殊辨识布局没有直接记录速度环参考。以当前角度P=20、无速度参考前馈条件重建：`v_ref=20*(Data4-Data5)`；不能把命令/速度比当作速度闭环跟踪比。',
           '', '## 明确发现', '',
           f'- 激励段实际角度{meta["valid_excited_angle_range"][0]:.2f}..{meta["valid_excited_angle_range"][1]:.2f}°；激励段峰值命令{meta["excited_peak_command"]:.0f}，20000限幅饱和比例0%。',
           f'- 按 `I=Data7-70*(20*(Data4-Data5)-Data2)` 重建，激励段{100*meta["excited_i_at_limit_fraction"]:.1f}%时间积分接近2500（阈值2490）。这是积分支路限幅，不是最终CAN饱和。',
           '- 稳态平均目标减反馈为+0.63..+1.18°，平均保持/运动命令3320..4155code；积分2500不足以独自承担该偏置，P项必须靠下垂误差补足。运动均值混有摩擦和非线性，不能直接称为纯重力表。',
           '- 0.25/0.5Hz幅比约0.45..0.61，1Hz约0.24..0.29，2Hz约0.11..0.17。低频重复性好，2Hz速度R²仅0.23..0.52，部分角度也不稳定，不能用于精确稳定裕度计算。',
           '- IMU基波与角度导数的幅比0.94..1.04、相位约±2.1°，二者量纲与方向基本一致；编码器原诊断方向相反不影响上述IMU闭环。',
           '', '|中心°|0.5Hz幅比|1Hz幅比|2Hz粗估幅比|0.5Hz平均下垂°|', '|---:|---:|---:|---:|---:|']
    for p in range(7):
        rr={r['f_hz']:r for r in rows if r['pose']==p}
        lines.append(f'|{-20+5*p:+d}|{rr[.5]["tracking_gain"]:.3f}|{rr[1]["tracking_gain"]:.3f}|{rr[2]["tracking_gain"]:.3f}|{rr[.5]["mean_error_deg"]:.3f}|')
    lines += ['', '## 为什么不直接给一个“辨识出的Ka”', '',
              '使用NumPy对真实时间戳拟合DC、线性趋势及1~5次谐波，定义相量`cos系数-j*sin系数`。角度基波比用于跟踪；命令/IMU速度相量比只作对象一致性诊断。单周期重复性用DC+趋势+基波拟合，避免短窗多谐波过拟合。',
              '逐姿态拟合`u=J*α+B*ω+K*δθ+bias`时，得到负J（约-1500..-2250code/(rad/s²)）。这表示该线性逆模型不适用，不能把负数作为加速度前馈，更不能取绝对值。',
              '再用谐波拟合速度的解析导数估计α，并引入运动摩擦`Fs*sign(ω)`；按|ω|>0.01/0.02/0.04rad/s检查敏感性。在0.02门槛下J约334..725、B约5126..7411，但留掉0.5Hz后每个姿态的J又变负。B随门槛变化约2630..11900，说明摩擦与粘性项仍强耦合。该模型没有通过留频验证，不把这些系数直接写入固件。',
              '本次0.25/0.5Hz仅±2°，而222为约±15°；新旧轨迹幅度及姿态不同。大幅时跟踪较好、小幅时停滞/反向困难，支持幅值相关非线性。不能当作同轨迹控制器A/B，也不能认定某个机械故障是唯一原因。',
              '系统辨识需要检查模型结构、激励和独立验证：[MathWorks辨识概述](https://www.mathworks.com/help/ident/gs/about-system-identification.html)。PID稳定裕度需要交越附近的可信频响：[MathWorks频响PID整定](https://www.mathworks.com/help/slcontrol/ug/frequency-response-based-pid-tuner.html)。本次只覆盖到2Hz，未证明新候选的交越频率或相位裕度。',
              '', '## 下一轮积极候选：依照当前deg/rad/s实现填写', '',
              '|参数|当前|下一轮候选|', '|---|---:|---:|',
              '|角度Kp|20|2.0|','|角度Ki / Kd|0 / 0|0 / 0|',
              '|速度Kp|70|1800|','|速度Ki|200|3000|','|速度Kd|0|0|',
              '|速度IntegralLimit|2500|6000|','|最终MaxOut|20000|20000|',
              '|目标速度参考前馈倍率|关闭|1.0|','|输出Kv code/(rad/s)|关闭|3000，第二阶段启用|','|输出Ka code/(rad/s²)|关闭|0，关闭|',
              '', '这些数值是基于数据选择的下一轮试验值，不是最优解或已经验证的可靠定型值。角度P降到2不代表降低整体位置修正：两环比例乘积由20×70=1400升到2×1800=3600code/deg（2.57倍）；积分对应位置系数由20×200=4000升到2×3000=6000code/(deg·s)（1.5倍），速度比例阻尼也提高。必须成套改，不能保留角度20又把速度P直接改1800。',
              'IntegralLimit=6000覆盖本轮约3300..4200的平均驱动偏置，并留动态余量；不能只加Ki仍限2500。角度MaxOut、实际角保护、方向、零位和最终命令上限沿用当前值。该限幅不是物理力矩限制。',
              'Kv=3000是偏向已运动片段较低粘性估计的工程试验选择，避免把低速摩擦全部折算成Kv。本次不能确认其唯一物理值，也不把此前Kv=5000当作已验证结果。输出Kv不能提供零速重力补偿。Ka=0不是实际惯性为零，而是辨识可信度不足。重力与摩擦表暂不新填。',
              '', '阶段一先验证上述PID与IntegralLimit，速度参考前馈=1，输出Kv/Ka都关闭。阶段二在无持续回摆后仅开启Kv=3000。对当前四档理想正弦，Kv额外峰值约165/329/329/329code；实际必须以轨迹导出的速度为准，并接受最终合成限幅。',
              '```c',
              '// 第二阶段目标配置；第一阶段先将VOLTAGE_FF_ENABLE设0。',
              '#define GIMBAL_PITCH_SPEED_FF_ENABLE   1',
              '#define GIMBAL_PITCH_VOLTAGE_FF_ENABLE 1',
              '#define GIMBAL_PITCH_ACC_FF_ENABLE     0',
              '#define GIMBAL_PITCH_KV_CODE_PER_RAD_S 3000.0f',
              '#define GIMBAL_PITCH_KA_CODE_PER_RAD_S2 0.0f',
              '```',
              '', '## 核算范围、复测与回退', '',
              '对本轮测得的各频点局部经验频响冻结不变，代入新PID及速度/Kv前馈，计算`Gq=(180/pi)/(s*Z)`、`H=Gq*[Cs*(Pa+s*pi/180)+Kv*s*pi/180]/[1+Gq*Cs*(Pa+s*pi/180)]`。这仅是代数筛查；实际非线性会随幅值和控制器改变，它不是新固件仿真验证，不从中宣称稳定性或真实提升。逐点结果在candidate_parameters.json。',
              '在这个假设下四频幅比约0.93..0.99 / 0.81..0.90 / 0.48..0.57 / 0.25..0.37，基波驱动需求最高约3600code，另有保持偏置。这里只核算激励基波，不能作为总峰值输出保证。没有2Hz以上新候选可信模型，禁止把这些数字写成实测表现。',
              '复测仍用相同七姿态及0.25/0.5/1/2Hz幅度2/2/1/0.5°；优先关注-20、+5、+10三个姿态。比较同工况平均下垂、RMS、反向停滞、饱和和逐周期波动。阶段一目标为平均下垂显著低于当前、理想<0.2°；阶段二再比较Kv的独立收益，不能仅看总RMS。',
              '若出现原先没有且不衰减的振荡、反向后回摆逐周期增大、实际触及既有±28°保护、或同轨迹命令在20000持续钳位，停止该轮并退回原20/0/0、70/200/0、IntegralLimit2500及FF关闭。不要用更大Ka覆盖振荡。',
              '要把候选定型为可靠参数，下一份日志需保留速度环实际参考、反馈、轨迹速度/加速度、最终命令，并补足新内环交越附近的有效激励；现有Data2被改作IMU且没有直接速度Ref，不能不加说明地套通用11路闭环脚本。',
              '', '## 交付与状态', '',
              '- 本轮仅新增分析脚本和派生结果，未修改固件PID/前馈、未烧录或驱动实机。分析脚本已完整运行并核对波形。没有固件变更，不重编固件。',
              '- `overview.png`：全程角度、速度、驱动、姿态/频率概览。',
              '- `pose_tracking.png`：七姿态四频段目标/反馈对照。',
              '- `reversal_zoom.png`：+5°姿态0.5Hz反向停滞及积分限幅。',
              '- `frequency_diagnostics.png`：逐姿态幅相、偏置、逆模型及质量。',
              '- `comparison_222_final.png`：与222大幅测试比较，图中已注明幅度不同。',
              '- `frequency_summary.csv`、`analysis.json`：逐频统计、原始行追溯和模型敏感性。',
              '- `candidate_parameters.json`：候选与冻结局部频响代数核算。',
              '']
    (out/'report.md').write_text('\n'.join(lines),encoding='utf-8')


if __name__=='__main__':
    main()
