"""11路RTT配对波形与分段互谱；不跨停机插值，不把短窗相位当稳态频响。"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def continuous_spans(t, valid, gap=.003):
    edges = np.flatnonzero(np.r_[True, (np.diff(t)>gap)|(~valid[:-1])|(~valid[1:]), True])
    return [(a,b) for a,b in zip(edges[:-1],edges[1:]) if valid[a]]


def operation_groups(t, valid, gap=2.0):
    """用户口径：相邻有效观测超过2s才分运行段；短缺口保留真实时间，不补点。"""
    ids=np.flatnonzero(valid)
    if not len(ids):return []
    edges=np.flatnonzero(np.r_[True,np.diff(t[ids])>gap,True])
    return [ids[a:b] for a,b in zip(edges[:-1],edges[1:])]


def trajectory_consistency(t, x, spans):
    """同一密集观测段内核对目标角增量与轨迹速度积分，排除目标限位干预。"""
    records=[]
    for a,b in spans:
        z=x[a:b][:,[0,4,5]]
        updates=a+1+np.flatnonzero(np.any(abs(np.diff(z,axis=0))>1e-5,axis=1))
        for i,j in zip(updates[:-1],updates[1:]):
            duration=t[j]-t[i]
            if not(.004<=duration<=.03) or max(abs(x[[i,j],0]))>=59:continue
            delta=x[j,0]-x[i,0]
            expected=np.rad2deg(.5*(x[i,4]+x[j,4])*duration)
            records.append([t[j],delta,expected,delta-expected])
    if not records:return {"transitions":0}
    z=np.array(records)
    return dict(transitions=len(z),residual_abs_p50_p95_max_deg=np.quantile(abs(z[:,3]),[.5,.95,1]).tolist(),
                residual_gt_2deg_count=int(sum(abs(z[:,3])>2)),
                worst_time_delta_expected_residual=z[np.argsort(abs(z[:,3]))[-4:]].tolist(),
                interpretation="角目标突跳不能由所给轨迹速度解释；可能有目标切换/规划重置；不能据此唯一认定协议或上位机错误")


def sparse_harmonic_spectrum(t, x, groups, pair, frequencies, duration):
    """实际时间戳上的带DC/趋势正弦最小二乘，再平均同频复相量的互积。

    不插值穿越缺口；功率是同频幅值平方/2，不能冒充均匀Welch PSD。
    非平稳真实目标的结果仅用于粗略跟踪诊断，不是精确LTI对象频响。
    """
    values=[]; centers=[]; ref_r2=[]; feedback_r2=[]; ref_spans=[]
    for group in groups:
        for left in np.arange(t[group[0]],t[group[-1]]-duration,duration):
            ids=group[(t[group]>=left)&(t[group]<left+duration)]
            if len(ids)<max(64,duration*200):continue
            tt=t[ids];z=x[ids][:,pair].copy()
            if not np.all(np.isfinite(z)) or np.ptp(z[:,0])<1e-3:continue
            ref_spans.append(float(np.ptp(z[:,0])))
            tt=tt-tt.mean();base=np.c_[np.ones(len(tt)),tt]
            z-=base@np.linalg.lstsq(base,z,rcond=None)[0]
            coefficients=[]; explained=[]
            for frequency in frequencies:
                h=np.c_[np.cos(2*np.pi*frequency*tt),np.sin(2*np.pi*frequency*tt)]
                h-=base@np.linalg.lstsq(base,h,rcond=None)[0]
                c=np.linalg.lstsq(h,z,rcond=None)[0]
                coefficients.append(c[0]-1j*c[1])
                explained.append(np.sum((h@c)**2,axis=0)/np.maximum(np.sum(z**2,axis=0),1e-30))
            values.append(coefficients)
            centers.append(left+duration/2)
            explained=np.array(explained);ref_r2.append(explained[:,0]);feedback_r2.append(explained[:,1])
    if not values:
        zeros=np.zeros(len(frequencies))
        return dict(frequency_hz=frequencies,ref_psd=zeros,feedback_psd=zeros,gain=zeros,
                    phase_deg=zeros,coherence=zeros,supported=zeros.astype(bool),windows=0)
    values=np.array(values);r,y=values[:,:,0],values[:,:,1]
    rr=np.mean(abs(r)**2,axis=0);yy=np.mean(abs(y)**2,axis=0);ry=np.mean(np.conj(r)*y,axis=0)
    h=ry/np.maximum(rr,1e-30)
    coherence=np.clip(abs(ry)**2/np.maximum(rr*yy,1e-30),0,1)
    supported=(frequencies*duration>=3)&(rr>max(rr)*1e-3)&(coherence>=.8)&(len(values)>=10)
    return dict(frequency_hz=frequencies,ref_psd=rr/2,feedback_psd=yy/2,gain=abs(h),
                phase_deg=np.angle(h,deg=True),coherence=coherence,supported=supported,windows=len(values),
                window_centers_s=np.array(centers),window_ref_r2=np.array(ref_r2),window_feedback_r2=np.array(feedback_r2),
                window_ref_phasor=r,window_feedback_phasor=y,window_reference_peak_to_peak=np.array(ref_spans))


def pair_spectrum(clips, pair, fs, count):
    """S_ry=conj(R)*Y；负相位表示输出滞后。clips已在各连续段内均匀重采样。"""
    window=np.hanning(count)
    rr=np.zeros(count//2+1); yy=rr.copy(); ry=rr.astype(complex)
    windows=0
    for clip in clips:
        for first in range(0,len(clip)-count+1,max(1,count//2)):
            z=clip[first:first+count][:,pair]
            if not np.all(np.isfinite(z)) or np.ptp(z[:,0])<1e-6:
                continue
            ft=np.fft.rfft((z-z.mean(axis=0))*window[:,None],axis=0)
            rr+=abs(ft[:,0])**2; yy+=abs(ft[:,1])**2
            ry+=np.conj(ft[:,0])*ft[:,1]; windows+=1
    freq=np.fft.rfftfreq(count,1/fs)
    den=np.maximum(rr,1e-30)
    gain=abs(ry/den)
    phase=np.rad2deg(np.angle(ry))
    coherence=np.clip(abs(ry)**2/np.maximum(rr*yy,1e-30),0,1)
    supported=(freq*count/fs>=3)&(rr>max(rr)*1e-3)&(coherence>=.8)&(windows>=10)
    scale=2/(max(windows,1)*fs*np.sum(window**2))
    psdr=rr*scale; psdy=yy*scale
    psdr[0]*=.5; psdy[0]*=.5
    if count%2==0:
        psdr[-1]*=.5; psdy[-1]*=.5
    return dict(frequency_hz=freq,ref_psd=psdr,feedback_psd=psdy,
                gain=gain,phase_deg=phase,coherence=coherence,supported=supported,windows=windows)


def disconnected(t, y, spans):
    return (np.concatenate([np.r_[t[a:b],np.nan] for a,b in spans]),
            np.concatenate([np.r_[y[a:b],np.nan] for a,b in spans])) if spans else ([],[])


def main(args):
    if args.out.exists() and any(args.out.iterdir()):
        raise ValueError("Use a new/empty output directory")
    if args.fs<=0 or args.window_s<=0:
        raise ValueError("Positive fs/window required")
    count=round(args.fs*args.window_s)
    if count<16:
        raise ValueError("At least 16 samples per spectral window")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.sans-serif"]=["Microsoft YaHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"]=False
    args.out.mkdir(parents=True,exist_ok=True)
    summary={"window_s":count/args.fs,"frequency_resolution_hz":args.fs/count,
             "method":args.method,"operation_group_gap_s":args.group_gap_s,
             "phase_support_rules":"每窗>=3周期；参考PSD>=峰值-30dB；相干性>=0.8；平均窗>=10",
             "caution":"包含启停/非线性的分段互谱只是跟踪诊断，不是独立开环或稳态频响辨识", "runs":[]}
    fig,axes=plt.subplots(4,2,figsize=(14,12),sharex="col",layout="constrained")
    for run_i,(label,source,limit) in enumerate(args.run):
        limit=float(limit); source=Path(source); original=source.read_bytes()
        delimiter=";" if original.splitlines()[0].count(b";")>1 else ","
        d=np.loadtxt(source,delimiter=delimiter,skiprows=1,encoding="utf-8-sig")
        if d.ndim!=2 or d.shape[1]!=12:
            raise ValueError("Need timestamp_us plus 11 declared channels")
        t,x=(d[:,0]-d[0,0])*1e-6,d[:,1:]
        if not np.all(np.isfinite(t)) or np.any(np.diff(t)<=0):
            raise ValueError("Timestamp must increase; explicitly split/reset clock first")
        valid=np.all(np.isfinite(x[:,:4]),axis=1)&(x[:,10]>=0)
        spans=continuous_spans(t,valid)
        op_groups=operation_groups(t,valid,args.group_gap_s)
        if not spans:
            raise ValueError("No valid visual spans")
        clips=[]; alpha=np.full(len(t),np.nan)
        for a,b in spans:
            g=np.arange(t[a],t[b-1]+1e-10,1/args.fs)
            if len(g)>=2:
                clips.append(np.column_stack([np.interp(g,t[a:b],x[a:b,c]) for c in range(11)]))
            # 离线居中13点平滑后求导，只用于加速度图，不参与相位估计。
            if b-a>=15:
                smooth=np.convolve(x[a:b,3],np.ones(13)/13,mode="valid")
                alpha[a+6:b-6]=np.gradient(smooth,t[a+6:b-6])
        longest=max(t[b-1]-t[a] for a,b in spans)
        info={"label":label,"source":source.name,"sha256":hashlib.sha256(original).hexdigest(),
              "output_limit_code":limit,"visual_samples":int(valid.sum()),
              "max_no_missing_observation_span_s":float(longest),
              "operation_groups":[{"start_s":float(t[g[0]]),"end_s":float(t[g[-1]]),"samples":len(g)} for g in op_groups],
              "trajectory_consistency":trajectory_consistency(t,x,spans),
              "spectra":{}}
        windows=[(0,float(t[-1]),"overview")]
        for zoom in args.zoom:
            name,left,right=zoom.rsplit(":",2)
            if name==label:windows.append((float(left),float(right),f"{left}_{right}"))
        for left,right,name in windows:
            local=continuous_spans(t,valid&(t>=left)&(t<=right))
            if not local:continue
            f,aa=plt.subplots(6,1,figsize=(14,15),sharex=True,layout="constrained")
            groups=[[(x[:,0],"目标角"),(x[:,1],"反馈角")],
                    [(x[:,2],"内环速度参考"),(x[:,3],"实际速度"),(x[:,4],"轨迹速度")],
                    [(x[:,5],"目标加速度"),(alpha,"实际加速度估计（居中13点平滑后求导）")],
                    [(x[:,0]-x[:,1],"位置误差")],
                    [(x[:,6],"模型前馈"),(x[:,7],"速度PID"),(x[:,8],"限幅前总命令"),(x[:,9],"最终命令")],
                    [(x[:,10],"视觉接收后帧龄")]]
            for axis,group,unit in zip(aa,groups,["deg","rad/s","rad/s²","deg","code","ms"]):
                for y,legend in group:axis.plot(*disconnected(t,y,local),lw=.8,label=legend)
                axis.set_ylabel(unit);axis.legend(loc="upper right",fontsize=8);axis.grid(alpha=.2)
            aa[0].set_title(label+"："+name+"（空档断开，先核对各通道单位）")
            aa[4].axhline(limit,ls="--",color="gray",lw=.7);aa[4].axhline(-limit,ls="--",color="gray",lw=.7)
            aa[-1].set_xlabel("相对CSV首个时间戳 / s")
            f.savefig(args.out/f"run_{run_i}_{name}.png",dpi=140);plt.close(f)
        color=f"C{run_i%10}"
        for col,(pair,title) in enumerate([((0,1),"位置：目标角→反馈角"),((2,3),"速度内环：参考→实际")]):
            # 来源本轮初版：只对无缺样短段做Welch，不能据其0.126s长度推断运行段也如此短。
            # 旧方法保留为--method welch；默认按用户>2s分组，对真实时间戳做非均匀拟合。
            if args.method=="welch":
                spec=pair_spectrum(clips,pair,args.fs,count)
            else:
                freq=np.arange(1/args.window_s,args.max_hz+1e-8,1/args.window_s)
                spec=sparse_harmonic_spectrum(t,x,op_groups,pair,freq,args.window_s)
            freq=spec["frequency_hz"]; pos=freq>0; show=spec["supported"]
            axes[0,col].loglog(freq[pos],spec["ref_psd"][pos],color=color,label=label+"参考")
            axes[0,col].loglog(freq[pos],spec["feedback_psd"][pos],color=color,ls="--",label=label+"反馈")
            for row,key in [(1,"gain"),(2,"phase_deg")]:
                if args.method!="welch":
                    axes[row,col].semilogx(freq[pos],spec[key][pos],color=color,ls=":",alpha=.55,
                                          label=label+"粗估（低相干段不作精确结论）")
                # 不通过门槛的点留白，不能将低相干或周期不足的数值当测量结论。
                axes[row,col].semilogx(freq[pos],np.where(show,spec[key],np.nan)[pos],color=color,label=label)
            axes[3,col].semilogx(freq[pos],spec["coherence"][pos],color=color,label=label)
            axes[0,col].set_title(title+"；"+("无缺样短窗" if args.method=="welch" else "真实时间戳非均匀同频拟合"))
            eligible=(freq*count/args.fs>=3)
            dominant=int(np.argmax(np.where(eligible,spec["ref_psd"],-np.inf)))
            inspected=args.inspect_hz if args.inspect_hz is not None else float(freq[dominant])
            k=int(np.argmin(abs(freq-inspected)))
            inspect_ok=(spec["windows"]>=10 and inspected*count/args.fs>=3
                        and bool(show[k]))
            info["spectra"]["position" if col==0 else "speed_loop"]={
                "windows":spec["windows"],"requested_hz":args.inspect_hz,
                "inspected_hz":inspected,"dominant_reference_frequency_hz":float(freq[dominant]),
                "requested_frequency_supported":inspect_ok,
                "nearest_bin_hz":float(freq[k]),
                "nearest_bin_phase_deg":float(spec["phase_deg"][k]) if inspect_ok else None,
                "provisional_nearest_bin_phase_deg":float(spec["phase_deg"][k]),
                "nearest_bin_coherence":float(spec["coherence"][k]),
                "frequency_hz":freq.tolist(),"gain":spec["gain"].tolist(),
                "phase_deg":spec["phase_deg"].tolist(),"coherence":spec["coherence"].tolist(),
                "supported":show.tolist()}
            if args.method!="welch" and spec["windows"]:
                good=spec["window_ref_r2"].copy();good[:,~eligible]=-1
                ridge=np.argmax(good,axis=1);ii=np.arange(len(ridge));strength=good[ii,ridge]
                local_ratio=spec["window_feedback_phasor"][ii,ridge]/np.where(abs(spec["window_ref_phasor"][ii,ridge])>1e-15,spec["window_ref_phasor"][ii,ridge],np.nan)
                info["spectra"]["position" if col==0 else "speed_loop"]["local_dominant_components"]=[
                    {"center_s":float(center),"frequency_hz":float(freq[j]),"reference_r2":float(strength[i]),
                     "reference_peak_to_peak":float(spec["window_reference_peak_to_peak"][i]),
                     "feedback_r2":float(spec["window_feedback_r2"][i,j]),
                     "provisional_phase_deg":float(np.angle(local_ratio[i],deg=True))}
                    for i,(center,j) in enumerate(zip(spec["window_centers_s"],ridge))]
                if col==0:
                    tf,ta=plt.subplots(2,1,figsize=(14,7),sharex=True,layout="constrained")
                    # 每个3秒拟合窗独立着色；跨>2s分界不画热图连接或插值。
                    heat=None
                    for i,center in enumerate(spec["window_centers_s"]):
                        heat=ta[0].pcolormesh([center-args.window_s/2,center+args.window_s/2],
                                             np.r_[freq-0.5/args.window_s,freq[-1]+0.5/args.window_s],
                                             spec["window_ref_r2"][i,:,None],vmin=0,vmax=1,cmap="magma",shading="flat")
                    if heat is not None:tf.colorbar(heat,ax=ta[0],label="单频对目标变化的解释比例 R²")
                    strong=(strength>=.2)&(spec["window_reference_peak_to_peak"]>=2)
                    ta[1].scatter(spec["window_centers_s"][strong],freq[ridge[strong]],c=strength[strong],vmin=0,vmax=1,cmap="magma",s=18)
                    ta[1].scatter(spec["window_centers_s"][~strong],freq[ridge[~strong]],c="gray",s=8,alpha=.35,label="R²<0.2或目标运动不足2°")
                    ta[0].set_title(label+"：自动扫描主要频率，未预设6Hz；缺样保留真实时间")
                    ta[0].set_ylabel("拟合频率 / Hz");ta[1].set_ylabel("局部最强频率 / Hz")
                    ta[1].set_xlabel("相对CSV首个时间戳 / s");ta[1].grid(alpha=.2);ta[1].legend()
                    tf.savefig(args.out/f"run_{run_i}_time_frequency.png",dpi=150);plt.close(tf)
        assert source.read_bytes()==original
        summary["runs"].append(info)
    for col in range(2):
        power_label="功率谱密度（单位²/Hz）" if args.method=="welch" else "同频拟合功率（幅值²/2，单位²）"
        for row,label in enumerate([power_label,"幅值比（虚线为粗估）","相位 / deg（虚线为粗估，负值滞后）","相干性"]):
            axes[row,col].set_ylabel(label);axes[row,col].grid(alpha=.2);axes[row,col].legend(fontsize=8)
            axes[row,col].axvspan(.1,3*args.fs/count,color="gray",alpha=.1)
        axes[3,col].axhline(.8,color="gray",ls="--",lw=.8)
        axes[3,col].set_xlabel("频率 / Hz；灰区每窗不足3周期")
        axes[3,col].set_xlim(max(.1,args.fs/count),min(150,args.fs/2) if args.method=="welch" else args.max_hz)
        key="position" if col==0 else "speed_loop"
        if args.method=="welch" and not any(any(r["spectra"][key]["supported"]) for r in summary["runs"]):
            for row in (1,2):
                axes[row,col].text(.5,.5,"无频点通过质量筛选\n不报告幅值比/相位数值",ha="center",va="center",
                                   transform=axes[row,col].transAxes,color="#666666")
    fig.suptitle(f"跟踪频域诊断：窗长{count/args.fs:g}s，频率间隔{args.fs/count:.3g}Hz；> {args.group_gap_s:g}s分运行段，短缺口不补点")
    fig.savefig(args.out/"spectral_comparison.png",dpi=150);plt.close(fig)
    (args.out/"spectral_summary.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps({"out":str(args.out),"resolution_hz":args.fs/count,
                      "requested_hz":args.inspect_hz,
                      "phase_supported":[r["spectra"]["position"]["requested_frequency_supported"] for r in summary["runs"]]},ensure_ascii=False))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run",nargs=3,action="append",required=True,metavar=("LABEL","CSV","LIMIT"))
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--fs",type=float,default=1000)
    # 来源本轮初版默认1s Welch；当前默认3s非均匀拟合以适应本项目规律性的短缺样。
    parser.add_argument("--window-s",type=float,default=3)
    parser.add_argument("--method",choices=["nonuniform","welch"],default="nonuniform")
    parser.add_argument("--group-gap-s",type=float,default=2)
    parser.add_argument("--max-hz",type=float,default=20)
    # 来源初版固定检查6Hz；按用户要求默认扫描数据自身主频，指定频点仅作可选补充。
    parser.add_argument("--inspect-hz",type=float,default=None)
    parser.add_argument("--zoom",action="append",default=[])
    try:main(parser.parse_args())
    except (ValueError,OSError) as error:parser.exit(1,f"Analysis failed: {error}\n")
