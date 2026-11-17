"""555实测复核；原CSV只读，模型曲线不是新实测。仅依赖numpy/matplotlib。"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
spec = importlib.util.spec_from_file_location(
    "closed_loop", ROOT / "skills/gimbal-feedforward-tuning/scripts/analyze_closed_loop.py")
analysis = importlib.util.module_from_spec(spec)
spec.loader.exec_module(analysis)
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def metrics(x, mask):
    if not mask.any():
        return {"samples": 0}
    z = x[mask]
    e = z[:, 0] - z[:, 1]
    return dict(samples=len(z), rms_deg=float(np.sqrt(np.mean(e**2))),
                p50_p95_max_abs_deg=np.quantile(abs(e), [.5, .95, 1]).tolist(),
                saturation_fraction=float(np.mean(abs(z[:, 9]) >= 9999)))


def model_step(kp, ka, kv, target_deg=10, duration=1.5):
    """1kHz串级PI+命令域模型；无采集缺口的合成阶跃，不重放未知缺样输入。

    含现有角度死区、总输出抗积分饱和和积分限幅。对象没有延迟/弹性/传感器噪声，
    因此仅筛选候选，不预测实机RMS。目标速度/加速度置零以模拟角目标重置。
    """
    dt = .001
    t = np.arange(0, duration, dt)
    theta = omega = integral = last_error = 0.
    rows = []
    for _ in t:
        e_deg = target_deg - np.rad2deg(theta)
        speed_ref = .4 * e_deg if abs(e_deg) > .1 else 0.
        error = speed_ref - omega
        candidate = np.clip(integral + 6000 * .5 * (error + last_error) * dt, -1500, 1500)
        demand = kp * error + candidate
        if abs(demand) > 10000 and demand * (candidate-integral) > 0:
            candidate = integral
        integral = candidate
        command = np.clip(kp * error + integral, -10000, 10000)
        # 闭环积分拟合约Ks=260，只作同负载一致性模型，非准确静摩擦门槛。
        alpha = (command - kv*omega - 260*np.tanh(omega/.02)) / ka
        theta += omega*dt + .5*alpha*dt*dt
        omega += alpha*dt
        last_error = error
        rows.append([np.rad2deg(theta), omega, command])
    z = np.array(rows)
    return t, z, dict(target_deg=target_deg, max_angle_deg=float(max(z[:, 0])),
                      rms_first_300ms_deg=float(np.sqrt(np.mean((target_deg-z[:300, 0])**2))),
                      saturated_fraction=float(np.mean(abs(z[:, 2]) >= 9999)))


def run(source):
    original = source.read_bytes()
    data = np.loadtxt(source, delimiter=";", skiprows=1, encoding="utf-8-sig")
    t, x = (data[:, 0]-data[0, 0])*1e-6, data[:, 1:]
    valid = np.isfinite(x[:, :4]).all(axis=1) & (x[:, 10] >= 0)
    zero = valid & (x == 0).all(axis=1)
    # 只剔除明确整行11路全零的无信息块；真实静态目标不因速度=0而被删。
    use = valid & ~zero
    # 保留原CSV起点及原始文本，到最后有效运动行为止，供现有六组波形工具复用。
    lines = original.splitlines(keepends=True)
    (OUT/"motion_excerpt.csv").write_bytes(b"".join(lines[:np.flatnonzero(use)[-1]+2]))
    moving = use & ((abs(x[:, 4]) >= .1) | (abs(x[:, 5]) >= 1))
    spans = analysis.segments(t, use)
    quiet = np.zeros(len(t), bool)
    for a, b in spans:
        for j in range(a+79, b):
            ids = slice(j-79, j+1)
            quiet[j] = (t[j]-t[j-79] < .085 and np.ptp(x[ids, 0]) < .1 and
                        np.max(abs(x[ids, 4])) < .02 and np.max(abs(x[ids, 5])) < .1)
    masks = {"all": use, "moving": moving, "quiet": quiet,
             "49.7_77s": use & (t < 77), "77_106.34s": use & (t >= 77)}
    bins = [(0, .02), (.02, .5), (.5, 1.5), (1.5, float("inf"))]
    binned = [metrics(x, use & (abs(x[:, 4]) >= lo) & (abs(x[:, 4]) < hi)) for lo, hi in bins]
    v, acc = x[use, 4], x[use, 5]
    design = np.c_[v, acc, np.where(v >= 0, np.tanh(v/.02), 0),
                   np.where(v < 0, -np.tanh(v/.02), 0)]
    ff = np.linalg.lstsq(design, x[use, 6], rcond=None)[0]
    e = x[:, 2]-x[:, 3]
    i_reconstructed = x[:, 7]-4500*e
    dt = np.diff(t)
    eligible = (use[1:] & use[:-1] & (dt < .003) &
                (abs(x[1:, 8]) < 9500) & (abs(x[:-1, 8]) < 9500) &
                (abs(i_reconstructed[1:]) < 1450) & (abs(i_reconstructed[:-1]) < 1450))
    design_pi = np.c_[np.diff(e), .5*(e[1:]+e[:-1])*dt]
    pi = np.linalg.lstsq(design_pi[eligible], np.diff(x[:, 7])[eligible], rcond=None)[0]
    summary = dict(source=str(source), sha256=hashlib.sha256(original).hexdigest(),
                   raw_rows=len(t), all_zero_rows=int(zero.sum()),
                   all_zero_first_last_s=t[np.flatnonzero(zero)[[0, -1]]].tolist(),
                   usable_first_last_s=t[np.flatnonzero(use)[[0, -1]]].tolist(),
                   median_interval_us=float(np.median(dt)*1e6),
                   usable_age_ms_p50_p95_max=np.quantile(x[use, 10], [.5, .95, 1]).tolist(),
                   metrics={name: metrics(x, mask) for name, mask in masks.items()},
                   velocity_bins=binned, inferred_ff_kv_ka_fpos_fneg=ff.tolist(),
                   ff_reconstruction_rms_code=float(np.sqrt(np.mean((design@ff-x[use, 6])**2))),
                   pi_differential_check_kp_ki=pi.tolist(),
                   pi_check_caution="日志dt不同于PID内部DWT dt，回归用于确认参数量级，不替代烧录版本记录",
                   max_abs_actual_deg=float(np.max(abs(x[use, 1]))), model_checks=[])
    old = json.loads((ROOT / "ai_md/data/autoaim_second_comparison.json").read_text(encoding="utf-8"))["runs"][-1]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), layout="constrained")
    names = ["全运动记录", "动态样本", "局部保持"]
    old_stats = [old["all_visual"], old["moving"], old["local_quiet_80_samples"]]
    current = [summary["metrics"][k] for k in ["all", "moving", "quiet"]]
    for ax, labels, previous, latest in [
        (axes[0], names, old_stats, current),
        (axes[1], ["<0.02", "0.02~0.5", "0.5~1.5", "≥1.5"], old["velocity_bins"], binned)]:
        xx = np.arange(len(labels))
        ax.bar(xx-.18, [s["rms_deg"] for s in previous], .36, label="11月14日第二次实测")
        ax.bar(xx+.18, [s.get("rms_deg", np.nan) for s in latest], .36, label="555本次实测")
        ax.set_xticks(xx, labels); ax.set_ylabel("位置误差RMS / deg"); ax.legend(fontsize=8)
        ax.grid(axis="y", alpha=.2)
    axes[1].set_xlabel("轨迹速度绝对值 / rad/s")
    fig.suptitle("历史实测对照：轨迹、幅度和静止比例不同，不能当作同轨迹A/B")
    fig.savefig(OUT/"measured_history_comparison.png", dpi=160); plt.close(fig)
    fig, axes = plt.subplots(3, 2, figsize=(13, 8), layout="constrained")
    for col, (left, right, title) in enumerate([(59, 64, "局部保持"), (87.6, 88.3, "目标突跳与跟随")]):
        local = analysis.segments(t, use & (t >= left) & (t <= right))
        for row, signals, unit in [
            (0, [(x[:, 0], "摄像头目标角"), (x[:, 1], "实际角")], "deg"),
            (1, [(x[:, 0]-x[:, 1], "角误差")], "deg"),
            (2, [(x[:, 9], "最终命令")], "code")]:
            for color_index, (signal, label) in enumerate(signals):
                for n, (a, b) in enumerate(local):
                    axes[row, col].plot(t[a:b], signal[a:b], lw=1,
                                        color=f"C{color_index}",
                                        label=label if n == 0 else None)
            axes[row, col].set_ylabel(unit); axes[row, col].grid(alpha=.2)
            axes[row, col].legend(fontsize=8)
        axes[0, col].set_title(title)
        axes[2, col].set_xlabel("相对原CSV首时间戳 / s")
    fig.suptitle("555当前实测：短缺口断线；右图突跳不属于可瞬时执行的连续轨迹")
    fig.savefig(OUT/"measured_tracking_detail.png", dpi=160); plt.close(fig)
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True, layout="constrained")
    for kp in [4500, 6500]:
        tt, z, result = model_step(kp, 185, 880)
        result.update(kp=kp, ka=185, kv=880)
        summary["model_checks"].append(result)
        axes[0].plot(tt, z[:, 0], label=f"模型速度P={kp}")
        axes[1].plot(tt, z[:, 2], label=f"模型速度P={kp}")
    axes[0].axhline(10, color="black", ls="--", lw=.8, label="合成目标10°")
    axes[0].set_ylabel("模型角度 / deg"); axes[1].set_ylabel("模型最终命令 / code")
    axes[1].set_xlabel("模型时间 / s")
    for ax in axes:
        ax.grid(alpha=.2); ax.legend()
    fig.suptitle("候选参数筛选：理想对象合成阶跃；没有延迟/弹性/噪声，不是修改后实测")
    fig.savefig(OUT/"model_only_step_comparison.png", dpi=160); plt.close(fig)
    # 用模型参数范围复核线性残差闭环极点；不能据此证明未建模模态稳定。
    summary["pole_sensitivity"] = []
    k = .4 * 180/np.pi
    for kp in [4500, 6500]:
        for ka in [173, 185]:
            for kv in [878, 950]:
                poles = np.roots([ka, kv+kp, 6000+kp*k, 6000*k])
                summary["pole_sensitivity"].append(dict(
                    kp=kp, ka=ka, kv=kv, poles_real_imag=[[float(p.real), float(p.imag)] for p in poles]))
    summary["historical_caution"] = "历史原CSV当前不可用，历史数据来自已保存JSON；没有重新计算历史波形或实施同轨迹A/B"
    (OUT/"review_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    assert source.read_bytes() == original
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    run(parser.parse_args().csv)
