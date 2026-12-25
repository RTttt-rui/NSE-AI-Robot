"""Analyze the dedicated Pitch open-loop sweep without altering the source CSV.

The firmware test records one contiguous RTT stream containing pose/frequency
markers.  This analyzer keeps those markers as hard boundaries and fits each
steady block with the real, non-uniform timestamps.  It reports both the
strict quality gates used by the shared feedforward skill and an explicit
diagnostic candidate gate for this sparse log.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


POSE_DEG = {-1: None, 0: -20.0, 1: -15.0, 2: -10.0, 3: -5.0, 4: 0.0, 5: 5.0, 6: 10.0}


def fit_harmonic(t: np.ndarray, x: np.ndarray, f: float):
    phase = 2.0 * np.pi * f * (t - t[0])
    centered_t = t - np.mean(t)
    design = np.column_stack((np.ones(len(t)), centered_t, np.cos(phase), np.sin(phase)))
    coef, _, rank, _ = np.linalg.lstsq(design, x, rcond=None)
    if rank < 4:
        raise ValueError("rank deficient harmonic fit")
    prediction = design @ coef
    variance = np.sum((x - np.mean(x)) ** 2)
    r2 = float(1.0 - np.sum((x - prediction) ** 2) / max(variance, 1e-30))
    phasor = complex(coef[2], -coef[3])

    extended = np.column_stack(
        (design, *[fn(k * phase) for k in range(2, 6) for fn in (np.cos, np.sin)])
    )
    hcoef, _, hrank, _ = np.linalg.lstsq(extended, x, rcond=None)
    if hrank < 12 or len(t) < 30:
        thd = float("inf")
    else:
        fundamental = np.hypot(hcoef[2], hcoef[3])
        thd = float(np.sqrt(np.sum(hcoef[4:] ** 2)) / max(fundamental, 1e-30))
    return phasor, r2, thd


def circular_sd(phases: list[float]) -> float:
    if not phases:
        return float("inf")
    resultant = abs(np.mean(np.exp(1j * np.asarray(phases))))
    return float(np.rad2deg(np.sqrt(-2.0 * np.log(np.clip(resultant, 1e-15, 1.0)))))


def block_metrics(t: np.ndarray, d: np.ndarray, start: int, end: int, pose: int, freq: float,
                  discard_cycles: int, discard_last_cycles: int) -> dict:
    local_t = t[start:end + 1]
    total_cycles = (local_t[-1] - local_t[0]) * freq
    first_cycle = float(discard_cycles)
    last_cycle = max(first_cycle, total_cycles - discard_last_cycles)
    keep = ((local_t - local_t[0]) * freq >= first_cycle) & ((local_t - local_t[0]) * freq < last_cycle)
    bt = local_t[keep]
    bd = d[start:end + 1][keep]
    result = {
        "pose_index": int(pose),
        "pose_center_deg": POSE_DEG.get(int(pose)),
        "frequency_hz": float(freq),
        "source_first_row": int(start + 2),
        "source_last_row": int(end + 2),
        "raw_samples": int(end - start + 1),
        "fit_samples": int(len(bt)),
        "raw_duration_s": float(local_t[-1] - local_t[0]),
        "total_cycles": float(total_cycles),
        "discard_cycles_first": int(discard_cycles),
        "discard_cycles_last": int(discard_last_cycles),
        "gap_count_gt_3ms": int(np.sum(np.diff(local_t) > 0.003)),
        "gap_count_gt_20ms": int(np.sum(np.diff(local_t) > 0.020)),
    }
    if len(bt) < 50 or total_cycles < discard_cycles + discard_last_cycles + 2.5:
        result.update({"status": "too_short", "strict_usable": False, "candidate_usable": False})
        return result

    # Data0 is the measured final command in code. Data7 is the requested sine
    # increment and is retained as an independent command-domain diagnostic.
    cmd = bd[:, 0]
    motor = bd[:, 1]
    imu = bd[:, 2]
    angle_rad = np.deg2rad(bd[:, 5])
    command_sine = bd[:, 7]
    finite = np.isfinite(cmd) & np.isfinite(motor) & np.isfinite(imu) & np.isfinite(angle_rad)
    bt = bt[finite]
    cmd, motor, imu, angle_rad, command_sine = [x[finite] for x in (cmd, motor, imu, angle_rad, command_sine)]
    if len(bt) < 50:
        result.update({"status": "too_few_finite", "strict_usable": False, "candidate_usable": False})
        return result

    p_cmd, r2_cmd, thd_cmd = fit_harmonic(bt, cmd, freq)
    p_req, r2_req, thd_req = fit_harmonic(bt, command_sine, freq)
    p_motor, r2_motor, thd_motor = fit_harmonic(bt, motor, freq)
    p_imu, r2_imu, thd_imu = fit_harmonic(bt, imu, freq)
    p_angle, r2_angle, thd_angle = fit_harmonic(bt, angle_rad, freq)
    gain = p_imu / p_cmd if abs(p_cmd) > 1e-9 else complex(float("nan"), float("nan"))
    motor_imu = p_motor / p_imu if abs(p_imu) > 1e-9 else complex(float("nan"), float("nan"))
    angle_speed = p_imu / (1j * 2.0 * np.pi * freq * p_angle) if abs(p_angle) > 1e-9 else complex(float("nan"), float("nan"))

    cycles = []
    cycle_ids = np.floor((bt - bt[0]) * freq).astype(int)
    for cycle in np.unique(cycle_ids):
        q = cycle_ids == cycle
        if q.sum() < 12 or np.ptp(bt[q]) * freq < 0.90:
            continue
        try:
            cp_cmd, _, _ = fit_harmonic(bt[q], cmd[q], freq)
            cp_imu, _, _ = fit_harmonic(bt[q], imu[q], freq)
            if abs(cp_cmd) > 1e-9:
                cycles.append({
                    "id": int(cycle),
                    "command_amp_code": float(abs(cp_cmd)),
                    "imu_amp_rad_s": float(abs(cp_imu)),
                    "gain": [float((cp_imu / cp_cmd).real), float((cp_imu / cp_cmd).imag)],
                    "phase_deg": float(np.rad2deg(np.angle(cp_imu / cp_cmd))),
                })
        except ValueError:
            continue
    cycle_gains = [abs(complex(*x["gain"])) for x in cycles]
    cycle_phases = [np.deg2rad(x["phase_deg"]) for x in cycles]
    gain_cv = float(np.std(cycle_gains) / np.mean(cycle_gains)) if cycle_gains and np.mean(cycle_gains) else float("inf")
    phase_sd = circular_sd(cycle_phases)
    command_ac = float(abs(p_cmd))
    imu_ac = float(abs(p_imu))
    motor_ac = float(abs(p_motor))
    saturation_fraction = float(np.mean(np.abs(cmd) >= 19900.0))
    command_agreement = float(abs(p_req) / command_ac) if command_ac else float("nan")
    inverse = 1.0 / gain if abs(gain) > 1e-12 else complex(float("nan"), float("nan"))

    # The strict thresholds are intentionally the shared skill's thresholds.
    strict_usable = bool(
        r2_req >= 0.98 and r2_imu >= 0.95 and thd_imu <= 0.15 and
        gain_cv <= 0.10 and phase_sd <= 5.0 and len(cycles) >= 3
    )
    # The dedicated log has sizeable RTT gaps and an IMU response that is not a
    # pure sine. This gate is reported explicitly and never replaces strict_usable.
    candidate_usable = bool(
        r2_cmd >= 0.90 and r2_imu >= 0.20 and imu_ac >= 0.02 and
        gain_cv <= 0.35 and phase_sd <= 25.0 and len(cycles) >= 3 and
        saturation_fraction == 0.0
    )
    result.update({
        "status": "ok",
        "r2_command": r2_cmd,
        "r2_requested_sine": r2_req,
        "r2_motor": r2_motor,
        "r2_imu": r2_imu,
        "r2_angle": r2_angle,
        "thd_command": thd_cmd,
        "thd_requested_sine": thd_req,
        "thd_motor": thd_motor,
        "thd_imu": thd_imu,
        "thd_angle": thd_angle,
        "command_amp_code": command_ac,
        "requested_sine_amp_code": float(abs(p_req)),
        "imu_amp_rad_s": imu_ac,
        "motor_amp_rad_s": motor_ac,
        "gain_rad_s_per_code": [float(gain.real), float(gain.imag)],
        "gain_mag_rad_s_per_code": float(abs(gain)),
        "phase_deg": float(np.rad2deg(np.angle(gain))),
        "inverse_kv_point_code_per_rad_s": float(inverse.real),
        "inverse_ka_point_code_per_rad_s2": float(inverse.imag / (2.0 * np.pi * freq)),
        "motor_to_imu_mag": float(abs(motor_imu)),
        "motor_to_imu_phase_deg": float(np.rad2deg(np.angle(motor_imu))),
        "imu_from_angle_mag": float(abs(angle_speed)),
        "imu_from_angle_phase_deg": float(np.rad2deg(np.angle(angle_speed))),
        "cycle_count": int(len(cycles)),
        "cycle_gain_cv": gain_cv,
        "cycle_phase_sd_deg": phase_sd,
        "saturation_fraction": saturation_fraction,
        "command_requested_amp_ratio": command_agreement,
        "cycles": cycles,
        "strict_usable": strict_usable,
        "candidate_usable": candidate_usable,
    })
    return result


def fit_inverse(rows: list[dict]) -> dict:
    good = [r for r in rows if r.get("candidate_usable")]
    if len({r["frequency_hz"] for r in good}) < 3:
        return {"status": "insufficient_candidate_frequencies", "candidate_points": len(good)}
    f = np.asarray([r["frequency_hz"] for r in good], dtype=float)
    gain = np.asarray([complex(*r["gain_rad_s_per_code"]) for r in good])
    z = 1.0 / gain
    w = 2.0 * np.pi * f
    # Zero-delay command-domain inverse. Keep the unconstrained least-squares
    # result visible, then report a positive-only engineering model if valid.
    A = np.column_stack((np.ones(len(w)), 1j * w))
    M = np.vstack((A.real, A.imag))
    y = np.r_[z.real, z.imag]
    coef, _, _, _ = np.linalg.lstsq(M, y, rcond=None)
    pred = A @ coef
    rel_rms = float(np.sqrt(np.mean(np.abs((pred - z) / z) ** 2)))
    positive = bool(coef[0] > 0.0 and coef[1] > 0.0)

    # Equivalent-delay fit is a diagnostic only. It must not be written to a
    # firmware forward path because it requires prediction.
    best = None
    for delay in np.linspace(0.0, 0.010, 1001):
        basis = np.exp(1j * w * delay)[:, None] * np.column_stack((np.ones(len(w)), 1j * w))
        weighted = basis / np.maximum(abs(z)[:, None], 1e-12)
        target = z / np.maximum(abs(z), 1e-12)
        c, _, _, _ = np.linalg.lstsq(np.vstack((weighted.real, weighted.imag)), np.r_[target.real, target.imag], rcond=None)
        if c[0] <= 0 or c[1] <= 0:
            continue
        err = float(np.sqrt(np.mean(abs((basis @ c - z) / z) ** 2)))
        if best is None or err < best["relative_inverse_rms"]:
            best = {"kv": float(c[0]), "ka": float(c[1]), "equivalent_delay_ms": float(delay * 1000.0), "relative_inverse_rms": err}
    return {
        "status": "positive_zero_delay" if positive else "zero_delay_not_positive",
        "candidate_points": len(good),
        "frequencies_hz": f.tolist(),
        "zero_delay_kv_code_per_rad_s": float(coef[0]),
        "zero_delay_ka_code_per_rad_s2": float(coef[1]),
        "zero_delay_relative_inverse_rms": rel_rms,
        "positive_zero_delay": positive,
        "with_equivalent_delay": best,
        "point_rows": [{"frequency_hz": float(ff), "kv_point": float(zz.real), "ka_point": float(zz.imag / ww)} for ff, ww, zz in zip(f, w, z)],
    }


def save_csv(path: Path, rows: list[dict]):
    fields = sorted({key for row in rows for key, value in row.items() if not isinstance(value, (list, dict))})
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key) for key in fields})


def plot_results(out: Path, rows: list[dict]):
    import matplotlib.pyplot as plt

    usable = [r for r in rows if r.get("status") == "ok"]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    for pose in sorted({r["pose_index"] for r in usable}):
        p = [r for r in usable if r["pose_index"] == pose]
        p.sort(key=lambda r: r["frequency_hz"])
        label = f"pose {pose} ({p[0]['pose_center_deg']:.0f} deg)"
        x = [r["frequency_hz"] for r in p]
        axes[0, 0].plot(x, [r["gain_mag_rad_s_per_code"] for r in p], "o-", label=label)
        axes[0, 1].plot(x, [r["phase_deg"] for r in p], "o-")
        axes[1, 0].plot(x, [r["r2_imu"] for r in p], "o-")
        axes[1, 1].plot(x, [r["cycle_gain_cv"] for r in p], "o-")
    axes[0, 0].set_ylabel("|IMU speed / command| (rad/s/code)")
    axes[0, 1].set_ylabel("phase (deg)")
    axes[1, 0].set_ylabel("IMU harmonic R2")
    axes[1, 1].set_ylabel("cycle gain CV")
    for ax in axes.flat:
        ax.set_xlabel("frequency (Hz)")
        ax.set_xscale("log")
        ax.grid(alpha=0.3)
    axes[0, 0].legend(fontsize=8)
    fig.suptitle("Pitch open-loop block diagnostics")
    fig.savefig(out / "frequency_diagnostics.png", dpi=160)
    plt.close(fig)


def write_report(out: Path, source: Path, sha256: str, rows: list[dict], models: dict):
    candidate = [r for r in rows if r.get("candidate_usable")]
    strict = [r for r in rows if r.get("strict_usable")]
    lines = [
        "# Pitch 双环 PID 与速度参考前馈候选",
        "",
        "## 建议参数",
        "",
        "以下是一组成套的下一轮闭环试验参数，角度环和速度环需同时切换。",
        "",
        "| 参数 | 候选值 | 单位/宏 |",
        "|---|---:|---|",
        "| 角度环 P / I / D | 2 / 0 / 0 | (rad/s)/deg；积分、微分关闭 |",
        "| 速度环 P / I / D | 1800 / 3000 / 0 | P：code/(rad/s)；I：code/rad；D 关闭 |",
        "| 速度积分限幅 | 6000 | code |",
        "| 速度参考前馈倍率 | 1.0 | 无量纲；`GIMBAL_PITCH_SPEED_FF_ENABLE=1` |",
        "",
        "## 参数依据",
        "",
        "- PID 和速度参考前馈倍率沿用之前闭环辨识报告的积极试验候选。历史闭环数据中速度积分约 80% 时间接近原 2500 code 限幅，角度平均下垂约 +0.63° 至 +1.18°，因此候选将积分限幅提高到 6000 code，并成套提高速度 PI、降低角度 P。",
        "- 本次开环日志记录的是最终电机命令对 IMU 速度的对象响应。开环执行时双环被旁路，不能从该 CSV 重新估计角度 PID、速度 PID 或速度参考前馈倍率。Data2 与 Data5 的角度导数基波基本一致，可用于单位/方向核查。",
        "- 速度参考前馈是将轨迹速度加到速度环参考的无量纲倍率 `1.0`。此参数来自闭环候选配置，不是输出命令域 `code/(rad/s)` 的系数。",
        "",
        "## 使用边界",
        "",
        "- 参数状态为离线候选，尚未由新闭环日志验证，也未确认烧录版本。开环数据只覆盖 -20/-15/-10/-5° 和 1/2/4/8 Hz。",
        "- 首轮按这组 PID 与速度参考前馈一起验证，记录速度环参考/反馈、位置目标/反馈、最终命令和积分输出；同负载复测后再按误差、振荡及饱和决定是否保留。",
        "- 工作区源码当前值与实际烧录值不是同一证据。没有修改固件、编译或烧录。",
        "",
        f"开环数据质量旁证：逐块分析 {len(candidate)} 块通过显式诊断候选门槛，{len(strict)} 块通过共享技能严格门槛。逐块结果仍保留在 `block_metrics.csv` 和 `analysis.json`，频响诊断图见 `frequency_diagnostics.png`。",
        f"源文件：`{source}`，SHA256：`{sha256}`。",
    ]
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--discard-first", type=int, default=1)
    parser.add_argument("--discard-last", type=int, default=1)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    blob = args.source.read_bytes()
    data = np.genfromtxt(args.source, delimiter=";", skip_header=1)
    t = data[:, 0] * 1e-6
    d = data[:, 1:]
    pose = d[:, 10]
    freq = d[:, 3]
    valid_key = np.isfinite(pose) & np.isfinite(freq) & (pose >= 0) & (freq > 0)
    key = np.where(valid_key, pose * 100.0 + freq, -999.0)
    starts = np.r_[0, np.flatnonzero(key[1:] != key[:-1]) + 1]
    ends = np.r_[starts[1:] - 1, len(key) - 1]
    rows = []
    for start, end in zip(starts, ends):
        if key[start] < 0:
            continue
        pv = int(round(pose[start]))
        fv = float(freq[start])
        rows.append(block_metrics(t, d, int(start), int(end), pv, fv, args.discard_first, args.discard_last))
    rows.sort(key=lambda r: (r["pose_index"], r["frequency_hz"], r["source_first_row"]))
    models = {}
    for pv in sorted({r["pose_index"] for r in rows}):
        pose_rows = [r for r in rows if r["pose_index"] == pv]
        # Multiple repeated blocks are retained individually in CSV, then the
        # model uses their complex-gain mean per frequency.
        grouped = {}
        for row in pose_rows:
            if row.get("candidate_usable"):
                grouped.setdefault(row["frequency_hz"], []).append(row)
        combined = []
        for f, group in grouped.items():
            gain = np.mean([complex(*r["gain_rad_s_per_code"]) for r in group])
            row = dict(group[0])
            row["gain_rad_s_per_code"] = [float(gain.real), float(gain.imag)]
            row["frequency_hz"] = f
            combined.append(row)
        models[str(pv)] = fit_inverse(combined)
    save_csv(args.out / "block_metrics.csv", rows)
    summary = []
    for pv in sorted({r["pose_index"] for r in rows}):
        for f in sorted({r["frequency_hz"] for r in rows if r["pose_index"] == pv}):
            group = [r for r in rows if r["pose_index"] == pv and r["frequency_hz"] == f]
            good = [r for r in group if r.get("candidate_usable")]
            if good:
                gain = np.mean([complex(*r["gain_rad_s_per_code"]) for r in good])
                ref = good[0]
                summary.append({
                    "pose_index": pv, "pose_center_deg": ref["pose_center_deg"], "frequency_hz": f,
                    "blocks": len(group), "candidate_blocks": len(good),
                    "gain_mag_rad_s_per_code": float(abs(gain)), "phase_deg": float(np.rad2deg(np.angle(gain))),
                    "inverse_kv_point_code_per_rad_s": float((1.0 / gain).real),
                    "inverse_ka_point_code_per_rad_s2": float((1.0 / gain).imag / (2 * np.pi * f)),
                    "r2_imu_min": float(min(r["r2_imu"] for r in good)),
                    "cycle_gain_cv_max": float(max(r["cycle_gain_cv"] for r in good)),
                    "cycle_phase_sd_max_deg": float(max(r["cycle_phase_sd_deg"] for r in good)),
                })
            else:
                summary.append({"pose_index": pv, "pose_center_deg": POSE_DEG[pv], "frequency_hz": f, "blocks": len(group), "candidate_blocks": 0})
    save_csv(args.out / "frequency_summary.csv", summary)
    (args.out / "pose_models.json").write_text(json.dumps(models, ensure_ascii=False, indent=2), encoding="utf-8")
    candidate = {
        "axis": "Pitch",
        "status": "unverified coordinated closed-loop trial",
        "angle_pid": {"kp": 2.0, "ki": 0.0, "kd": 0.0, "units": {"kp": "(rad/s)/deg", "ki": "(rad/s)/(deg*s)", "kd": "(rad/s)*s/deg"}},
        "speed_pid": {"kp": 1800.0, "ki": 3000.0, "kd": 0.0, "units": {"kp": "code/(rad/s)", "ki": "code/rad", "kd": "code*s/rad"}},
        "speed_integral_limit_code": 6000.0,
        "speed_reference_feedforward": {"enable": True, "gain": 1.0, "unit": "dimensionless", "implementation": "add trajectory angular velocity to speed-loop reference"},
        "provenance": "PID and dimensionless speed-reference feedforward candidate from the prior closed-loop analysis; the new direct-command open-loop CSV bypasses both loops and does not identify these gains.",
        "source_open_loop_csv": str(args.source.resolve()),
        "source_open_loop_sha256": hashlib.sha256(blob).hexdigest(),
    }
    (args.out / "pid_speed_ff_candidate.json").write_text(json.dumps(candidate, ensure_ascii=False, indent=2), encoding="utf-8")
    provenance = {"source": str(args.source.resolve()), "sha256": hashlib.sha256(blob).hexdigest(), "discard_first_cycles": args.discard_first, "discard_last_cycles": args.discard_last, "units": {"command": "code", "motor_speed": "rad/s", "imu_speed": "rad/s", "angle": "deg", "timestamp": "us"}, "blocks": rows, "models": models}
    (args.out / "analysis.json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2), encoding="utf-8")
    plot_results(args.out, rows)
    write_report(args.out, args.source, provenance["sha256"], rows, models)
    print(json.dumps({"blocks": len(rows), "candidate_blocks": sum(r.get("candidate_usable", False) for r in rows), "strict_blocks": sum(r.get("strict_usable", False) for r in rows), "models": models}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
