"""Assess the NSE 11-channel closed-loop trace without bridging recording gaps.

Requires NumPy and, with --plot, Matplotlib. Integral plant fits are closed-loop
consistency checks, not a substitute for independent multi-amplitude excitation.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def segments(t, valid, gap=.003):
    edges = np.flatnonzero(np.r_[True, (np.diff(t) > gap) | (~valid[:-1]) | (~valid[1:]), True])
    return [(a, b) for a, b in zip(edges[:-1], edges[1:]) if valid[a]]


def robust_fit(design, output):
    coefficients = np.linalg.lstsq(design, output, rcond=None)[0]
    for _ in range(6):
        residual = output - design @ coefficients
        scale = max(1, 1.4826 * np.median(abs(residual - np.median(residual))))
        weights = np.minimum(1, 1.5 * scale / np.maximum(abs(residual), 1e-9)) ** .5
        coefficients = np.linalg.lstsq(design * weights[:, None], output * weights, rcond=None)[0]
    return coefficients


def integral_windows(t, x, spans, width):
    rows = []
    for left, right in spans:
        for first in range(left, right - width, width):
            last = first + width
            tt, velocity = t[first:last+1], x[first:last+1, 3]
            steps, duration = np.diff(tt), tt[-1] - tt[0]
            middle = .5 * (velocity[:-1] + velocity[1:])
            rows.append([(tt[0]+tt[-1])*.5, (velocity[-1]-velocity[0])/duration,
                         np.sum(middle*steps)/duration, np.sum(np.sign(middle)*steps)/duration,
                         1., np.sum(x[first:last, 9]*steps)/duration])
    result = np.array(rows).reshape(-1, 6)
    return result[np.all(np.isfinite(result), axis=1) & (abs(result[:, 2]) > .1) &
                  (abs(result[:, 1]) < 1000)]


def metrics(x, mask, distance, output_limit=5000):
    if not np.any(mask):
        return dict(samples=0)
    data = x[mask]
    error = data[:, 0] - data[:, 1]
    # Target plane perpendicular to desired LOS; only yaw angular error included.
    miss = distance*1000*np.tan(np.deg2rad(error))
    return dict(samples=int(np.sum(mask)), error_rms_deg=float(np.sqrt(np.mean(error**2))),
                abs_error_p50_p95_max_deg=np.quantile(abs(error), [.5, .95, 1]).tolist(),
                miss_rms_mm=float(np.sqrt(np.mean(miss**2))),
                abs_miss_p50_p95_max_mm=np.quantile(abs(miss), [.5, .95, 1]).tolist(),
                output_limit_fraction=float(np.mean(abs(data[:, 9]) >= output_limit-1)),
                median_command_code=float(np.median(data[:, 9])),
                max_abs_command_code=float(np.max(abs(data[:, 9]))))


def run(args):
    if args.out.exists() and any(args.out.iterdir()):
        raise ValueError("Use a new/empty output directory")
    source = args.csv.read_bytes()
    delimiter = ";" if source.splitlines()[0].count(b";") > 1 else ","
    data = np.loadtxt(args.csv, skiprows=1, delimiter=delimiter, encoding="utf-8-sig")
    if data.ndim != 2 or data.shape[1] != 12:
        raise ValueError("Need timestamp_us plus exactly 11 declared trace signals")
    t, x = (data[:, 0]-data[0, 0])*1e-6, data[:, 1:]
    dt = np.diff(t)
    if not np.all(np.isfinite(t)) or np.any(dt <= 0):
        raise ValueError("Split/reset/unroll the clock explicitly before analysis")
    active = np.all(np.isfinite(x[:, :4]), axis=1)
    vision = active & (x[:, 10] >= 0)
    spans = segments(t, vision)
    # 密集观测小段供局部积分；用户已明确短缺口不切运行段，>2秒才作停机/变速分界。
    indices = np.flatnonzero(vision)
    cuts = np.flatnonzero(np.r_[True, np.diff(t[indices]) > args.operation_gap_s, True]) if len(indices) else []
    groups = [indices[a:b] for a,b in zip(cuts[:-1], cuts[1:])]
    gap = dt > .003
    summary = dict(source=str(args.csv.resolve()), sha256=hashlib.sha256(source).hexdigest(),
        rows=len(t), duration_s=float(t[-1]), median_sample_interval_us=float(np.median(dt)*1e6),
        gaps_over_3ms=int(sum(gap)), gap_interval_total_s=float(sum(dt[gap])),
        max_gap_s=float(max(dt)), statistics="recorded samples, not wall-time weighted through gaps",
        # 来源ec85fd7原字段将所有>3ms间隔标成停机：
        # gap_interpretation="control task stopped (user-confirmed)" if args.gaps_are_stops else "unclassified gaps",
        # 已按用户后续口径停用；3ms只是密集观测的计算阈值，不能证明电机任务停止。
        gap_interpretation="valid-observation intervals > operation_gap_s split stop/speed-change groups; shorter gaps stay in the same operation group",
        operation_gap_s=args.operation_gap_s,
        operation_groups=[dict(start_s=float(t[g[0]]),end_s=float(t[g[-1]]),samples=len(g)) for g in groups],
        distance_m=args.distance, output_limit_code=args.output_limit,
        vision=metrics(x, vision, args.distance, args.output_limit), windows={}, plant_checks=[])
    for specification in args.window:
        left, right = map(float, specification.split(":"))
        summary["windows"][specification] = metrics(x, vision & (t >= left) & (t < right), args.distance, args.output_limit)
    unsaturated = vision & (abs(x[:, 7]) < .98*args.output_limit) & (abs(x[:, 2]-x[:, 3]) > .05)
    p_angle = vision & (abs(x[:, 0]-x[:, 1]) > .11)
    summary["inferred_angle_kp"] = float(np.median((x[p_angle, 2]-x[p_angle, 4]) /
                                                                 (x[p_angle, 0]-x[p_angle, 1])))
    summary["speed_output_error_ratio_median"] = float(np.median(x[unsaturated, 7] /
                                                       (x[unsaturated, 2]-x[unsaturated, 3])))
    summary["speed_ratio_interpretation"] = "Equals Kp only for confirmed pure-P speed control; not Kp when I/D contribute"
    summary["inferred_old_kv_ka"] = np.linalg.lstsq(x[vision, 4:6], x[vision, 6], rcond=None)[0].tolist()
    short = vision[1:] & vision[:-1] & (dt < .003)
    summary["target_jumps_over_2deg"] = int(sum(short & (abs(np.diff(x[:, 0])) > 2)))
    summary["largest_short_interval_target_jump_deg"] = float(max(abs(np.diff(x[:, 0]))[short]))
    summary["max_feedback_deg"] = float(max(x[vision, 1]))
    summary["unlimited_command_min_max"] = [float(min(x[vision, 8])), float(max(x[vision, 8]))]
    # Same recorded old PID, alternative limits/FF: algebraic sensitivity, never a new-run prediction.
    v = x[vision, 4]; acceleration = x[vision, 5]
    friction = np.where(v >= 0, 330, 270) * np.tanh(v/.02)
    ff_candidate = 850*v + 170*acceleration + friction
    summary["algebraic_only"] = dict(
        old_demand_over_10000=float(np.mean(abs(x[vision, 8]) >= 10000)),
        candidate_ff_plus_recorded_old_pid_over_10000=float(np.mean(abs(ff_candidate+x[vision, 7]) >= 10000)))
    for width in (5, 10, 20, 40):
        windows = integral_windows(t, x, spans, width)
        if len(windows) < 20:
            continue
        design, output = windows[:, 1:5], windows[:, 5]
        coefficients = robust_fit(design, output)
        train = (windows[:, 0]//40).astype(int) % 2 == 0
        held = robust_fit(design[train], output[train])
        old = design[:, :2] @ np.array([146.5160135, 1685.7035276])
        summary["plant_checks"].append(dict(interval_samples=width, windows=len(windows),
            ka_kv_ks_bias=coefficients.tolist(),
            rms_code=float(np.sqrt(np.mean((output-design@coefficients)**2))),
            holdout_old_rms_code=float(np.sqrt(np.mean((output[~train]-old[~train])**2))),
            holdout_new_rms_code=float(np.sqrt(np.mean((output[~train]-design[~train]@held)**2)))))
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out/"analysis.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        windows = [(0, t[-1], "overview")] + [(float(s.split(":")[0]), float(s.split(":")[1]),
                                               "window_"+s.replace(":", "_")) for s in args.window]
        for left, right, name in windows:
            mask = (t >= left) & (t <= right)
            tt, xx = t[mask], x[mask].copy()
            xx[np.r_[False, np.diff(tt) > .003]] = np.nan
            fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
            for c, label in ((0, "position ref"), (1, "position fb")):
                axes[0].plot(tt, xx[:, c], label=label, lw=.8)
            for c, label in ((3, "gyro"), (4, "trajectory velocity")):
                axes[1].plot(tt, xx[:, c], label=label, lw=.8)
            axes[2].plot(tt, xx[:, 0]-xx[:, 1], label="position error (deg)")
            for c, label in ((6, "model FF"), (7, "speed PID"), (9, "CAN command")):
                axes[3].plot(tt, xx[:, c], label=label, lw=.8)
            for axis in axes:
                axis.grid(alpha=.25); axis.legend(loc="upper right")
            axes[-1].set_xlabel("Elapsed time (s); recording gaps are disconnected")
            fig.tight_layout(); fig.savefig(args.out/(name+".png"), dpi=140); plt.close(fig)
    if args.csv.read_bytes() != source:
        raise ValueError("Source changed during analysis")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--distance", type=float, default=.5)
    parser.add_argument("--output-limit", type=float, required=True, help="actual flashed output limit, not the next candidate")
    parser.add_argument("--window", action="append", default=[])
    parser.add_argument("--plot", action="store_true")
    # 历史命令行兼容；现以operation-gap-s决定运行分组，不再将>3ms缺口统称停机。
    parser.add_argument("--gaps-are-stops", action="store_true", help="legacy compatibility flag; operation-gap-s determines stop/speed-change grouping")
    parser.add_argument("--operation-gap-s", type=float, default=2, help="user-defined operation-group split threshold (seconds)")
    options = parser.parse_args()
    try:
        run(options)
    except (ValueError, OSError) as error:
        parser.exit(1, f"Analysis failed: {error}\n")
