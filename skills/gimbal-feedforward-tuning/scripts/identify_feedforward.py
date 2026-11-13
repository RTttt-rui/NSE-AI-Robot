"""Identify code-domain velocity/acceleration feedforward from explicit stepped-sine data.

Requires NumPy; --plot additionally needs Matplotlib. Never modifies source data.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np

TIME = {"us": 1e-6, "ms": 1e-3, "s": 1.0}
SPEED = {"rad/s": 1.0, "deg/s": math.pi / 180, "rpm": math.pi / 30}


def harmonic_fit(t, x, frequency):
    """DC/trend stay in the fit; the original samples are never detrended in exports."""
    angle = 2 * np.pi * frequency * (t - t[0])
    design = np.column_stack([np.ones(len(t)), t - np.mean(t), np.cos(angle), np.sin(angle)])
    coefficients, _, rank, _ = np.linalg.lstsq(design, x, rcond=None)
    if rank != 4:
        raise ValueError("Insufficient independent samples for fundamental fit")
    prediction = design @ coefficients
    variance = np.sum((x - np.mean(x)) ** 2, axis=0)
    r2 = 1 - np.sum((x - prediction) ** 2, axis=0) / np.maximum(variance, 1e-30)
    phasor = coefficients[2] - 1j * coefficients[3]
    extended = np.column_stack([design] + [func(k * angle) for k in range(2, 6)
                                           for func in (np.cos, np.sin)])
    harmonics, _, rank, _ = np.linalg.lstsq(extended, x, rcond=None)
    if rank != 12 or len(t) < 30:
        thd = np.full(x.shape[1], np.inf)
    else:
        thd = np.sqrt(np.sum(harmonics[4:] ** 2, axis=0)) / np.maximum(
            np.hypot(harmonics[2], harmonics[3]), 1e-30)
    return phasor, r2, thd


def inverse_model(frequency, gain, max_delay_ms=10):
    """Fit Z=1/G=(Kv+j*w*Ka)*exp(j*w*tau), equally weighted relative complex error.

    tau is a nuisance model parameter, not an identified CPU/vision latency.
    Only the zero-delay Kv/Ka can be implemented directly without prediction.
    """
    frequency, gain = np.asarray(frequency), np.asarray(gain)
    if len(frequency) < 3 or len(set(frequency)) < 3:
        raise ValueError("Need at least three distinct usable frequency points")
    w, z = 2 * np.pi * frequency, 1 / gain
    best, zero = None, None
    for delay in np.linspace(0, max_delay_ms / 1000, 1001):
        basis = np.exp(1j * w * delay)[:, None] * np.column_stack([np.ones(len(w)), 1j * w])
        weighted, target = basis / abs(z)[:, None], z / abs(z)
        coefficients = np.linalg.lstsq(np.vstack([weighted.real, weighted.imag]),
                                       np.r_[target.real, target.imag], rcond=None)[0]
        kv, ka = map(float, coefficients)
        if kv <= 0 or ka <= 0:
            continue
        error = float(np.sqrt(np.mean(abs((basis @ coefficients - z) / z) ** 2)))
        row = dict(kv_code_per_rad_s=kv, ka_code_per_rad_s2=ka,
                   equivalent_model_delay_ms=float(delay * 1000), relative_inverse_rms=error)
        if delay == 0:
            zero = row
        if best is None or error < best["relative_inverse_rms"]:
            best = row
    if zero is None:
        raise ValueError("No positive Kv/Ka model: check sign, units and plant boundary")
    return dict(zero_delay=zero, with_equivalent_delay=best)


def load_bursts(source, columns, time_unit, motor_unit, imu_unit, gap):
    paths = sorted(source.glob("*.csv")) if source.is_dir() else [source]
    if not paths:
        raise ValueError("No CSV files found")
    bursts, provenance = [], []
    for path in paths:
        blob = path.read_bytes()
        provenance.append(dict(path=str(path.resolve()), sha256=hashlib.sha256(blob).hexdigest()))
        lines = blob.decode("utf-8-sig").splitlines()
        delimiter = ";" if lines[0].count(";") >= lines[0].count(",") else ","
        rows = list(csv.reader(lines, delimiter=delimiter))
        block = []
        for number, row in enumerate(rows[1:], 2):
            try:
                values = np.array([float(row[i]) for i in columns])
            except (ValueError, IndexError):
                values = np.full(5, np.nan)
            valid = np.isfinite(values).all() and values[0] >= 0 and values[4] > 0
            if valid:
                values[0] *= TIME[time_unit]
                values[2] *= SPEED[motor_unit]
                values[3] *= SPEED[imu_unit]
            discontinuity = bool(block) and (not valid or values[4] != block[-1][1][4] or
                                               not 0 < values[0] - block[-1][1][0] <= gap)
            if discontinuity:
                bursts.append((str(path), block))
                block = []
            if valid:
                block.append((number, values))
        if block:
            bursts.append((str(path), block))
    return bursts, provenance


def analyze(args):
    if args.out.exists() and any(args.out.iterdir()):
        raise ValueError("Use a new/empty output directory")
    if args.source.resolve() == args.out.resolve() or args.source.resolve() in args.out.resolve().parents:
        raise ValueError("Output must be separate from the source dataset")
    columns = list(map(int, args.columns.split(",")))
    if len(columns) != 5 or len(set(columns)) != 5 or min(columns) < 0:
        raise ValueError("--columns must name five distinct timestamp,input,motor,IMU,frequency columns")
    bursts, provenance = load_bursts(args.source, columns, args.time_unit, args.motor_unit,
                                    args.imu_unit, args.gap_ms / 1000)
    args.out.mkdir(parents=True, exist_ok=True)
    results, converted, plotted = [], [], []
    for index, (path, block) in enumerate(bursts, 1):
        data = np.array([row for _, row in block])
        f = float(data[0, 4])
        if not args.pretrimmed:
            elapsed = (data[:, 0] - data[0, 0]) * f
            end = math.floor((data[-1, 0] - data[0, 0] + np.median(np.diff(data[:, 0]))) * f + .05)
            select = (elapsed >= args.discard_first) & (elapsed < end - args.discard_last)
            data = data[select]
            block = [item for item, keep in zip(block, select) if keep]
        if len(data) < 30 or (data[-1, 0] - data[0, 0]) * f < 3:
            continue
        t, x = data[:, 0], data[:, 1:4]
        phasor, r2, thd = harmonic_fit(t, x, f)
        if abs(phasor[0]) < 1e-9:
            continue
        gain = phasor[2] / phasor[0]
        cycles, phase_cycles = [], []
        period = np.floor((t - t[0]) * f).astype(int)
        for cycle in np.unique(period):
            q = period == cycle
            if np.sum(q) < 12 or np.ptp(t[q]) * f < .95:
                continue
            cp, _, _ = harmonic_fit(t[q], x[q], f)
            if abs(cp[0]) > 1e-9:
                cycles.append(abs(cp[2] / cp[0]))
                phase_cycles.append(np.angle(cp[2] / cp[0]))
        cv = float(np.std(cycles) / np.mean(cycles)) if cycles else 1e9
        resultant = abs(np.mean(np.exp(1j * np.array(phase_cycles)))) if cycles else 0
        phase_sd = float(np.rad2deg(np.sqrt(-2 * np.log(max(min(resultant, 1), 1e-15)))))
        usable = bool(r2[0] >= .98 and r2[2] >= .95 and thd[2] <= .15 and
                      cv <= .10 and phase_sd <= 5 and len(cycles) >= 3)
        inverse = 1 / gain
        row = dict(burst=index, source=path, source_first_line=block[0][0], source_last_line=block[-1][0],
                   frequency_hz=f, samples=len(t), start_s=float(t[0]), end_s=float(t[-1]),
                   input_amplitude_code=float(abs(phasor[0])), imu_amplitude_rad_s=float(abs(phasor[2])),
                   gain_rad_s_per_code=float(abs(gain)), phase_deg=float(np.angle(gain, deg=True)),
                   input_r2=float(r2[0]), motor_r2=float(r2[1]), imu_r2=float(r2[2]),
                   imu_thd=float(thd[2]), cycle_gain_cv=cv, cycle_phase_sd_deg=phase_sd,
                   kv_point_code_per_rad_s=float(inverse.real),
                   ka_point_code_per_rad_s2=float(inverse.imag / (2 * np.pi * f)), usable=usable)
        results.append(row)
        plotted.append((f, t - t[0], x.copy()))
        for (number, _), values in zip(block, data):
            converted.append([index, path, number, *map(float, values)])
    chosen = [r for r in results if r["usable"] and args.fit_min_hz <= r["frequency_hz"] <= args.fit_max_hz]
    f = np.array([r["frequency_hz"] for r in chosen])
    gain = np.array([r["gain_rad_s_per_code"] * np.exp(1j * np.deg2rad(r["phase_deg"])) for r in chosen])
    model = inverse_model(f, gain)
    model.update(fit_frequencies_hz=f.tolist(), source_files=provenance,
                 units=dict(kv="code/(rad/s)", ka="code/(rad/s^2)"),
                 assumptions="input is final actuator command; same axis/load; linear local approximation; no measured volts inferred",
                 pretrimmed=args.pretrimmed,
                 warning="Equivalent delay is model-dependent. Do not implement its inverse as an exact time advance.")
    for name, rows, header in (
        ("frequency_response.csv", [list(r.values()) for r in results], list(results[0])),
        ("converted_si.csv", converted, ["burst", "source", "source_line", "timestamp_s",
                                         "command_code", "motor_rad_s", "imu_rad_s", "frequency_hz"])):
        with (args.out / name).open("w", newline="", encoding="utf-8-sig") as stream:
            writer = csv.writer(stream); writer.writerow(header); writer.writerows(rows)
    (args.out / "model.json").write_text(json.dumps(model, ensure_ascii=False, indent=2), encoding="utf-8")
    zero = model["zero_delay"]
    summary = ["# 电压命令域前馈辨识", "", f"有效拟合频点：{f.tolist()} Hz。",
               f"Kv={zero['kv_code_per_rad_s']:.3f} code/(rad/s)，Ka={zero['ka_code_per_rad_s2']:.3f} code/(rad/s²)。",
               f"无延迟逆模型相对复数RMS残差：{zero['relative_inverse_rms']:.2%}。",
               "模型：u_ff=Kv*ω_ref+Ka*α_ref；原始记录只作单位转换，未插值或平滑。",
               "这不是最优控制器或机械惯量的唯一辨识；不要把给定码直接当伏特/安培。",
               "周期/谐波筛选阈值用于本次数据质量评估，不代表行业标准。"]
    (args.out / "summary.md").write_text("\n\n".join(summary)+"\n", encoding="utf-8")
    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 2, figsize=(12, 8))
        results.sort(key=lambda r: r["frequency_hz"])
        frequencies = np.array([r["frequency_hz"] for r in results])
        for row in results:
            marker = "o" if row["usable"] else "x"
            axes[0, 0].scatter(row["frequency_hz"], row["gain_rad_s_per_code"], marker=marker, color="#138a75")
            axes[1, 0].scatter(row["frequency_hz"], row["phase_deg"], marker=marker, color="#138a75")
        grid = np.geomspace(min(frequencies), max(frequencies), 300)
        predicted = 1 / (zero["kv_code_per_rad_s"] + 2j*np.pi*grid*zero["ka_code_per_rad_s2"])
        axes[0, 0].plot(grid, abs(predicted), color="#b96319", label="zero-delay model")
        axes[1, 0].plot(grid, np.angle(predicted, deg=True), color="#b96319")
        axes[0, 0].set_ylabel("IMU / command ((rad/s)/code)")
        axes[1, 0].set_ylabel("Phase (deg)")
        axes[0, 1].plot(frequencies, [r["ka_point_code_per_rad_s2"] for r in results], "o-")
        axes[0, 1].axhline(zero["ka_code_per_rad_s2"], color="#b96319")
        axes[0, 1].set_ylabel("Im(1/G)/w (code/(rad/s^2))")
        # Nominal feasible angle amplitude is an output-budget estimate, not an actual limit guarantee.
        limit = 4000 / (2*np.pi*grid*abs(1/predicted)) * 180/np.pi
        axes[1, 1].plot(grid, limit, color="#7945a3")
        axes[1, 1].set_ylabel("Angle amplitude at 4000-code FF budget (deg)")
        for ax in axes.flat:
            ax.set_xscale("log"); ax.set_xlabel("Frequency (Hz)"); ax.grid(alpha=.25)
        axes[0, 0].legend()
        fig.suptitle("Measured plant and code-domain feedforward; crosses excluded from fitting")
        fig.tight_layout(); fig.savefig(args.out/"feedforward_fit.png", dpi=160); plt.close(fig)
    for item in provenance:
        if hashlib.sha256(Path(item["path"]).read_bytes()).hexdigest() != item["sha256"]:
            raise ValueError("Source changed during analysis")
    print(json.dumps(model, ensure_ascii=False, indent=2))
    return model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--columns", default="0,1,2,3,4")
    parser.add_argument("--time-unit", choices=TIME, required=True)
    parser.add_argument("--motor-unit", choices=SPEED, required=True)
    parser.add_argument("--imu-unit", choices=SPEED, required=True)
    parser.add_argument("--pretrimmed", action="store_true", help="already-selected steady segments; never trim twice")
    parser.add_argument("--discard-first", type=int, default=2)
    parser.add_argument("--discard-last", type=int, default=1)
    parser.add_argument("--gap-ms", type=float, default=3)
    parser.add_argument("--fit-min-hz", type=float, default=0)
    parser.add_argument("--fit-max-hz", type=float, default=1000)
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    try:
        analyze(args)
    except (ValueError, OSError) as error:
        parser.exit(1, f"Analysis failed: {error}\n")


if __name__ == "__main__":
    main()
