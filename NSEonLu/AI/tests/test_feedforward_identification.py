"""Check inverse-model identification with a known plant and distorted/gapped data."""
from pathlib import Path
import argparse
import contextlib
import csv
import importlib.util
import io
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
path = ROOT / "skills/gimbal-feedforward-tuning/scripts/identify_feedforward.py"
spec = importlib.util.spec_from_file_location("identify_feedforward", path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
kv, ka = 1700.0, 150.0
frequencies = np.array([1., 2., 4., 8.])
gain = 1 / (kv + 2j*np.pi*frequencies*ka)
model = module.inverse_model(frequencies, gain)
assert abs(model["zero_delay"]["kv_code_per_rad_s"]-kv) < 1e-8
assert abs(model["zero_delay"]["ka_code_per_rad_s2"]-ka) < 1e-8
delayed = module.inverse_model(frequencies, gain*np.exp(-2j*np.pi*frequencies*.002))
assert abs(delayed["with_equivalent_delay"]["equivalent_model_delay_ms"]-2) < .02

with tempfile.TemporaryDirectory(prefix="nse_ff_identification_") as directory:
    tmp = Path(directory)
    source = tmp / "raw.csv"
    with source.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, delimiter=";")
        writer.writerow(["time_us", "code", "motor", "imu", "frequency"])
        offset = 0
        for f in (.5, 1, 2, 4):
            t = np.arange(0, 10/f, .001)
            g = 1/(kv+2j*np.pi*f*ka)
            u = 1000*np.cos(2*np.pi*f*t)
            omega = 1000*abs(g)*np.cos(2*np.pi*f*t+np.angle(g))
            if f == .5:
                omega += .3*1000*abs(g)*np.sin(6*np.pi*f*t)
            for stamp, command, speed in zip(t, u, omega):
                writer.writerow([round((offset+stamp)*1e6), command, speed, speed, f])
            offset += 10/f+1  # A real gap must stay a gap in converted exports.
    original = source.read_bytes()
    args = argparse.Namespace(source=source, out=tmp/"result", columns="0,1,2,3,4",
        time_unit="us", motor_unit="rad/s", imu_unit="rad/s", pretrimmed=False,
        discard_first=2, discard_last=1, gap_ms=3, fit_min_hz=0, fit_max_hz=20, plot=False)
    with contextlib.redirect_stdout(io.StringIO()):
        result = module.analyze(args)
    assert source.read_bytes() == original
    assert set(result["fit_frequencies_hz"]) == {1, 2, 4}
    assert abs(result["zero_delay"]["kv_code_per_rad_s"]-kv) < 1e-6
    assert abs(result["zero_delay"]["ka_code_per_rad_s2"]-ka) < 1e-6
    rows = list(csv.DictReader((args.out/"converted_si.csv").open(encoding="utf-8-sig")))
    for burst in {row["burst"] for row in rows}:
        block = [row for row in rows if row["burst"]==burst]
        duration = float(block[-1]["timestamp_s"])-float(block[0]["timestamp_s"])
        assert 6.9 < duration*float(block[0]["frequency_hz"]) < 7.01
print("PASS: known Kv/Ka and delay recovered; harmonic rejection, 7-cycle crop and original data preserved")
