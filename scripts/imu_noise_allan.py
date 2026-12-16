#!/usr/bin/env python3
"""IMU white-noise densities from a stationary KITTI drive (Allan deviation).

Drive 2011_09_26_drive_0017 is the one recording in this project where the car does not move
(0.16 m of OXTS motion in about 12 s). Its 100 Hz OXTS packets (from the *_extract archive) give
an accelerometer and gyro record at rest with the engine running. The white-noise density N of
each axis is read off the -1/2 slope of the Allan deviation, sigma(tau) = N / sqrt(tau).

Twelve seconds are far too short for the bias random walk (the +1/2 slope region needs minutes to
hours), so only the white-noise densities come from this analysis.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from datetime import datetime

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))
from lml_eval import allan  # noqa: E402

# KITTI OXTS packet fields (0-based): vf, vl, vu = 8, 9, 10; ax, ay, az = 11, 12, 13;
# wx, wy, wz = 17, 18, 19 (body frame, x forward, y left, z up).
ACC = (11, 12, 13)
GYRO = (17, 18, 19)
VEL = (8, 9, 10)


def read_concat(path: str, timestamps: str) -> tuple[np.ndarray, np.ndarray]:
    rows = {}
    with open(path) as f:
        for line in f:
            parts = line.split()
            if len(parts) >= 31:
                rows[int(parts[0])] = [float(v) for v in parts[1:31]]
    stamps = []
    with open(timestamps) as f:
        for line in f:
            line = line.strip()
            try:
                t = datetime.strptime(line[:26], "%Y-%m-%d %H:%M:%S.%f")
                stamps.append(t.hour * 3600 + t.minute * 60 + t.second + t.microsecond * 1e-6)
            except ValueError:
                stamps.append(float("nan"))
    idx = sorted(i for i in rows if i < len(stamps) and np.isfinite(stamps[i]))
    return np.array([stamps[i] for i in idx]), np.array([rows[i] for i in idx])


def longest_run(mask: np.ndarray) -> tuple[int, int]:
    best = (0, 0)
    start = None
    for i, m in enumerate(list(mask) + [False]):
        if m and start is None:
            start = i
        elif not m and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i)
            start = None
    return best


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--oxts100", required=True)
    ap.add_argument("--timestamps", required=True)
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--out-plot", required=True)
    ap.add_argument("--max-speed", type=float, default=0.05, help="m/s, stationary threshold")
    ap.add_argument("--tau-max", type=float, default=0.3, help="s, upper end of the white-noise fit")
    a = ap.parse_args()

    t, d = read_concat(a.oxts100, a.timestamps)
    dt = np.diff(t)
    rate = float(1.0 / np.median(dt))
    speed = np.linalg.norm(d[:, VEL], axis=1)
    i0, i1 = longest_run(speed < a.max_speed)
    seg = d[i0:i1]
    out = {
        "source": os.path.basename(a.oxts100),
        "samples_total": int(len(t)),
        "rate_hz": rate,
        "max_timestamp_gap_s": float(dt.max()),
        "stationary_threshold_mps": a.max_speed,
        "stationary_samples": int(i1 - i0),
        "stationary_duration_s": float((i1 - i0) / rate),
        "max_speed_in_segment_mps": float(speed[i0:i1].max()),
        "mean_specific_force": [float(v) for v in seg[:, ACC].mean(axis=0)],
        "axes": {},
    }
    clusters = allan.log_spaced_clusters(len(seg))
    fig, axs = plt.subplots(1, 2, figsize=(10, 4))
    for name, cols, unit, ax in (("acc", ACC, "m/s^2", axs[0]), ("gyro", GYRO, "rad/s", axs[1])):
        for axis, c in zip("xyz", cols, strict=True):
            x = seg[:, c] - seg[:, c].mean()
            taus, adev = allan.overlapping_adev(x, rate, clusters)
            fit = allan.white_noise_density(taus, adev, a.tau_max)
            fit["sample_std"] = float(x.std())
            # Discrete white noise of std s at rate f has density s / sqrt(f); a second estimate
            # that does not rely on the slope.
            fit["N_from_std"] = float(x.std() / np.sqrt(rate))
            out["axes"][f"{name}_{axis}"] = fit
            ax.loglog(taus, adev, label=f"{axis}: N={fit['N']:.2e}")
            ax.loglog(taus, fit["N"] / np.sqrt(taus), ":", color=ax.lines[-1].get_color())
        ax.set_title(f"{name} Allan deviation, stationary 0017")
        ax.set_xlabel("tau [s]")
        ax.set_ylabel(f"sigma [{unit}]")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out_plot), exist_ok=True)
    fig.savefig(a.out_plot, dpi=110)
    plt.close(fig)
    acc_n = max(out["axes"][f"acc_{k}"]["N"] for k in "xyz")
    gyro_n = max(out["axes"][f"gyro_{k}"]["N"] for k in "xyz")
    out["derived"] = {
        "acc_noise": acc_n,
        "gyro_noise": gyro_n,
        "rule": "largest -1/2-slope fit over the three axes",
        "acc_noise_from_std": max(out["axes"][f"acc_{k}"]["N_from_std"] for k in "xyz"),
        "gyro_noise_from_std": max(out["axes"][f"gyro_{k}"]["N_from_std"] for k in "xyz"),
        "slope_check": "free log-log slopes on tau <= tau_max are listed per axis; white noise is -0.5",
        "bias_random_walk": "not identifiable from this record (needs the +1/2 slope region)",
    }
    os.makedirs(os.path.dirname(a.out_json), exist_ok=True)
    with open(a.out_json, "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    print(json.dumps(out["derived"], indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
