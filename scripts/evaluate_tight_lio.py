#!/usr/bin/env python3
"""Tables, JSON and plots for the tightly coupled LIO experiments (scripts/run_tight_lio.sh).

  tune    scores the noise grid on the train drive and writes results/tight_lio/tuning.{json,md}
  report  evaluates every method on every drive and stress configuration

Only metrics, per-scan logs and figures go to results/; trajectories stay in $WORK.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))
from lml_eval import trajectory_metrics  # noqa: E402
from lml_eval.tables import markdown_table  # noqa: E402

TRAIN = "0009"
DRIVES = ["0027", "0009", "0014", "0023", "0032", "0039"]
DRIVE_NAMES = {d: (f"2011_09_30_drive_{d}" if d == "0027" else f"2011_09_26_drive_{d}") for d in DRIVES}
CONFIGS = [
    ("nominal", "every 2nd scan (5 Hz, as published)"),
    ("sub2", "every 4th scan (2.5 Hz)"),
    ("sub4", "every 8th scan (1.25 Hz)"),
    ("drop", "5 Hz with 1 s / 2 s LiDAR outages every 10 s"),
]
METHODS = [
    ("lo", "lo/odometry.tum", "LiDAR-only odometry (P17)"),
    ("lodt", "lodt/odometry.tum", "LiDAR-only, time-aware CV"),
    ("loose_lo", "loose_lo/lio_imu100.tum", "loosely coupled (P17 smoother) over P17 LO"),
    ("loose_lodt", "loose_lodt/lio_imu100.tum", "loosely coupled over time-aware LO"),
    ("tight", "tight/tight_causal.tum", "tightly coupled (train-tuned), causal"),
    ("tight_smoothed", "tight/tight_smoothed.tum", "tightly coupled (train-tuned), smoothed"),
    ("tight_p17noise", "tight_p17noise/tight_causal.tum", "tightly coupled, P17 noise (post-hoc), causal"),
    ("tight_p17noise_smoothed", "tight_p17noise/tight_smoothed.tum", "tightly coupled, P17 noise (post-hoc), smoothed"),
]
ABLATIONS = [
    ("tight", "tight/tight_causal.tum", "selected noise, IMU deskew"),
    ("tight_cvdeskew", "tight_cvdeskew/tight_causal.tum", "selected noise, constant-velocity deskew"),
    ("tight_nodeskew", "tight_nodeskew/tight_causal.tum", "selected noise, no deskew"),
    ("tight_p17noise", "tight_p17noise/tight_causal.tum", "P17 noise values (untuned), IMU deskew"),
    ("tight_p17noise_cvdeskew", "tight_p17noise_cvdeskew/tight_causal.tum", "P17 noise, constant-velocity deskew"),
    ("tight_p17noise_nodeskew", "tight_p17noise_nodeskew/tight_causal.tum", "P17 noise, no deskew"),
]
BASELINES = ("lo", "lodt", "loose_lo", "loose_lodt")


def load_json(path: str) -> dict:
    with open(path) as f:
        return json.load(f)


def dump_json(obj, path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(obj, f, indent=2)
        f.write("\n")


def write(path: str, text: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)


def evaluate(run_dir: str, traj: str) -> dict | None:
    """Metrics of one trajectory against the ground truth written next to it (None if missing)."""
    est = os.path.join(run_dir, traj)
    gt = os.path.join(os.path.dirname(est), "ground_truth.tum")
    if not (os.path.exists(est) and os.path.exists(gt)):
        return None
    m = trajectory_metrics.evaluate(trajectory_metrics.load(gt), trajectory_metrics.load(est)).as_dict()
    return m


def tune(a: argparse.Namespace) -> None:
    root = os.path.join(a.work, "tight", "tune")
    rows, grid = [], []
    for name in sorted(os.listdir(root)):
        k = float(name.split("_")[0][1:])
        s = float(name.split("_s")[1])
        per = {}
        for c in ("nominal", "sub2", "drop"):
            m = evaluate(os.path.join(root, name, c), "tight_causal.tum")
            per[c] = m
        ok = all(m is not None for m in per.values())
        score = float(np.mean([per[c]["ate_rmse_m"] for c in per])) if ok else math.inf
        rot = float(np.mean([per[c]["rpe_rot_mean_deg"] for c in per])) if ok else math.inf
        grid.append(
            {
                "inflation": k,
                "acc_noise": a.acc0 * k,
                "gyro_noise": a.gyro0 * k,
                "lidar_sigma": s,
                "score_mean_ate_m": score,
                "mean_rpe_rot_deg": rot,
                "ate": {c: (per[c]["ate_rmse_m"] if per[c] else None) for c in per},
            }
        )
    grid.sort(key=lambda g: (g["score_mean_ate_m"], g["mean_rpe_rot_deg"]))
    sel = grid[0]
    for g in sorted(grid, key=lambda g: (g["inflation"], g["lidar_sigma"])):
        rows.append(
            [
                int(g["inflation"]),
                f"{g['acc_noise']:.3g}",
                f"{g['gyro_noise']:.3g}",
                f"{g['lidar_sigma']:g}",
                g["ate"]["nominal"],
                g["ate"]["sub2"],
                g["ate"]["drop"],
                g["score_mean_ate_m"],
                "selected" if g is sel else "",
            ]
        )
    dump_json(
        {
            "train_drive": DRIVE_NAMES[TRAIN],
            "objective": "mean causal ATE RMSE over nominal, sub2 and drop on the train drive only",
            "allan_floor": {"acc_noise": a.acc0, "gyro_noise": a.gyro0},
            "selected": sel,
            "grid": grid,
        },
        os.path.join(a.results, "tight_lio", "tuning.json"),
    )
    header = [
        "IMU noise x Allan floor",
        "acc noise [m/s^2/sqrt(Hz)]",
        "gyro noise [rad/s/sqrt(Hz)]",
        "LiDAR sigma [m]",
        "ATE nominal [m]",
        "ATE sub2 [m]",
        "ATE drop [m]",
        "mean ATE [m]",
        "",
    ]
    write(os.path.join(a.results, "tight_lio", "tuning.md"), markdown_table(header, rows, digits=4))
    print("selected:", sel)


def fmt_row(drive: str, cfg: str, label: str, m: dict | None) -> list:
    if m is None:
        return [drive, cfg, label, "missing", "", "", "", ""]
    return [
        drive,
        cfg,
        label,
        m["ate_rmse_m"],
        m["rpe_trans_mean_m"],
        m["drift_percent"],
        m["rpe_rot_mean_deg"],
        m["endpoint_error_m"],
    ]


METRIC_HEADER = [
    "drive",
    "config",
    "method",
    "ATE RMSE [m]",
    "RPE trans /50 m [m]",
    "drift [%]",
    "RPE rot /50 m [deg]",
    "end-point error [m]",
]


def report(a: argparse.Namespace) -> None:
    root = os.path.join(a.work, "tight", "eval")
    out = os.path.join(a.results, "tight_lio")
    allm: dict = {}
    for d in DRIVES:
        for c, _ in CONFIGS:
            run = os.path.join(root, d, c)
            allm.setdefault(d, {})[c] = {k: evaluate(run, t) for k, t, _ in METHODS}
            if c == "nominal":
                for k, t, _ in ABLATIONS:
                    allm[d][c][k] = evaluate(run, t)
            # Per-scan logs and summaries of the LIO runs (small CSV/JSON, no trajectories).
            for v in (
                "tight",
                "tight_cvdeskew",
                "tight_nodeskew",
                "tight_p17noise",
                "tight_p17noise_cvdeskew",
                "tight_p17noise_nodeskew",
            ):
                src = os.path.join(run, v)
                if os.path.isdir(src):
                    dst = os.path.join(out, "runs", d, c, v)
                    os.makedirs(dst, exist_ok=True)
                    for f in ("summary.json", "frames.csv"):
                        shutil.copy(os.path.join(src, f), dst)
            for v in ("lo", "lodt"):
                src = os.path.join(run, v, "summary.json")
                if os.path.exists(src):
                    dst = os.path.join(out, "runs", d, c, v)
                    os.makedirs(dst, exist_ok=True)
                    shutil.copy(src, dst)
    dump_json(allm, os.path.join(out, "metrics.json"))

    # Per-configuration tables over all drives.
    for c, desc in CONFIGS:
        rows = []
        for d in DRIVES:
            tag = DRIVE_NAMES[d] + (" (train)" if d == TRAIN else "")
            for k, _, label in METHODS:
                rows.append(fmt_row(tag, c, label, allm[d][c][k]))
        text = f"Configuration: {desc}.\n\n" + markdown_table(METRIC_HEADER, rows, 3)
        write(os.path.join(out, f"table_{c}.md"), text)

    # Held-out aggregate: mean over the five drives that were not used for tuning.
    held = [d for d in DRIVES if d != TRAIN]
    agg_rows, agg = [], {}
    for c, _ in CONFIGS:
        for k, _, label in METHODS:
            ms = [allm[d][c][k] for d in held]
            if any(m is None for m in ms):
                continue
            ate = [m["ate_rmse_m"] for m in ms]
            rec = {
                "mean_ate_m": float(np.mean(ate)),
                "median_ate_m": float(np.median(ate)),
                "max_ate_m": float(np.max(ate)),
                "mean_drift_percent": float(np.mean([m["drift_percent"] for m in ms])),
                "mean_rpe_rot_deg": float(np.mean([m["rpe_rot_mean_deg"] for m in ms])),
            }
            agg.setdefault(c, {})[k] = rec
            agg_rows.append(
                [
                    c,
                    label,
                    rec["mean_ate_m"],
                    rec["median_ate_m"],
                    rec["max_ate_m"],
                    rec["mean_drift_percent"],
                    rec["mean_rpe_rot_deg"],
                ]
            )
        # Per drive: does a causal tight estimate beat every baseline on ATE?
        for v in ("tight", "tight_p17noise"):
            wins = []
            for d in held:
                best = min(allm[d][c][b]["ate_rmse_m"] for b in BASELINES if allm[d][c][b] is not None)
                t = allm[d][c][v]
                if t is not None:
                    wins.append(t["ate_rmse_m"] < best)
            agg.setdefault(c, {})[f"{v}_beats_all_baselines_ate"] = f"{sum(wins)}/{len(wins)}"
    dump_json({"held_out_drives": [DRIVE_NAMES[d] for d in held], "configs": agg}, os.path.join(out, "aggregate.json"))
    header = [
        "config",
        "method",
        "mean ATE [m]",
        "median ATE [m]",
        "max ATE [m]",
        "mean drift /50 m [%]",
        "mean RPE rot /50 m [deg]",
    ]
    wins_txt = "\n".join(
        f"- {c}: lower ATE than every baseline on {agg[c]['tight_beats_all_baselines_ate']} held-out drives "
        f"(train-tuned), {agg[c]['tight_p17noise_beats_all_baselines_ate']} (P17 noise, post-hoc)"
        for c, _ in CONFIGS
    )
    held_txt = "Held-out drives: " + ", ".join(DRIVE_NAMES[d] for d in held) + ".\n\n"
    write(os.path.join(out, "aggregate.md"), held_txt + markdown_table(header, agg_rows, 3) + "\n" + wins_txt + "\n")

    # Ablations (nominal).
    rows = []
    for d in DRIVES:
        tag = DRIVE_NAMES[d] + (" (train)" if d == TRAIN else "")
        for k, _, label in ABLATIONS:
            rows.append(fmt_row(tag, "nominal", label, allm[d]["nominal"].get(k)))
    write(os.path.join(out, "ablation.md"), markdown_table(METRIC_HEADER, rows, 3))

    # Runtime, initialisation and biases from the LIO summaries.
    rt_rows, init_rows = [], []
    for d in DRIVES:
        for c, _ in CONFIGS:
            s = load_json(os.path.join(root, d, c, "tight", "summary.json"))
            lo = load_json(os.path.join(root, d, c, "lo", "summary.json"))
            rt_rows.append(
                [
                    DRIVE_NAMES[d],
                    c,
                    s["scans"],
                    s["ms_mean"],
                    s["ms_median"],
                    s["ms_p95"],
                    s["mean_iterations"],
                    lo["odometry_ms_mean"],
                    s["omp_threads"],
                ]
            )
            if c == "nominal":
                i = s["init"]
                rp, orp = i["roll_pitch_deg"], i["oxts_roll_pitch_deg"]
                init_rows.append(
                    [
                        DRIVE_NAMES[d],
                        i["gravity_norm_free"],
                        rp[0] - orp[0],
                        rp[1] - orp[1],
                        float(np.linalg.norm(i["v0_imu0"])),
                        *s["final_gyro_bias_smoothed"],
                        *s["final_acc_bias_smoothed"],
                    ]
                )
    seq_rows = []
    tdir = os.path.join(a.work, "tight", "timing")
    for d in DRIVES:
        if not os.path.isdir(os.path.join(tdir, d)):
            continue
        lo = load_json(os.path.join(tdir, d, "lo", "summary.json"))
        row = [DRIVE_NAMES[d], lo["frames"], lo["odometry_ms_mean"], lo["odometry_ms_p95"]]
        for v in ("tight_p17noise", "tight"):
            s = load_json(os.path.join(tdir, d, v, "summary.json"))
            row += [s["ms_mean"], s["ms_median"], s["ms_p95"], s["mean_iterations"]]
        seq_rows.append(row)
    seq_txt = (
        "Sequential runs (one process at a time, 4 OpenMP threads, nominal configuration, "
        "offline on a laptop under WSL2):\n\n"
        + markdown_table(
            [
                "drive",
                "scans",
                "LiDAR-only ms/scan mean",
                "LiDAR-only p95",
                "tight (P17 noise) mean",
                "median",
                "p95",
                "rounds",
                "tight (train-tuned) mean",
                "median",
                "p95",
                "rounds",
            ],
            seq_rows,
            2,
        )
        + "\nEvaluation runs (two jobs at once, 3 threads each, so with contention; train-tuned "
        "tight variant):\n\n"
    )
    write(
        os.path.join(out, "runtime.md"),
        seq_txt
        + markdown_table(
            [
                "drive",
                "config",
                "scans",
                "tight ms/scan mean",
                "median",
                "p95",
                "mean re-association rounds",
                "LiDAR-only ms/scan mean",
                "OpenMP threads",
            ],
            rt_rows,
            2,
        ),
    )
    write(
        os.path.join(out, "init_bias.md"),
        markdown_table(
            [
                "drive",
                "free |g| [m/s^2]",
                "roll - OXTS roll [deg]",
                "pitch - OXTS pitch [deg]",
                "|v0| [m/s]",
                "b_g x [rad/s]",
                "b_g y",
                "b_g z",
                "b_a x [m/s^2]",
                "b_a y",
                "b_a z",
            ],
            init_rows,
            4,
        ),
    )
    plots(a, allm)


def plots(a: argparse.Namespace, allm: dict) -> None:
    held = [d for d in DRIVES if d != TRAIN]
    fig, axs = plt.subplots(1, len(CONFIGS), figsize=(15, 4), sharey=False)
    keys = ["lo", "lodt", "loose_lo", "loose_lodt", "tight", "tight_p17noise"]
    labels = {k: lbl for k, _, lbl in METHODS}
    for ax, (c, desc) in zip(axs, CONFIGS, strict=True):
        x = np.arange(len(held))
        w = 0.14
        for i, k in enumerate(keys):
            vals = [allm[d][c][k]["ate_rmse_m"] if allm[d][c][k] else np.nan for d in held]
            ax.bar(x + (i - 2.5) * w, vals, w, label=labels[k])
        ax.set_yscale("log")
        ax.set_xticks(x, held)
        ax.set_title(desc, fontsize=9)
        ax.set_ylabel("ATE RMSE [m] (log)")
        ax.grid(True, axis="y", which="both", alpha=0.3)
    axs[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(a.results, "plots", "tight_lio_ate.png"), dpi=100)
    plt.close(fig)

    # Top view of drive 0027 under dropouts.
    run = os.path.join(a.work, "tight", "eval", "0027", "drop")
    fig, ax = plt.subplots(figsize=(6, 6))
    gt = trajectory_metrics.load(os.path.join(run, "tight", "ground_truth.tum"))
    ax.plot(gt.positions_xyz[:, 0], gt.positions_xyz[:, 1], "k-", lw=2, label="OXTS reference")
    for _, t, lbl in METHODS[:5] + METHODS[6:7]:
        p = os.path.join(run, t)
        if os.path.exists(p):
            tr = trajectory_metrics.load(p)
            ax.plot(tr.positions_xyz[:, 0], tr.positions_xyz[:, 1], lw=1, label=lbl)
    ax.set_aspect("equal")
    lim = np.abs(gt.positions_xyz[:, :2]).max() * 1.3
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.legend(fontsize=7)
    ax.set_title("0027 with LiDAR outages (unaligned, x/y in the first LiDAR frame)", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(a.results, "plots", "tight_lio_0027_drop.png"), dpi=100)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("stage", choices=["tune", "report"])
    ap.add_argument("--work", required=True)
    ap.add_argument("--results", required=True)
    ap.add_argument("--acc0", type=float, default=0.0)
    ap.add_argument("--gyro0", type=float, default=0.0)
    a = ap.parse_args()
    tune(a) if a.stage == "tune" else report(a)
    return 0


if __name__ == "__main__":
    sys.exit(main())
