#!/usr/bin/env python3
"""Computes ATE/RPE with evo and writes every table and plot in results/.

Inputs come from scripts/run_experiments.sh ($WORK). Only metrics, CSV logs and figures are
written to results/; trajectories (OXTS-derived) stay in $WORK.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))
from lml_eval import calib_summary, imu_summary, reloc_summary, trajectory_metrics  # noqa: E402
from lml_eval.tables import markdown_table  # noqa: E402

D26 = ["0009", "0014", "0017", "0023", "0032", "0039", "0093"]
LOOP_RUNS = [
    ("0027_p2pl", "point-to-plane, scan-to-map"),
    ("0027_gicp", "GICP, scan-to-map"),
    ("0027_p2pl_nodeskew", "point-to-plane, scan-to-map, no deskew"),
    ("0027_p2pl_scan2scan", "point-to-plane, scan-to-scan (ablation)"),
]


def load_json(path: str) -> dict:
    with open(path) as f:
        return json.load(f)


def dump_json(obj: dict, path: str) -> None:
    with open(path, "w") as f:
        json.dump(obj, f, indent=2)
        f.write("\n")


def write(path: str, text: str) -> None:
    with open(path, "w") as f:
        f.write(text)


def eval_run(work: str, results: str, name: str) -> dict:
    run = os.path.join(work, "runs", name)
    gt = trajectory_metrics.load(os.path.join(run, "ground_truth.tum"))
    out = {
        "summary": load_json(os.path.join(run, "summary.json")),
        "ground_truth_check": trajectory_metrics.ground_truth_check(gt.positions_xyz),
    }
    for kind in ("odometry", "loop_closed"):
        p = os.path.join(run, f"{kind}.tum")
        if os.path.exists(p):
            out[kind] = trajectory_metrics.evaluate(gt, trajectory_metrics.load(p)).as_dict()
    dst = os.path.join(results, "odometry", name)
    os.makedirs(dst, exist_ok=True)
    dump_json(out, os.path.join(dst, "metrics.json"))
    for f in ("loops.csv", "frame_times.csv"):
        shutil.copy(os.path.join(run, f), dst)
    return out


def loop_table(work: str, results: str) -> None:
    rows = []
    for name, label in LOOP_RUNS:
        m = eval_run(work, results, name)
        s = m["summary"]
        for kind, kind_label in (("odometry", "odometry only"), ("loop_closed", "+ loop closure")):
            t = m[kind]
            rows.append(
                [
                    label,
                    kind_label,
                    t["ate_rmse_m"],
                    t["ate_max_m"],
                    t["rpe_trans_mean_m"],
                    t["drift_percent"],
                    t["rpe_rot_mean_deg"],
                    t["endpoint_error_m"],
                    s["loops_accepted"] if kind == "loop_closed" else "-",
                    s["loops_consistent_with_gt"] if kind == "loop_closed" else "-",
                ]
            )
    header = [
        "config",
        "trajectory",
        "ATE RMSE [m]",
        "ATE max [m]",
        "RPE trans /50 m [m]",
        "drift [%]",
        "RPE rot /50 m [deg]",
        "end-point error [m]",
        "loops",
        "loops consistent with GT",
    ]
    write(os.path.join(results, "loop_closure_0027.md"), markdown_table(header, rows))


def odometry_table(work: str, results: str) -> None:
    rows = []
    totals: dict[str, list] = {"point_to_plane": [], "gicp": []}
    for d in D26:
        for m in ("point_to_plane", "gicp"):
            r = eval_run(work, results, f"0926_{d}_{m}")
            t = r["odometry"]
            s = r["summary"]
            gt_ok = r["ground_truth_check"]["valid"]
            scored = gt_ok and t["path_length_m"] > 50.0
            totals[m].append(
                (
                    t["path_length_m"],
                    t["ate_rmse_m"],
                    s["loops_accepted"],
                    s["odometry_ms_mean"],
                    scored,
                    t["drift_percent"] if scored else np.nan,
                )
            )
            rows.append(
                [
                    f"2011_09_26_drive_{d}",
                    m,
                    s["frames"],
                    t["path_length_m"],
                    "ok" if gt_ok else "INVALID",
                    t["ate_rmse_m"],
                    t["drift_percent"],
                    t["rpe_rot_mean_deg"],
                    s["loops_accepted"],
                    s["odometry_ms_mean"],
                ]
            )
    header = [
        "drive",
        "method",
        "scans",
        "GT path [m]",
        "OXTS check",
        "ATE RMSE [m]",
        "drift /50 m [%]",
        "RPE rot /50 m [deg]",
        "loops accepted",
        "odometry ms/scan",
    ]
    write(os.path.join(results, "odometry_0926.md"), markdown_table(header, rows))
    agg = {}
    for m, v in totals.items():
        a = np.array(v, dtype=float)
        use = a[:, 4] > 0
        agg[m] = {
            "drives": len(v),
            "false_loops_all_drives": int(a[:, 2].sum()),
            "odometry_ms_mean_all_drives": float(a[:, 3].mean()),
            "scored_rule": "OXTS check valid and GT path > 50 m",
            "scored_drives": int(use.sum()),
            "scored_path_m": float(a[use, 0].sum()),
            "ate_rmse_mean_m": float(a[use, 1].mean()),
            "drift_percent_mean": float(np.nanmean(a[use, 5])),
        }
    dump_json(agg, os.path.join(results, "odometry_0926_aggregate.json"))
    text = markdown_table(
        [
            "method",
            "scored drives",
            "scored path [m]",
            "mean ATE RMSE [m]",
            "mean drift /50 m [%]",
            "false loops (all 7 drives)",
            "mean odometry ms/scan (all 7)",
        ],
        [
            [
                m,
                g["scored_drives"],
                g["scored_path_m"],
                g["ate_rmse_mean_m"],
                g["drift_percent_mean"],
                g["false_loops_all_drives"],
                g["odometry_ms_mean_all_drives"],
            ]
            for m, g in agg.items()
        ],
    )
    write(os.path.join(results, "odometry_0926_aggregate.md"), text)


def plot_loop(work: str, results: str) -> None:
    os.makedirs(os.path.join(results, "plots"), exist_ok=True)
    run = lambda n, f: np.loadtxt(os.path.join(work, "runs", n, f))  # noqa: E731
    gt = run("0027_p2pl", "ground_truth.tum")
    fig, axes = plt.subplots(1, 2, figsize=(13, 6))
    for ax, name, title in (
        (axes[0], "0027_p2pl", "scan-to-map point-to-plane"),
        (axes[1], "0027_p2pl_scan2scan", "scan-to-scan ablation"),
    ):
        od = run(name, "odometry.tum")
        lc = run(name, "loop_closed.tum")
        ax.plot(gt[:, 1], gt[:, 2], "k-", lw=2, label="OXTS ground truth (LiDAR frame)")
        ax.plot(od[:, 1], od[:, 2], "--", color="tab:red", label="odometry only")
        ax.plot(lc[:, 1], lc[:, 2], "-", color="tab:blue", label="odometry + loop closure")
        loops = np.genfromtxt(
            os.path.join(work, "runs", name, "loops.csv"), delimiter=",", names=True, dtype=None, encoding=None
        )
        frames = list(np.atleast_1d(loops["query_frame"])), list(np.atleast_1d(loops["match_frame"]))
        stamps_idx = {int(f): i for i, f in enumerate(range(0, 2 * len(gt), 2))}
        for q, m in zip(*frames, strict=True):
            iq, im = stamps_idx[int(q)], stamps_idx[int(m)]
            ax.plot([lc[iq, 1], lc[im, 1]], [lc[iq, 2], lc[im, 2]], color="tab:green", lw=1)
        ax.set_title(f"2011_09_30_drive_0027: {title}\n(green: accepted loop edges)")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.axis("equal")
        ax.grid(alpha=0.3)
        ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(results, "plots", "trajectories_0027.png"), dpi=110)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4))
    for name, label, style in (
        ("0027_p2pl", "p2pl odometry", "--"),
        ("0027_p2pl", "p2pl + loops", "-"),
        ("0027_p2pl_scan2scan", "scan-to-scan odometry", ":"),
        ("0027_p2pl_scan2scan", "scan-to-scan + loops", "-."),
    ):
        f = "odometry.tum" if "odometry" in label else "loop_closed.tum"
        e = run(name, f)
        ax.plot(e[:, 0], np.linalg.norm(e[:, 1:4] - gt[:, 1:4], axis=1), style, label=label)
    ax.set_xlabel("time [s]")
    ax.set_ylabel("position error, unaligned [m]")
    ax.set_yscale("log")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title("2011_09_30_drive_0027: error vs OXTS (both start at the identity)")
    fig.tight_layout()
    fig.savefig(os.path.join(results, "plots", "error_over_time_0027.png"), dpi=110)
    plt.close(fig)


def reloc(work: str, results: str) -> None:
    src = os.path.join(work, "reloc")
    dst = os.path.join(results, "relocalization")
    os.makedirs(dst, exist_ok=True)
    for f in ("summary.json", "queries.csv"):
        shutil.copy(os.path.join(src, f), dst)
    s = load_json(os.path.join(src, "summary.json"))
    rows = []
    for name in ("heldout", "revisit", "negative"):
        t = s["sets"][name]
        rows.append(
            [
                name,
                t["queries"],
                t["accepted"],
                t["success"],
                t["success_rate"],
                t["wrong_accepts"],
                t["median_err_trans_m"] if t["success"] else None,
                t["median_err_rot_deg"] if t["success"] else None,
                t["median_ms"],
            ]
        )
    header = [
        "query set",
        "queries",
        "accepted",
        "success",
        "success rate",
        "wrong accepts",
        "median err [m]",
        "median err [deg]",
        "median ms/query",
    ]
    q = reloc_summary.read_queries(os.path.join(src, "queries.csv"))
    by_dist = reloc_summary.success_by_distance(q)
    dump_json({"success_by_distance": by_dist}, os.path.join(dst, "success_by_distance.json"))
    text = (
        markdown_table(header, rows)
        + "\n"
        + markdown_table(
            ["GT distance to nearest map keyframe", "queries", "success", "success rate", "wrong accepts"],
            [[b["bin_m"] + " m", b["queries"], b["success"], b["success_rate"], b["wrong_accepts"]] for b in by_dist],
        )
    )
    write(os.path.join(results, "relocalization.md"), text)


def calib(work: str, results: str) -> None:
    dst = os.path.join(results, "calibration")
    os.makedirs(dst, exist_ok=True)
    shutil.copy(os.path.join(work, "calib_trials.csv"), dst)
    rows = calib_summary.read_trials(os.path.join(work, "calib_trials.csv"))
    tune = {"2011_09_26_drive_0009_sync", "2011_09_26_drive_0014_sync"}
    s = calib_summary.summarize(rows, tune)
    s["median_trial_ms"] = calib_summary.median([r["ms"] for r in rows])
    dump_json(s, os.path.join(dst, "summary.json"))
    table = []
    for lv in s["levels"]:
        mag = (
            "0"
            if lv["kind"] == "none"
            else (f"{lv['magnitude']:g} deg" if lv["kind"] == "rotation" else f"{100 * lv['magnitude']:g} cm")
        )
        table.append(
            [
                lv["kind"],
                mag,
                lv["trials"],
                lv["flag_rate"],
                lv["median_F"],
                lv["median_residual_rot_deg"],
                lv["residual_rot_below_0p5_deg"],
                lv["refine_hit_bound_rate"],
            ]
        )
    header = [
        "perturbation",
        "size",
        "trials",
        "flagged (detection / false-alarm rate)",
        "median F",
        "median rotation error after refinement [deg]",
        "share < 0.5 deg",
        "refinement hit 3 deg bound",
    ]
    write(
        os.path.join(results, "calibration.md"),
        f"Threshold F < {s['threshold_F']:.3f} ({s['threshold_rule']}); {s['test_windows']} test windows.\n\n"
        + markdown_table(header, table),
    )

    fig, ax = plt.subplots(figsize=(7, 4))
    for kind, color in (("rotation", "tab:blue"), ("translation", "tab:orange")):
        lv = [x for x in s["levels"] if x["kind"] == kind]
        xs = [x["magnitude"] * (1 if kind == "rotation" else 10) for x in lv]
        ax.plot(
            xs,
            [x["flag_rate"] for x in lv],
            "o-",
            color=color,
            label=f"{kind} ({'deg' if kind == 'rotation' else 'x10 cm'})",
        )
    none = [x for x in s["levels"] if x["kind"] == "none"][0]
    ax.axhline(none["flag_rate"], color="gray", ls="--", label="false alarms (no perturbation)")
    ax.set_xlabel("injected error")
    ax.set_ylabel("flagged as mis-calibrated")
    ax.set_ylim(0, 1.05)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title("LiDAR-camera mis-alignment detection (test drives)")
    fig.tight_layout()
    os.makedirs(os.path.join(results, "plots"), exist_ok=True)
    fig.savefig(os.path.join(results, "plots", "calibration_detection.png"), dpi=110)
    plt.close(fig)


IMU_RUNS = [
    ("0027_p2pl", "2011_09_30_drive_0027", "p2pl scan-to-map"),
    ("0027_scan2scan", "2011_09_30_drive_0027", "p2pl scan-to-scan (ablation)"),
] + [(f"0926_{d}", f"2011_09_26_drive_{d}", "p2pl scan-to-map") for d in ("0009", "0014", "0023", "0032", "0039")]
IMU_VARIANTS = [
    ("odometry", "LiDAR odometry"),
    ("lio_lidar_only", "graph, LiDAR factors only"),
    ("lio_imu10", "+ IMU factors, 10 Hz sync OXTS"),
    ("lio_imu100", "+ IMU factors, 100 Hz OXTS"),
    ("imu_dead_reckoning", "IMU only (100 Hz)"),
]


def imu(work: str, results: str) -> None:
    root = os.path.join(work, "imu")
    rows, he_rows, to_rows, summary = [], [], [], {}
    for name, drive, odo in IMU_RUNS:
        src = os.path.join(root, name)
        dst = os.path.join(results, "imu", name)
        os.makedirs(dst, exist_ok=True)
        gt = trajectory_metrics.load(os.path.join(src, "ground_truth.tum"))
        m = {
            k: trajectory_metrics.evaluate(gt, trajectory_metrics.load(os.path.join(src, f"{k}.tum"))).as_dict()
            for k, _ in IMU_VARIANTS
        }
        lio = load_json(os.path.join(src, "lio.json"))
        he = load_json(os.path.join(src, "handeye.json"))
        to = imu_summary.time_offset_summary(imu_summary.read_csv(os.path.join(src, "time_offset.csv")))
        inj = imu_summary.injection_summary(
            imu_summary.read_csv(os.path.join(src, "handeye.csv")), "injected_deg", "rot_err_deg"
        )
        summary[name] = {"metrics": m, "lio": lio, "handeye": he, "handeye_injection": inj, "time_offset": to}
        dump_json(summary[name], os.path.join(dst, "metrics.json"))
        for f in ("handeye.csv", "time_offset.csv", "handeye.json", "lio.json"):
            shutil.copy(os.path.join(src, f), dst)
        for k, label in IMU_VARIANTS:
            r = m[k]
            rows.append(
                [
                    drive,
                    odo,
                    label,
                    r["ate_rmse_m"],
                    r["rpe_trans_mean_m"],
                    r["rpe_rot_mean_deg"],
                    r["endpoint_error_m"],
                ]
            )
        if name != "0027_scan2scan":
            sv = he["rot_singular_values"]
            ax = he["rot_err_axes_deg"]
            weak = he["trans_weak_direction"]
            he_rows.append(
                [
                    drive,
                    he["pairs"],
                    he["rot_err_vs_kitti_deg"],
                    ax[0],
                    ax[1],
                    ax[2],
                    sv[1] / sv[0],
                    inj[1.0]["max_abs"],
                    inj[5.0]["max_abs"],
                    abs(weak[2]),
                ]
            )
            to_rows.append(
                [
                    drive,
                    lio["scans"],
                    to["100hz"]["estimated_ms"],
                    to["10hz"]["estimated_ms"],
                    to["100hz"]["cost_reduction"],
                    to["100hz"]["max_abs_recovery_error_ms"],
                    to["10hz"]["max_abs_recovery_error_ms"],
                ]
            )
    dump_json(summary, os.path.join(results, "imu", "summary.json"))
    header = [
        "drive",
        "LiDAR odometry",
        "variant",
        "ATE RMSE [m]",
        "RPE 50 m [m]",
        "RPE 50 m [deg]",
        "end-point error [m]",
    ]
    write(os.path.join(results, "imu_lio.md"), markdown_table(header, rows, digits=3))
    header = [
        "drive",
        "pairs",
        "rot. error vs calib_imu_to_velo [deg]",
        "roll err [deg]",
        "pitch err [deg]",
        "yaw err [deg]",
        "sv2/sv1 (rotation excitation)",
        "injected 1 deg: max error [deg]",
        "injected 5 deg: max error [deg]",
        "translation weak axis |z|",
    ]
    write(os.path.join(results, "imu_handeye.md"), markdown_table(header, he_rows, digits=3))
    header = [
        "drive",
        "scans",
        "offset, 100 Hz OXTS [ms]",
        "offset, 10 Hz OXTS [ms]",
        "cost reduction vs 0 ms (100 Hz)",
        "injected +-21..99 ms: max error, 100 Hz [ms]",
        "injected: max error, 10 Hz [ms]",
    ]
    write(os.path.join(results, "imu_time_offset.md"), markdown_table(header, to_rows, digits=2))

    os.makedirs(os.path.join(results, "plots"), exist_ok=True)
    load = lambda n, f: np.loadtxt(os.path.join(root, n, f))  # noqa: E731
    fig, axes = plt.subplots(1, 2, figsize=(13, 6))
    for ax, name, title in (
        (axes[0], "0027_p2pl", "scan-to-map odometry"),
        (axes[1], "0027_scan2scan", "scan-to-scan odometry (ablation)"),
    ):
        g = load(name, "ground_truth.tum")
        ax.plot(g[:, 1], g[:, 2], "k-", lw=2, label="OXTS ground truth (LiDAR frame)")
        for f, label, style in (
            ("odometry.tum", "LiDAR odometry", "--"),
            ("lio_imu10.tum", "+ IMU 10 Hz", ":"),
            ("lio_imu100.tum", "+ IMU 100 Hz", "-"),
        ):
            e = load(name, f)
            ax.plot(e[:, 1], e[:, 2], style, label=label)
        ax.set_title(f"2011_09_30_drive_0027: {title}")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.axis("equal")
        ax.grid(alpha=0.3)
        ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(results, "plots", "lio_0027.png"), dpi=110)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--work", required=True)
    ap.add_argument("--results", required=True)
    a = ap.parse_args()
    loop_table(a.work, a.results)
    odometry_table(a.work, a.results)
    plot_loop(a.work, a.results)
    reloc(a.work, a.results)
    calib(a.work, a.results)
    if os.path.isdir(os.path.join(a.work, "imu")):
        imu(a.work, a.results)
    print("results written to", a.results)
    return 0


if __name__ == "__main__":
    sys.exit(main())
