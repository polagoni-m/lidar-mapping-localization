import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "python"))

from lml_eval import calib_summary, imu_summary, reloc_summary  # noqa: E402
from lml_eval.tables import fmt, markdown_table  # noqa: E402


def test_fmt_and_table():
    assert fmt(None) == "n/a"
    assert fmt(True) == "yes"
    assert fmt(3) == "3"
    assert fmt(0.12345, 3) == "0.123"
    t = markdown_table(["a", "b"], [[1, 2.5]])
    assert t.splitlines()[0] == "| a | b |"
    assert t.splitlines()[2] == "| 1 | 2.50 |"
    with pytest.raises(ValueError):
        markdown_table(["a"], [[1, 2]])


def test_percentile_matches_numpy():
    v = [3.0, 1.0, 4.0, 1.5, 9.0, 2.6]
    for q in (0, 5, 50, 95, 100):
        assert math.isclose(calib_summary.percentile(v, q), float(np.percentile(v, q)))


def _row(drive, kind, mag, F, corr=0.2, resid=0.2):
    return {
        "drive": drive,
        "kind": kind,
        "magnitude": mag,
        "F_perturbed": F,
        "inj_rot_deg": mag if kind == "rotation" else 0.0,
        "est_corr_rot_deg": corr,
        "residual_rot_deg": resid,
        "window_start": 0.0,
        "ms": 1.0,
    }


def test_calib_threshold_comes_from_tuning_controls_only():
    rows = [_row("tune", "none", 0.0, f) for f in (0.90, 0.95, 0.97, 0.99)]
    rows += [_row("test", "none", 0.0, 0.10)]  # a test control must not move the threshold
    rows += [_row("test", "rotation", 1.0, 0.5), _row("test", "rotation", 1.0, 0.95, corr=3.0, resid=1.0)]
    s = calib_summary.summarize(rows, {"tune"})
    assert math.isclose(s["threshold_F"], calib_summary.percentile([0.90, 0.95, 0.97, 0.99], 5.0))
    levels = {(lv["kind"], lv["magnitude"]): lv for lv in s["levels"]}
    assert levels[("none", 0.0)]["flag_rate"] == 1.0
    rot = levels[("rotation", 1.0)]
    assert rot["trials"] == 2
    assert rot["flag_rate"] == 0.5
    assert rot["refine_hit_bound_rate"] == 0.5
    assert rot["residual_rot_below_0p5_deg"] == 0.5


def test_reloc_success_by_distance():
    rows = [
        {"set": "heldout", "gt_dist_to_map_m": "0.4", "success": "1", "accepted": "1"},
        {"set": "revisit", "gt_dist_to_map_m": "3.0", "success": "0", "accepted": "1"},
        {"set": "revisit", "gt_dist_to_map_m": "3.5", "success": "0", "accepted": "0"},
        {"set": "negative", "gt_dist_to_map_m": "-1", "success": "0", "accepted": "0"},
    ]
    bins = {b["bin_m"]: b for b in reloc_summary.success_by_distance(rows)}
    assert bins["0-1"]["success_rate"] == 1.0
    assert bins["2-4"]["queries"] == 2
    assert bins["2-4"]["wrong_accepts"] == 1
    assert bins["4-10"]["success_rate"] is None


def _write_tum(path, xyz, yaw):
    with open(path, "w") as f:
        for i, (p, a) in enumerate(zip(xyz, yaw, strict=True)):
            f.write(f"{0.1 * i:.3f} {p[0]} {p[1]} {p[2]} 0 0 {math.sin(a / 2)} {math.cos(a / 2)}\n")


def test_trajectory_metrics_with_evo(tmp_path):
    trajectory_metrics = pytest.importorskip("lml_eval.trajectory_metrics")
    n = 400
    s = np.linspace(0, 2 * math.pi, n)
    gt = np.stack([60 * np.cos(s), 40 * np.sin(s), np.zeros(n)], axis=1)
    yaw = s + math.pi / 2
    _write_tum(tmp_path / "gt.tum", gt, yaw)
    # A rigidly rotated copy: zero ATE after alignment, but a large end-point error.
    c, si = math.cos(0.05), math.sin(0.05)
    R = np.array([[c, -si, 0], [si, c, 0], [0, 0, 1]])
    est = (R @ gt.T).T
    _write_tum(tmp_path / "est.tum", est, yaw + 0.05)
    m = trajectory_metrics.evaluate(
        trajectory_metrics.load(str(tmp_path / "gt.tum")), trajectory_metrics.load(str(tmp_path / "est.tum"))
    )
    assert m.ate_rmse_m < 1e-6
    assert m.frames == n
    assert m.endpoint_error_m > 1.0
    assert m.rpe_rot_mean_deg is not None and m.rpe_rot_mean_deg < 1e-3


def test_readme_table_markers(tmp_path):
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "scripts"))
    import update_readme_tables

    (tmp_path / "t.md").write_text("| a |\n|---|\n| 1 |\n")
    text = "intro\n<!-- BEGIN t -->\nold\n<!-- END t -->\noutro\n"
    out = update_readme_tables.fill(text, str(tmp_path))
    assert "| 1 |" in out and "old" not in out
    assert out.startswith("intro") and out.endswith("outro\n")


def test_ground_truth_check():
    trajectory_metrics = pytest.importorskip("lml_eval.trajectory_metrics")
    good = np.stack([np.arange(100) * 1.8, np.zeros(100), np.zeros(100)], axis=1)
    assert trajectory_metrics.ground_truth_check(good)["valid"]
    jump = good.copy()
    jump[50:, 1] += 14.0
    assert not trajectory_metrics.ground_truth_check(jump)["valid"]
    sinking = good.copy()
    sinking[:, 2] = -np.arange(100) * 1.0
    chk = trajectory_metrics.ground_truth_check(sinking)
    assert not chk["valid"] and chk["z_range_m"] > 90


def test_imu_injection_summary():
    rows = [
        {"injected_deg": "0.0", "rot_err_deg": "0.4"},
        {"injected_deg": "1.0", "rot_err_deg": "-0.2"},
        {"injected_deg": "1.0", "rot_err_deg": "0.6"},
        {"injected_deg": "1.0", "rot_err_deg": "0.3"},
    ]
    s = imu_summary.injection_summary(rows, "injected_deg", "rot_err_deg")
    assert s[0.0] == {"trials": 1, "median_abs": 0.4, "max_abs": 0.4}
    assert s[1.0]["trials"] == 3
    assert s[1.0]["median_abs"] == pytest.approx(0.3)
    assert s[1.0]["max_abs"] == pytest.approx(0.6)


def test_time_offset_summary():
    rows = [
        {
            "imu": "100hz",
            "injected_ms": "0.0",
            "estimated_ms": "65",
            "error_ms": "65",
            "cost": "1",
            "cost_at_zero": "4",
        },
        {
            "imu": "100hz",
            "injected_ms": "-53.0",
            "estimated_ms": "12.5",
            "error_ms": "0.5",
            "cost": "1",
            "cost_at_zero": "2",
        },
        {
            "imu": "100hz",
            "injected_ms": "47.0",
            "estimated_ms": "111",
            "error_ms": "-1.0",
            "cost": "1",
            "cost_at_zero": "3",
        },
        {
            "imu": "10hz",
            "injected_ms": "0.0",
            "estimated_ms": "110",
            "error_ms": "110",
            "cost": "2",
            "cost_at_zero": "4",
        },
    ]
    s = imu_summary.time_offset_summary(rows)
    assert s["100hz"]["estimated_ms"] == 65.0
    assert s["100hz"]["cost_reduction"] == pytest.approx(0.75)
    assert s["100hz"]["injections"] == 2
    assert s["100hz"]["max_abs_recovery_error_ms"] == pytest.approx(1.0)
    assert s["10hz"]["max_abs_recovery_error_ms"] is None
