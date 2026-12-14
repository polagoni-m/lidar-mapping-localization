"""Turns lml_calib_check trial rows into detection / estimation statistics.

The detection threshold on F (fraction of grid neighbours scoring below the current extrinsic)
is chosen on the tuning drives only: the 5th percentile of F over unperturbed windows, so about
5% false alarms are expected there. Test drives are scored with that fixed threshold.
"""

from __future__ import annotations

import csv
import math
from collections import defaultdict
from collections.abc import Iterable, Sequence


def read_trials(path: str) -> list[dict]:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k, v in r.items():
            if k not in ("drive", "kind"):
                r[k] = float(v)
    return rows


def percentile(values: Sequence[float], q: float) -> float:
    """Linear-interpolated percentile, q in [0, 100]."""
    if not values:
        raise ValueError("empty")
    s = sorted(values)
    pos = (len(s) - 1) * q / 100.0
    lo = math.floor(pos)
    hi = math.ceil(pos)
    return s[lo] + (s[hi] - s[lo]) * (pos - lo)


def median(values: Sequence[float]) -> float | None:
    return percentile(values, 50.0) if values else None


def choose_threshold(rows: Iterable[dict], tune_drives: set[str], q: float = 5.0) -> float:
    controls = [r["F_perturbed"] for r in rows if r["kind"] == "none" and r["drive"] in tune_drives]
    return percentile(controls, q)


def summarize(rows: list[dict], tune_drives: set[str], q: float = 5.0, bound_deg: float = 2.9) -> dict:
    tau = choose_threshold(rows, tune_drives, q)
    groups: dict[tuple[str, float], list[dict]] = defaultdict(list)
    for r in rows:
        if r["drive"] in tune_drives:
            continue
        groups[(r["kind"], r["magnitude"])].append(r)
    levels = []
    for (kind, mag), rs in sorted(groups.items(), key=lambda kv: (kv[0][0] != "none", kv[0][0], kv[0][1])):
        flagged = [r for r in rs if r["F_perturbed"] < tau]
        at_bound = [r for r in rs if r["est_corr_rot_deg"] >= bound_deg]
        resid = [r["residual_rot_deg"] for r in rs]
        levels.append(
            {
                "kind": kind,
                "magnitude": mag,
                "trials": len(rs),
                "flag_rate": len(flagged) / len(rs),
                "median_F": median([r["F_perturbed"] for r in rs]),
                "median_injected_rot_deg": median([r["inj_rot_deg"] for r in rs]),
                "median_residual_rot_deg": median(resid),
                "residual_rot_below_0p5_deg": sum(1 for x in resid if x < 0.5) / len(rs),
                "refine_hit_bound_rate": len(at_bound) / len(rs),
            }
        )
    test_windows = {(r["drive"], r["window_start"]) for r in rows if r["drive"] not in tune_drives}
    return {
        "threshold_F": tau,
        "threshold_rule": f"{q:g}th percentile of F on unperturbed tuning windows",
        "tune_drives": sorted(tune_drives),
        "test_windows": len(test_windows),
        "levels": levels,
    }
