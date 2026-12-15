#!/usr/bin/env python3
"""Summarises the refinement-stage ablation on the two tuning drives (0009, 0014).

Inputs: two lml_calib_check CSVs over the tuning drives, one run with --coarse-stage and one
without (same windows, same seed). Output: median rotation error after refinement per level.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections import defaultdict

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))
from lml_eval.calib_summary import median, read_trials  # noqa: E402


def per_level(path: str) -> dict:
    groups = defaultdict(list)
    for r in read_trials(path):
        groups[f"{r['kind']} {r['magnitude']:g}"].append(r["residual_rot_deg"])
    return {k: {"trials": len(v), "median_residual_rot_deg": median(v)} for k, v in sorted(groups.items())}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--coarse", required=True)
    ap.add_argument("--fine", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = {"coarse_then_sharp": per_level(a.coarse), "sharp_only": per_level(a.fine)}
    with open(a.out, "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
