"""Relocalization success as a function of the distance to the nearest map keyframe."""

from __future__ import annotations

import csv


def read_queries(path: str) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def success_by_distance(rows: list[dict], edges: tuple[float, ...] = (0.0, 1.0, 2.0, 4.0, 10.0)) -> list[dict]:
    """Bins non-negative queries by GT distance to the map and reports success / wrong accepts."""
    out = []
    for lo, hi in zip(edges[:-1], edges[1:], strict=True):
        rs = [r for r in rows if r["set"] != "negative" and lo <= float(r["gt_dist_to_map_m"]) < hi]
        n = len(rs)
        succ = sum(int(r["success"]) for r in rs)
        wrong = sum(1 for r in rs if int(r["accepted"]) and not int(r["success"]))
        out.append(
            {
                "bin_m": f"{lo:g}-{hi:g}",
                "queries": n,
                "success": succ,
                "success_rate": succ / n if n else None,
                "wrong_accepts": wrong,
            }
        )
    return out
