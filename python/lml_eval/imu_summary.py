"""Summaries of the LiDAR-IMU calibration logs written by apps/lml_imu."""

from __future__ import annotations

import csv
import statistics


def read_csv(path: str) -> list[dict]:
    with open(path) as f:
        return list(csv.DictReader(f))


def injection_summary(rows: list[dict], key: str, err: str) -> dict:
    """Groups rows by the injected value `key` and reports median / max |err| per group."""
    groups: dict[float, list[float]] = {}
    for r in rows:
        groups.setdefault(float(r[key]), []).append(abs(float(r[err])))
    return {
        k: {"trials": len(v), "median_abs": statistics.median(v), "max_abs": max(v)} for k, v in sorted(groups.items())
    }


def time_offset_summary(rows: list[dict]) -> dict:
    """Per IMU rate: the estimate without injection and the worst recovery error with injection."""
    out: dict[str, dict] = {}
    for imu in sorted({r["imu"] for r in rows}):
        sub = [r for r in rows if r["imu"] == imu]
        base = [r for r in sub if float(r["injected_ms"]) == 0.0]
        inj = [r for r in sub if float(r["injected_ms"]) != 0.0]
        b = base[0]
        out[imu] = {
            "estimated_ms": float(b["estimated_ms"]),
            "cost_reduction": 1.0 - float(b["cost"]) / float(b["cost_at_zero"]),
            "injections": len(inj),
            "max_abs_recovery_error_ms": max(abs(float(r["error_ms"])) for r in inj) if inj else None,
        }
    return out
