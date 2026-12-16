"""Overlapping Allan deviation and white-noise density fits for IMU noise parameters."""

from __future__ import annotations

import numpy as np


def overlapping_adev(x, rate_hz: float, m_list) -> tuple[np.ndarray, np.ndarray]:
    """Overlapping Allan deviation of a rate signal x (one sample per 1/rate_hz seconds).

    For cluster size m (tau = m / rate) with theta = cumulative sum of x / rate:
        avar(tau) = sum_k (theta[k+2m] - 2 theta[k+m] + theta[k])^2 / (2 tau^2 (N - 2m))
    Cluster sizes with fewer than 2m + 1 samples are skipped.
    """
    x = np.asarray(x, dtype=float)
    theta = np.concatenate([[0.0], np.cumsum(x) / rate_hz])
    n = len(theta)
    taus, adevs = [], []
    for m in m_list:
        m = int(m)
        if m < 1 or n < 2 * m + 1:
            continue
        tau = m / rate_hz
        d = theta[2 * m :] - 2.0 * theta[m : n - m] + theta[: n - 2 * m]
        taus.append(tau)
        adevs.append(np.sqrt(np.sum(d * d) / (2.0 * tau * tau * (n - 2 * m))))
    return np.asarray(taus), np.asarray(adevs)


def log_spaced_clusters(n_samples: int, points: int = 40) -> np.ndarray:
    """Unique integer cluster sizes from 1 up to n_samples / 3, log spaced."""
    top = max(1, n_samples // 3)
    return np.unique(np.round(np.logspace(0, np.log10(top), points)).astype(int))


def white_noise_density(taus, adevs, tau_max: float) -> dict:
    """Fits sigma(tau) = N / sqrt(tau) on tau <= tau_max (least squares in log space with the
    slope fixed to -1/2) and reports the free log-log slope over the same range as a check.

    N is in units of x / sqrt(Hz) (e.g. m/s^2/sqrt(Hz) or rad/s/sqrt(Hz)): the continuous-time
    noise density that GTSAM's preintegration parameters expect.
    """
    taus = np.asarray(taus)
    adevs = np.asarray(adevs)
    sel = taus <= tau_max
    lt, la = np.log(taus[sel]), np.log(adevs[sel])
    log_n = float(np.mean(la + 0.5 * lt))
    slope = float(np.polyfit(lt, la, 1)[0]) if sel.sum() >= 2 else float("nan")
    i_min = int(np.argmin(adevs))
    return {
        "N": float(np.exp(log_n)),
        "fit_tau_max_s": float(tau_max),
        "fit_points": int(sel.sum()),
        "free_slope": slope,
        "min_adev": float(adevs[i_min]),
        "tau_at_min_s": float(taus[i_min]),
        # Bias instability estimate B = min adev / 0.664 (flat part of the Allan curve), only
        # meaningful if the curve actually flattens inside the record.
        "bias_instability": float(adevs[i_min] / 0.664),
    }
