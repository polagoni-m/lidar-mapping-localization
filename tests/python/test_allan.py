import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "python"))

from lml_eval import allan  # noqa: E402


def test_white_noise_density_is_recovered():
    # Discrete white noise of density N at rate f has per-sample std N * sqrt(f).
    rng = np.random.default_rng(0)
    rate, n_true = 100.0, 0.02
    x = rng.normal(0.0, n_true * np.sqrt(rate), 200_000)
    taus, adev = allan.overlapping_adev(x, rate, allan.log_spaced_clusters(len(x)))
    fit = allan.white_noise_density(taus, adev, tau_max=1.0)
    assert abs(fit["N"] / n_true - 1.0) < 0.05
    assert abs(fit["free_slope"] + 0.5) < 0.05


def test_constant_signal_has_zero_deviation_and_short_records_are_skipped():
    taus, adev = allan.overlapping_adev(np.full(100, 3.0), 10.0, [1, 5, 49, 50, 80])
    assert np.allclose(taus, [0.1, 0.5, 4.9, 5.0])
    assert np.allclose(adev, 0.0)
