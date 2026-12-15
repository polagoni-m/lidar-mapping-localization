"""ATE / RPE with evo (https://github.com/MichaelGrupp/evo) on TUM trajectories."""

from __future__ import annotations

import copy
from dataclasses import asdict, dataclass

from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface


@dataclass
class TrajectoryMetrics:
    frames: int
    path_length_m: float
    ate_rmse_m: float
    ate_mean_m: float
    ate_max_m: float
    rpe_trans_mean_m: float | None
    rpe_rot_mean_deg: float | None
    rpe_delta_m: float
    drift_percent: float | None
    endpoint_error_m: float

    def as_dict(self) -> dict:
        return asdict(self)


def ground_truth_check(xyz, max_step_m: float = 8.0, max_z_range_m: float = 30.0) -> dict:
    """Flags OXTS ground truth that cannot be right for a car on KITTI's streets.

    xyz: (N, 3) positions. A jump of more than max_step_m between consecutive scans (0.2 s apart)
    or an altitude range above max_z_range_m marks the reference as unusable.
    """
    import numpy as np

    p = np.asarray(xyz, dtype=float)
    steps = np.linalg.norm(np.diff(p, axis=0), axis=1) if len(p) > 1 else np.zeros(1)
    z_range = float(p[:, 2].max() - p[:, 2].min()) if len(p) else 0.0
    max_step = float(steps.max())
    return {
        "max_step_m": max_step,
        "z_range_m": z_range,
        "valid": bool(max_step <= max_step_m and z_range <= max_z_range_m),
    }


def load(path: str) -> PoseTrajectory3D:
    return file_interface.read_tum_trajectory_file(path)


def evaluate(gt: PoseTrajectory3D, est: PoseTrajectory3D, rpe_delta_m: float = 50.0) -> TrajectoryMetrics:
    """ATE after an SE(3) Umeyama alignment and RPE over rpe_delta_m sub-trajectories (all pairs).

    The endpoint error is measured without alignment: both trajectories start at the identity.
    """
    ref, est = sync.associate_trajectories(gt, est, max_diff=0.01)
    endpoint = float(((ref.positions_xyz[-1] - est.positions_xyz[-1]) ** 2).sum() ** 0.5)
    aligned = copy.deepcopy(est)
    aligned.align(ref, correct_scale=False)

    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, aligned))
    st = ape.get_all_statistics()

    rpe_t = rpe_r = drift = None
    if ref.path_length > 1.5 * rpe_delta_m:
        rt = metrics.RPE(
            metrics.PoseRelation.translation_part, delta=rpe_delta_m, delta_unit=metrics.Unit.meters, all_pairs=True
        )
        rt.process_data((ref, est))
        rr = metrics.RPE(
            metrics.PoseRelation.rotation_angle_deg, delta=rpe_delta_m, delta_unit=metrics.Unit.meters, all_pairs=True
        )
        rr.process_data((ref, est))
        rpe_t = float(rt.get_statistic(metrics.StatisticsType.mean))
        rpe_r = float(rr.get_statistic(metrics.StatisticsType.mean))
        drift = 100.0 * rpe_t / rpe_delta_m
    return TrajectoryMetrics(
        frames=int(ref.num_poses),
        path_length_m=float(ref.path_length),
        ate_rmse_m=float(st["rmse"]),
        ate_mean_m=float(st["mean"]),
        ate_max_m=float(st["max"]),
        rpe_trans_mean_m=rpe_t,
        rpe_rot_mean_deg=rpe_r,
        rpe_delta_m=rpe_delta_m,
        drift_percent=drift,
        endpoint_error_m=endpoint,
    )
