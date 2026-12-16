# lidar-mapping-localization

A C++17 3D LiDAR odometry and mapping stack evaluated on KITTI raw data. It has six parts:

- **LOAM-style scan-to-map registration.** Point-to-plane ICP or GICP runs Gauss-Newton on SE(3)
  with Sophus. Its analytic Jacobians are unit-tested against numeric ones.
- **GTSAM pose graph.** Loop closures come from Scan Context plus a radius search, each verified
  by ICP.
- **Global relocalization in a prebuilt map.** It starts from no initial pose.
- **LiDAR–camera extrinsic mis-alignment detector.** It aligns LiDAR depth discontinuities with
  image edges.
- **LiDAR–IMU.** On-manifold IMU preintegration (Forster et al.) with bias Jacobians, GTSAM
  `CombinedImuFactor` LiDAR-inertial smoothing, hand-eye LiDAR–IMU extrinsic calibration and
  LiDAR–IMU time-offset estimation, all from the OXTS GPS/IMU packets.
- **Tightly coupled LiDAR-inertial odometry.** Raw point-to-plane residuals and IMU preintegration
  factors in one iSAM2 smoother, with IMU deskewing, bias and velocity estimation and a
  LiDAR-inertial gravity initialisation ([section](#tightly-coupled-lidar-inertial-odometry)).

All results come from offline processing of public KITTI raw drives on a laptop (WSL2, Ubuntu
24.04, 4 OpenMP threads). Every number below comes from a file in [`results/`](results), which
`scripts/run_experiments.sh` (and, for the tightly coupled LIO,
`scripts/run_tight_lio.sh`) regenerates.

![trajectories](results/plots/trajectories_0027.png)

## Contents

1. [Architecture](#architecture)
2. [The math](#the-math)
3. [Data](#data)
4. [Results](#results)
5. [Tightly coupled LiDAR-inertial odometry](#tightly-coupled-lidar-inertial-odometry)
6. [Reproduce](#reproduce)
7. [Tests and CI](#tests-and-ci)
8. [Limitations](#limitations)

## Architecture

```
scan (.bin) ─► range filter 3–80 m ─► voxel 0.5 m ─► deskew (constant velocity, azimuth time)
                                                        │
            constant-velocity prediction ──────────────►│
                                                        ▼
                  voxel 1.0 m source ─► scan-to-map Gauss-Newton on SE(3) ◄── voxel local map
                                        (point-to-plane or GICP, Huber)       (1 m voxels, ≤20 pts,
                                                        │                      100 m radius)
                                   keyframe? (2 m / 10°)│──► insert into local map
                                                        ▼
            GTSAM pose graph ◄── BetweenFactor(odometry) ── keyframe node
                 ▲
                 └── BetweenFactor(loop) ◄── ICP verification (coarse-to-fine)
                                              ◄── Scan Context (ring key k-NN, column-shift yaw)
                                              ◄── radius search around the current estimate
saved keyframe map ─► relocalizer: Scan Context top-k ─► ICP vs submap ─► accept / reject
```

| Module | Files |
|---|---|
| KITTI IO, OXTS → poses, calibration files | `include/lml/kitti_io.hpp`, `src/kitti_io.cpp` |
| Voxel map, k-NN, plane fit, GICP covariances | `voxel_map.*` |
| Point-to-plane / GICP residuals, Jacobians, Gauss-Newton | `registration.*` |
| Odometry (deskew, prediction, keyframes) | `odometry.*` |
| Scan Context | `scan_context.*` |
| GTSAM pose graph (Pose3, BetweenFactor, LM) | `pose_graph.*` |
| Loop detection + verification, SLAM pipeline, map files | `loop_closure.*`, `slam.*`, `map_io.*` |
| Relocalization | `relocalization.*` |
| LiDAR–camera mis-alignment detector | `calib_check.*` |
| IMU preintegration (own implementation), OXTS IMU reader | `imu.*` |
| Hand-eye LiDAR–IMU extrinsic, time-offset search | `imu_calib.*` |
| LiDAR-inertial smoothing (GTSAM `CombinedImuFactor`) | `lio.*` |
| IMU propagation and deskewing, gravity/velocity initialisation | `imu_deskew.*` |
| Tightly coupled LIO (iSAM2, `PointToPlaneFactor`) | `tight_lio.*`, `point_to_plane_factor.hpp` |
| Apps | `apps/lml_slam.cpp`, `apps/lml_reloc.cpp`, `apps/lml_calib_check.cpp`, `apps/lml_imu.cpp`, `apps/lml_tlio.cpp` |
| Evaluation (evo ATE/RPE, tables, plots) | `python/lml_eval/`, `scripts/evaluate.py` |

## The math

### SE(3) and on-manifold updates

A pose is T = [R t; 0 1] ∈ SE(3), and it acts on points as T·p = R p + t. Increments live in
the Lie algebra: ξ = (ρ, φ) ∈ ℝ⁶. This is Sophus order, with translation first. The exponential
map Exp: ℝ⁶ → SE(3) turns an increment into a pose.

The solver uses a **left perturbation**, T ← Exp(δ)·T, so δ is expressed in the map frame.
Expanding to first order gives

    Exp(δ)·T·p ≈ T p + ρ + φ × (T p)   ⇒   ∂(Exp(δ) T p)/∂δ |₀ = [ I₃   −[T p]× ]

Every Gauss-Newton iteration does three things:

1. linearises the residuals at the current T;
2. solves (Σ Jᵀ W J) δ = −Σ Jᵀ W r;
3. retracts with T ← Exp(δ) T.

Rotations stay exactly on SO(3). There are no Euler angles and no re-orthonormalisation.

### Point-to-plane residual and Jacobian

For each source point p, the k = 5 nearest map points give a plane with mean q and normal n.
The normal is the eigenvector of the smallest eigenvalue of the neighbourhood covariance.
Neighbourhoods with (λ₁ − λ₀)/λ₂ < 0.05 are rejected because they are not planar. The residual
and Jacobian are

    r = nᵀ (T p − q)            J = ∂r/∂δ = nᵀ [ I₃   −[T p]× ]   (1×6)

A Huber weight with δ = 0.2 m limits the effect of outliers.

**GICP** uses r = T p − q with Jacobian [I₃ −[T p]×] and the Mahalanobis cost rᵀ(C_q + R C_p
Rᵀ)⁻¹ r. Both covariances are regularised to discs with eigenvalues (10⁻³, 1, 1).

`tests/test_se3_jacobians.cpp` compares both Jacobians with central differences of the residual
under the same perturbation, over 100 random poses each. It also checks the first-order identity
above.

### Pose graph

- **Nodes:** keyframe poses x_i ∈ SE(3).
- **Factors:**
  - a prior on x_0;
  - odometry BetweenFactors with z_{i,i+1} = T̂_iᵀ T̂_{i+1}, from the odometry poses;
  - loop BetweenFactors with z_{m,q} = the ICP result of the query keyframe against a submap of
    the match.

Each factor's error is e = Log(z_ijᵀ · x_iᵀ x_j) ∈ ℝ⁶. GTSAM Pose3 uses rotation-first tangent
order and right perturbation, so the sigmas are given in that order. Levenberg-Marquardt
minimises Σ ‖e‖²_Σ. The sigmas are:

| factor | σ rotation | σ translation |
|---|---|---|
| odometry | 0.005 rad | 0.05 m |
| loop | 0.01 rad | 0.1 m |

Loops use a Gaussian noise model by default. They are already verified by ICP. A unit test shows
that a Cauchy kernel would also switch off a *correct* loop whose initial residual is metres of
drift (`PoseGraph.CauchyKernelIgnoresALoopWithAHugeInitialResidual`). The Cauchy option stays
available, and a second test shows that it does protect against a wrong loop.

Non-keyframe poses follow their keyframe: T_frame = T_kf^opt · (T_kf^odom)⁻¹ · T_frame^odom.

### Scan Context and verification

- **Descriptor:** 20 rings × 60 sectors out to 80 m, each cell holding the maximum point height.
- **Retrieval:** the ring-key (occupancy per ring) k-NN gives 10 candidates. The column-shift
  cosine distance (< 0.35) picks the match, and the best shift gives the yaw.
- **Radius search:** a second path finds the nearest keyframe within 8 m of the current estimate.
- **Time gap:** both paths only consider keyframes ≥ 30 s older.
- **Verification:** coarse-to-fine ICP: two coarse passes (Huber δ = 2 m, then 1 m, 15 iterations
  each) and a final pass with the odometry settings. The coarse passes request 8 m and 3 m
  correspondence gates, but the voxel map's neighbour search only covers the 3×3×3 block of 1 m
  voxels around each point, so no correspondence is more than about 1–2 m away in any pass.
  Multi-metre offsets are closed over the iterations rather than in one step
  (`Registration.CoarseToFineRecoversAMultiMetreOffset` closes 6.7 m on a synthetic scene). A loop
  is accepted if fitness ≥ 0.6 (share of points within 0.3 m) and RMSE ≤ 0.25 m.

### LiDAR–camera mis-alignment (Levinson and Thrun, RSS 2013 style)

- **Image edges.** E = max absolute difference to the 8 neighbours. The inverse distance
  transform is D = α E + (1−α) max_n E_n γ^{d(n)}, with d the Chebyshev distance. It is computed
  exactly with two max-propagation passes.
- **LiDAR edges.** Depth discontinuities along each ring: X_i = max(r_{i−1}−r_i, r_{i+1}−r_i, 0)^½.
- **Score.** J(T) = Σ_frames Σ_i X_i · D(π(T_cam_velo p_i)).
- **Detection.** The statistic F is the share of the 728 grid neighbours Exp(±0.5°, ±5 cm)·T that
  score lower than T. The window is flagged when F falls below a threshold chosen on two tuning
  drives only.
- **Estimation.** Coordinate ascent over rotation, with steps from 0.25° down to 0.05°, inside a
  3° trust region.

### IMU preintegration (Forster, Carlone, Dellaert, Scaramuzza, T-RO 2017)

Between scans i and j the IMU samples (specific force ã, rate ω̃, both in the IMU body frame) are
integrated into increments that do not depend on the state at i:

    ΔR ← ΔR · Exp((ω̃ − b_g) δt)
    Δv ← Δv + ΔR (ã − b_a) δt
    Δp ← Δp + Δv δt + ½ ΔR (ã − b_a) δt²

and they predict R_j = R_i ΔR, v_j = v_i + g Δt + R_i Δv, p_j = p_i + v_i Δt + ½ g Δt² + R_i Δp.
The 9×9 covariance of (δφ, δv, δp) is propagated with A Σ Aᵀ + B Σ_η Bᵀ, using the right Jacobian
J_r of SO(3). The Jacobians ∂ΔR/∂b_g, ∂Δv/∂b_{g,a}, ∂Δp/∂b_{g,a} are accumulated too, so that a
bias update is applied to first order, ΔR(b + δb) ≈ ΔR · Exp(∂ΔR/∂b_g δb_g), without
re-integration. `tests/test_imu.cpp` checks:

- the prediction against a known continuous trajectory;
- the bias Jacobians against finite differences, and the first-order correction against
  re-integration;
- ΔR, Δv, Δp and the rotation covariance block against GTSAM's `PreintegratedImuMeasurements`.

In `lio.cpp` GTSAM's `CombinedImuFactor` (with bias random walk) links (pose, velocity, bias)
nodes at every scan, and the LiDAR odometry enters as `BetweenFactor<Pose3>` with σ = 0.005 rad
and 0.05 m. The navigation frame is z-up, its attitude starting from the first OXTS roll and
pitch; gravity is (0, 0, −9.81).

### LiDAR–IMU hand-eye and time offset

With X = T_velo_imu, a LiDAR motion A (from odometry) and the IMU motion B over the same
interval satisfy A X = X B:

- **Rotation:** log(R_A) = R_X log(R_B). This is solved in closed form with Kabsch on the stacked
  rotation vectors. The singular values of Σ log(R_A) log(R_B)ᵀ show how well each axis is
  excited.
- **Translation:** (R_A − I) t_X = R_X t_B − t_A, stacked and solved by SVD. Directions with a
  singular value below 5 % of the largest are left at zero, and the solver reports that weak
  direction.

For a car that mostly yaws, two things follow:

- the rotation *about* the vertical axis and the translation *along* it are close to
  unobservable;
- only the axis itself, i.e. roll and pitch of the extrinsic, is well determined.

The results show exactly this.

- **B rotations** come from integrating the 100 Hz gyro.
- **B translations** come from the OXTS INS pose increments. The IMU alone gives no translation
  without a velocity estimate, and the INS solution is the same device's fused output.

**Time offset.** The rotation angle of an interval does not depend on the frame. So the offset τ
is the shift that best matches |log(R_A)| of each LiDAR interval [t_{k−1}, t_k] to the gyro
rotation angle over [t_{k−1} + τ, t_k + τ]. It uses a 2 ms grid search over ±300 ms plus a
parabolic refinement, and needs no extrinsic.

## Data

All data is KITTI raw (Geiger et al., IJRR 2013, CC BY-NC-SA 3.0). None of it is in this repo;
the test fixtures are synthetic.

| Use | Drives | On disk |
|---|---|---|
| Loop closure, relocalization | `2011_09_30_drive_0027` (KITTI odometry sequence 07, a real loop: the car returns to its start after about 100 s) | 1.07 GB: every 2nd Velodyne scan (553 of 1106) + OXTS + calibration |
| Odometry, false-loop check, calibration detector | `2011_09_26` drives 0009, 0014, 0017, 0023, 0032, 0039, 0093 | already present locally, with every 2nd scan + `image_02`. Only the OXTS packets (≈0.2 MB per drive) were added |

| IMU at 100 Hz | the same six drives (0027, 0009, 0014, 0023, 0032, 0039) | only the OXTS members of the `*_extract` archives (≈35 MB transferred, 15 MB on disk, written as one text file per drive) |

`scripts/fetch_kitti_raw.py` reads the zip central directory through HTTP range requests. It
extracts only the members it needs (OXTS, and even-numbered scans), so no zip is ever stored. For
drive 0027 the server archive is 4.4 GB, and about 1.6 GB was transferred.

All drives are processed at 5 Hz (every 2nd scan). The sweep period used for deskewing is still
0.1 s.

**IMU rates.** The OXTS unit (OXTS RT3003 GPS/IMU) in the `*_sync` archives is re-sampled to the
10 Hz Velodyne frames. That is too slow for IMU preintegration: the zero-order hold of a 10 Hz
signal alone costs metres over a few seconds (see the `LowRateSamplingIsWhatLimitsAccuracy`
test). The 100 Hz packets exist only in the `*_extract` archives (~4 GB+ each), so the fetcher
pulls just their `oxts/` members by HTTP range requests. Both rates are compared below.

**IMU vs ground truth.** The IMU samples and the ground-truth poses come from the **same OXTS
unit**: the reference is that unit's GPS-aided INS solution. IMU-aided results are therefore not
independent of the reference. They are shown to compare variants, not as an independent accuracy
claim.

**Ground truth.** The OXTS GPS/IMU poses are converted as in the KITTI devkit (Mercator
projection, roll/pitch/yaw). They are then moved into the **LiDAR frame** with
`calib_imu_to_velo.txt`:

    T_w_velo,i = T_w_imu,i · T_velo_imu⁻¹,  expressed relative to the first scan

It is a GPS/INS reference, not survey-grade, so errors at the 0.1–0.3 m level are within its
noise. `scripts/evaluate.py` checks each reference for impossible motion, either a jump of more
than 8 m between scans or more than 30 m of altitude change:

- **0093 fails this check.** Its OXTS altitude falls by about 150 m and its position jumps 14.6 m
  between two consecutive scans, so its numbers are shown but excluded from the averages.
- **0017 is a stationary scene** (0.16 m of motion), so it has no drift value.

## Results

Timing setup for every number: a laptop under WSL2, 4 OpenMP threads, Release build. All runs are
offline.

### Odometry vs odometry + loop closure (drive 0027, real loop, 694 m)

ATE uses evo's SE(3) Umeyama alignment. RPE averages all sub-trajectories of 50 m. The end-point
error is unaligned: both trajectories start at the identity.

<!-- BEGIN loop_closure_0027 -->
| config | trajectory | ATE RMSE [m] | ATE max [m] | RPE trans /50 m [m] | drift [%] | RPE rot /50 m [deg] | end-point error [m] | loops | loops consistent with GT |
|---|---|---|---|---|---|---|---|---|---|
| point-to-plane, scan-to-map | odometry only | 0.33 | 0.56 | 0.36 | 0.72 | 0.38 | 0.34 | - | - |
| point-to-plane, scan-to-map | + loop closure | 0.36 | 0.70 | 0.37 | 0.74 | 0.37 | 0.08 | 8 | 8 |
| GICP, scan-to-map | odometry only | 0.38 | 0.65 | 0.37 | 0.74 | 0.43 | 0.60 | - | - |
| GICP, scan-to-map | + loop closure | 0.39 | 0.76 | 0.38 | 0.76 | 0.43 | 0.10 | 8 | 8 |
| point-to-plane, scan-to-map, no deskew | odometry only | 0.46 | 0.76 | 0.46 | 0.92 | 0.40 | 0.84 | - | - |
| point-to-plane, scan-to-map, no deskew | + loop closure | 0.44 | 0.93 | 0.47 | 0.94 | 0.38 | 0.06 | 8 | 8 |
| point-to-plane, scan-to-scan (ablation) | odometry only | 4.31 | 11.55 | 0.71 | 1.43 | 1.08 | 12.95 | - | - |
| point-to-plane, scan-to-scan (ablation) | + loop closure | 1.16 | 2.09 | 0.65 | 1.29 | 0.87 | 0.19 | 15 | 15 |
<!-- END loop_closure_0027 -->

Reading the table:

- **Loop detection.** Every accepted loop (8 for scan-to-map, 15 for scan-to-scan) agrees with
  OXTS within 1 m / 3°. `results/odometry/*/loops.csv` lists each loop with its error against OXTS.
- **Scan-to-map odometry.** It already drifts only 0.34 m over the whole loop (unaligned end
  point). Loop closure brings the end point to 0.08 m, but aligned ATE does not improve (0.33 m →
  0.36 m). The loop edges disagree with OXTS by 0.06–0.36 m (`rel_err_trans_m` in
  `results/odometry/0027_p2pl/loops.csv`), which is the same size as the remaining error. At this
  level the reference itself is the limit; this data cannot say which of the two is right.
- **Scan-to-scan ablation.** With the local map removed, odometry drifts 12.95 m. Here loop closure
  cuts ATE from 4.31 m to 1.16 m and the end-point error to 0.19 m.
- **Deskewing.** Turning it off raises odometry ATE from 0.33 m to 0.46 m.

![error over time](results/plots/error_over_time_0027.png)

### Odometry on seven 2011_09_26 drives (no revisits)

<!-- BEGIN odometry_0926 -->
| drive | method | scans | GT path [m] | OXTS check | ATE RMSE [m] | drift /50 m [%] | RPE rot /50 m [deg] | loops accepted | odometry ms/scan |
|---|---|---|---|---|---|---|---|---|---|
| 2011_09_26_drive_0009 | point_to_plane | 222 | 332.88 | ok | 0.61 | 1.25 | 0.33 | 0 | 56.87 |
| 2011_09_26_drive_0009 | gicp | 222 | 332.88 | ok | 0.63 | 1.27 | 0.39 | 0 | 64.61 |
| 2011_09_26_drive_0014 | point_to_plane | 157 | 400.43 | ok | 0.51 | 0.46 | 0.25 | 0 | 74.08 |
| 2011_09_26_drive_0014 | gicp | 157 | 400.43 | ok | 0.57 | 0.47 | 0.29 | 0 | 97.67 |
| 2011_09_26_drive_0017 | point_to_plane | 57 | 0.16 | ok | 0.02 | n/a | n/a | 0 | 21.83 |
| 2011_09_26_drive_0017 | gicp | 57 | 0.16 | ok | 0.02 | n/a | n/a | 0 | 25.64 |
| 2011_09_26_drive_0023 | point_to_plane | 237 | 413.49 | ok | 0.76 | 1.62 | 0.33 | 0 | 59.47 |
| 2011_09_26_drive_0023 | gicp | 237 | 413.49 | ok | 0.84 | 1.61 | 0.39 | 0 | 65.16 |
| 2011_09_26_drive_0032 | point_to_plane | 195 | 577.04 | ok | 0.86 | 1.30 | 0.25 | 0 | 109.75 |
| 2011_09_26_drive_0032 | gicp | 195 | 577.04 | ok | 3.00 | 2.25 | 0.28 | 0 | 156.42 |
| 2011_09_26_drive_0039 | point_to_plane | 198 | 297.75 | ok | 0.41 | 0.87 | 0.41 | 0 | 31.07 |
| 2011_09_26_drive_0039 | gicp | 198 | 297.75 | ok | 0.46 | 0.89 | 0.49 | 0 | 31.98 |
| 2011_09_26_drive_0093 | point_to_plane | 217 | 595.16 | INVALID | 52.67 | 174.80 | 2.03 | 0 | 28.53 |
| 2011_09_26_drive_0093 | gicp | 217 | 595.16 | INVALID | 52.67 | 174.52 | 2.06 | 0 | 26.18 |
<!-- END odometry_0926 -->

Averages over the drives with a valid OXTS reference and more than 50 m of motion. False loops are
counted over all 7 drives, none of which revisits a place:

<!-- BEGIN odometry_0926_aggregate -->
| method | scored drives | scored path [m] | mean ATE RMSE [m] | mean drift /50 m [%] | false loops (all 7 drives) | mean odometry ms/scan (all 7) |
|---|---|---|---|---|---|---|
| point_to_plane | 5 | 2021.59 | 0.63 | 1.10 | 0 | 54.51 |
| gicp | 5 | 2021.59 | 1.10 | 1.30 | 0 | 66.81 |
<!-- END odometry_0926_aggregate -->

- **Point-to-plane vs GICP.** Point-to-plane is the better default here. GICP is close on four
  scored drives but drifts on the highway drive 0032 (ATE 3.00 m vs 0.86 m), and it costs more
  per scan.
- **Runtime.** Per-scan odometry time is highest on 0032, which is fast and open, at 110 ms/scan
  for point-to-plane.
- **Runtime on 0027** (point-to-plane, from `results/odometry/0027_p2pl/metrics.json`):
  - odometry: 36.5 ms/scan mean, 68.1 ms p95;
  - loop detection and verification: 7.9 s in total for 262 keyframes;
  - the 8 pose-graph optimisations: 52 ms in total;
  - the whole 553-scan drive: 28.8 s wall time.

### Relocalization in a prebuilt map (no initial pose)

**Map.** Built from the first 500 scans of drive 0027 (250 keyframes, odometry poses). Saved
with `lml_slam --save-map`.

**Query sets:**

- **heldout:** scans of the mapped stretch that were not keyframes, so they are not in the map.
- **revisit:** scans from the end of the drive, at least 60 s after the nearest map keyframe and
  within 10 m of it. This is the car coming back.
- **negative:** every 5th scan of the seven 2011_09_26 drives, which are different streets on a
  different day. These must be rejected.

**Success** means accepted and within 0.5 m / 2° of the OXTS-implied pose. That pose is computed
through the nearest map keyframe, so map drift is not counted. The median errors in the table are
taken over the successful queries only. Held-out scans sit between map keyframes about 2 m apart
(every one is within 2 m of a keyframe, see the distance table), so they are the easy case; the
revisit set is the harder test.

<!-- BEGIN relocalization -->
| query set | queries | accepted | success | success rate | wrong accepts | median err [m] | median err [deg] | median ms/query |
|---|---|---|---|---|---|---|---|---|
| heldout | 249 | 249 | 249 | 1.00 | 0 | 0.10 | 0.10 | 455.46 |
| revisit | 41 | 13 | 13 | 0.32 | 0 | 0.13 | 0.15 | 374.96 |
| negative | 260 | 0 | 0 | 0.00 | 0 | n/a | n/a | 715.79 |

| GT distance to nearest map keyframe | queries | success | success rate | wrong accepts |
|---|---|---|---|---|
| 0-1 m | 106 | 106 | 1.00 | 0 |
| 1-2 m | 153 | 152 | 0.99 | 0 |
| 2-4 m | 8 | 4 | 0.50 | 0 |
| 4-10 m | 23 | 0 | 0.00 | 0 |
<!-- END relocalization -->

There were no wrong accepts in any set. Revisits from within 2 m of the mapped path work, but
Scan Context plus ICP fails at 4–10 m lateral offsets: those queries are rejected, not
mis-localized.

### LiDAR–camera extrinsic mis-alignment detection

**Setup.** Windows of 20 consecutive frames (scan + `image_02`), with a 30-frame stride, cover the
seven 2011_09_26 drives. Each window gets two random-axis perturbations per level, applied to the
KITTI `T_cam_velo`, plus one unperturbed control.

**Threshold.** Chosen on drives 0009 and 0014 only. The other five drives are the test set below.

**Columns:**

- *flagged* is the detection rate, or for `none` the false-alarm rate.
- *median rotation error after refinement* is ‖Log(T_refined · T_KITTI⁻¹)‖, so for `none` it
  shows how far the score's optimum lies from the KITTI extrinsic.

<!-- BEGIN calibration -->
Threshold F < 0.620 (5th percentile of F on unperturbed tuning windows); 29 test windows.

| perturbation | size | trials | flagged (detection / false-alarm rate) | median F | median rotation error after refinement [deg] | share < 0.5 deg | refinement hit 3 deg bound |
|---|---|---|---|---|---|---|---|
| none | 0 | 29 | 0.03 | 0.96 | 0.18 | 0.76 | 0.07 |
| rotation | 0.5 deg | 58 | 0.45 | 0.64 | 0.35 | 0.64 | 0.10 |
| rotation | 1 deg | 58 | 0.66 | 0.57 | 0.79 | 0.31 | 0.09 |
| rotation | 2 deg | 58 | 0.83 | 0.52 | 1.73 | 0.14 | 0.10 |
| translation | 5 cm | 58 | 0.07 | 0.89 | 0.34 | 0.62 | 0.09 |
| translation | 10 cm | 58 | 0.16 | 0.83 | 0.43 | 0.55 | 0.09 |
| translation | 20 cm | 58 | 0.43 | 0.64 | 0.61 | 0.29 | 0.09 |
<!-- END calibration -->

- **Detection.** With a 3% false-alarm rate on unperturbed test windows, the F statistic flags
  83% of 2° rotation errors, 66% of 1° errors and 45% of 0.5° errors. Translation errors are much
  harder: 7% at 5 cm, 16% at 10 cm and 43% at 20 cm.
- **Estimation.** Starting from the KITTI extrinsic, the refined rotation stays within a median
  0.18°. After injected 0.5° and 1° errors, the median remaining error is 0.35° and 0.79°. For 2°
  errors the fine search often stops early (median 1.73°).
- **Coarse stage.** An extra wide-edge-map stage was tried and rejected on the tuning drives only
  (`results/calibration/tuning_ablation/summary.json`). On unperturbed windows it moved the
  estimate a median 2.87° away from the KITTI extrinsic, against 0.14° without it. It is kept
  behind `--coarse-stage`.
- **Runtime.** The median trial (F over 728 neighbours plus refinement, 20 frames) takes 224 ms.

![calibration](results/plots/calibration_detection.png)

### LiDAR-inertial smoothing (IMU factors) vs LiDAR odometry

The same odometry trajectories as above are used (drives with valid OXTS and 100 Hz packets),
evaluated with evo. "Graph, LiDAR factors only" is the same factor graph without IMU factors. It
reproduces the odometry exactly, so any difference comes from the IMU factors. "IMU only" is dead
reckoning with my preintegrator, starting from the LiDAR velocity.

<!-- BEGIN imu_lio -->
| drive | LiDAR odometry | variant | ATE RMSE [m] | RPE 50 m [m] | RPE 50 m [deg] | end-point error [m] |
|---|---|---|---|---|---|---|
| 2011_09_30_drive_0027 | p2pl scan-to-map | LiDAR odometry | 0.333 | 0.362 | 0.381 | 0.336 |
| 2011_09_30_drive_0027 | p2pl scan-to-map | graph, LiDAR factors only | 0.333 | 0.362 | 0.381 | 0.336 |
| 2011_09_30_drive_0027 | p2pl scan-to-map | + IMU factors, 10 Hz sync OXTS | 0.691 | 0.711 | 0.980 | 1.286 |
| 2011_09_30_drive_0027 | p2pl scan-to-map | + IMU factors, 100 Hz OXTS | 0.445 | 0.331 | 0.177 | 1.211 |
| 2011_09_30_drive_0027 | p2pl scan-to-map | IMU only (100 Hz) | 34.918 | 8.621 | 0.128 | 125.257 |
| 2011_09_30_drive_0027 | p2pl scan-to-scan (ablation) | LiDAR odometry | 4.314 | 0.713 | 1.083 | 12.949 |
| 2011_09_30_drive_0027 | p2pl scan-to-scan (ablation) | graph, LiDAR factors only | 4.314 | 0.713 | 1.083 | 12.949 |
| 2011_09_30_drive_0027 | p2pl scan-to-scan (ablation) | + IMU factors, 10 Hz sync OXTS | 1.931 | 0.962 | 1.079 | 6.840 |
| 2011_09_30_drive_0027 | p2pl scan-to-scan (ablation) | + IMU factors, 100 Hz OXTS | 2.054 | 0.721 | 0.370 | 7.311 |
| 2011_09_30_drive_0027 | p2pl scan-to-scan (ablation) | IMU only (100 Hz) | 34.663 | 8.568 | 0.126 | 124.458 |
| 2011_09_26_drive_0009 | p2pl scan-to-map | LiDAR odometry | 0.611 | 0.626 | 0.328 | 4.294 |
| 2011_09_26_drive_0009 | p2pl scan-to-map | graph, LiDAR factors only | 0.611 | 0.626 | 0.328 | 4.294 |
| 2011_09_26_drive_0009 | p2pl scan-to-map | + IMU factors, 10 Hz sync OXTS | 0.479 | 0.809 | 0.620 | 4.111 |
| 2011_09_26_drive_0009 | p2pl scan-to-map | + IMU factors, 100 Hz OXTS | 0.525 | 0.651 | 0.215 | 4.053 |
| 2011_09_26_drive_0009 | p2pl scan-to-map | IMU only (100 Hz) | 6.194 | 3.361 | 0.296 | 20.732 |
| 2011_09_26_drive_0014 | p2pl scan-to-map | LiDAR odometry | 0.512 | 0.231 | 0.253 | 6.415 |
| 2011_09_26_drive_0014 | p2pl scan-to-map | graph, LiDAR factors only | 0.512 | 0.231 | 0.253 | 6.415 |
| 2011_09_26_drive_0014 | p2pl scan-to-map | + IMU factors, 10 Hz sync OXTS | 0.293 | 0.417 | 0.513 | 1.101 |
| 2011_09_26_drive_0014 | p2pl scan-to-map | + IMU factors, 100 Hz OXTS | 0.212 | 0.228 | 0.111 | 0.474 |
| 2011_09_26_drive_0014 | p2pl scan-to-map | IMU only (100 Hz) | 1.606 | 1.152 | 0.120 | 9.013 |
| 2011_09_26_drive_0023 | p2pl scan-to-map | LiDAR odometry | 0.757 | 0.812 | 0.333 | 5.820 |
| 2011_09_26_drive_0023 | p2pl scan-to-map | graph, LiDAR factors only | 0.757 | 0.812 | 0.333 | 5.820 |
| 2011_09_26_drive_0023 | p2pl scan-to-map | + IMU factors, 10 Hz sync OXTS | 0.438 | 0.831 | 0.405 | 6.359 |
| 2011_09_26_drive_0023 | p2pl scan-to-map | + IMU factors, 100 Hz OXTS | 0.548 | 0.825 | 0.202 | 3.719 |
| 2011_09_26_drive_0023 | p2pl scan-to-map | IMU only (100 Hz) | 2.723 | 1.761 | 0.208 | 9.829 |
| 2011_09_26_drive_0032 | p2pl scan-to-map | LiDAR odometry | 0.862 | 0.652 | 0.254 | 18.415 |
| 2011_09_26_drive_0032 | p2pl scan-to-map | graph, LiDAR factors only | 0.862 | 0.652 | 0.254 | 18.415 |
| 2011_09_26_drive_0032 | p2pl scan-to-map | + IMU factors, 10 Hz sync OXTS | 1.179 | 0.757 | 0.679 | 49.001 |
| 2011_09_26_drive_0032 | p2pl scan-to-map | + IMU factors, 100 Hz OXTS | 1.127 | 0.752 | 0.533 | 48.588 |
| 2011_09_26_drive_0032 | p2pl scan-to-map | IMU only (100 Hz) | 126.210 | 166.123 | 0.089 | 438.838 |
| 2011_09_26_drive_0039 | p2pl scan-to-map | LiDAR odometry | 0.405 | 0.434 | 0.411 | 6.092 |
| 2011_09_26_drive_0039 | p2pl scan-to-map | graph, LiDAR factors only | 0.405 | 0.434 | 0.411 | 6.092 |
| 2011_09_26_drive_0039 | p2pl scan-to-map | + IMU factors, 10 Hz sync OXTS | 0.377 | 0.608 | 0.778 | 7.597 |
| 2011_09_26_drive_0039 | p2pl scan-to-map | + IMU factors, 100 Hz OXTS | 0.238 | 0.435 | 0.194 | 4.519 |
| 2011_09_26_drive_0039 | p2pl scan-to-map | IMU only (100 Hz) | 3.783 | 3.169 | 0.148 | 19.840 |
<!-- END imu_lio -->

![lio](results/plots/lio_0027.png)

- **Rotation drift.** With 100 Hz IMU factors, the 50 m rotational RPE drops on every drive
  except 0032. On 0027 it goes from 0.381° to 0.177°.
- **Translation and ATE.** The effect is mixed:
  - ATE improves on 0009, 0014, 0023 and 0039;
  - it gets worse on 0027 (0.33 → 0.45 m) and 0032.
- **Weak odometry.** In the scan-to-scan ablation the IMU factors halve the ATE (4.31 → 2.05 m).
- **10 Hz vs 100 Hz.** The 10 Hz sync OXTS gives consistently worse rotation RPE than 100 Hz.
  The comparison is not only about rate: the 100 Hz runs shift the IMU by their estimated time
  offset (63–73 ms), while the 10 Hz runs use the sync timestamps as they are (offset 0).
- **Drive 0032.** IMU-only dead reckoning reaches 126 m ATE there, against 1.6–6.2 m on the other
  2011_09_26 drives. Its accelerometer data fits the INS trajectory much worse, and the IMU
  factors make that drive worse.
- **Tuning.** The noise parameters were not tuned per drive.

### LiDAR–IMU extrinsic (hand-eye) vs `calib_imu_to_velo`

Motion pairs are windows of 10 processed scans (about 2 s at 5 Hz), one starting at every scan,
kept if the LiDAR rotation over the window exceeds 2°. The roll, pitch and yaw errors are the components of
log(R_KITTIᵀ R_est) in the IMU frame. Injected perturbations: the IMU data is rotated by a known
random rotation of 1°, 2° or 5° (10 trials each), and the error is measured against the
perturbed truth.

<!-- BEGIN imu_handeye -->
| drive | pairs | rot. error vs calib_imu_to_velo [deg] | roll err [deg] | pitch err [deg] | yaw err [deg] | sv2/sv1 (rotation excitation) | injected 1 deg: max error [deg] | injected 5 deg: max error [deg] | translation weak axis |z| |
|---|---|---|---|---|---|---|---|---|---|
| 2011_09_30_drive_0027 | 315 | 0.388 | -0.006 | 0.045 | -0.386 | 0.001 | 0.389 | 0.389 | 1.000 |
| 2011_09_26_drive_0009 | 92 | 0.555 | -0.027 | -0.027 | -0.554 | 0.001 | 0.555 | 0.555 | 1.000 |
| 2011_09_26_drive_0014 | 30 | 2.248 | 0.088 | 0.048 | 2.246 | 0.001 | 2.248 | 2.248 | 1.000 |
| 2011_09_26_drive_0023 | 78 | 0.883 | -0.366 | -0.126 | -0.793 | 0.022 | 0.882 | 0.882 | 1.000 |
| 2011_09_26_drive_0032 | 44 | 2.588 | -2.553 | 0.424 | -0.052 | 0.082 | 2.588 | 2.588 | 0.974 |
| 2011_09_26_drive_0039 | 74 | 1.872 | 0.019 | -0.254 | -1.855 | 0.017 | 1.872 | 1.872 | 1.000 |
<!-- END imu_handeye -->

- **Well-observed axes.** On 0027 (315 windows) the extrinsic's roll and pitch agree with KITTI's
  calibration within 0.05°.
- **Yaw.** The error sits almost entirely in yaw (−0.39°). That is the rotation about the
  vertical axis, which yaw-dominated driving barely excites: the second singular value is about
  0.001 of the first.
- **Short drives.** The 2011_09_26 drives (30–92 windows, mostly straight) give 0.56–2.59° errors.
  On 0032 the error is mainly in roll (−2.55°).
- **Injected perturbations.** They are recovered with exactly the unperturbed error, because the
  closed-form solver is equivariant: conjugating B by a rotation D rotates the solution by D. The
  injection tests the implementation, not the data.
- **Translation.** In every drive the weakest translation direction is the vertical (|z| ≥ 0.97).
  Lever-arm z is not observable from planar driving, so it is left at zero, not estimated. Full
  numbers are in `results/imu/*/handeye.csv` and `handeye.json`.

### LiDAR–IMU time offset

τ is the shift with IMU time = LiDAR (Velodyne `timestamps.txt`) time + τ. Injected offsets of
−97, −53, −21, +23, +47 and +99 ms are applied to the LiDAR stamps, and the recovery error is
measured against the unperturbed estimate.

<!-- BEGIN imu_time_offset -->
| drive | scans | offset, 100 Hz OXTS [ms] | offset, 10 Hz OXTS [ms] | cost reduction vs 0 ms (100 Hz) | injected +-21..99 ms: max error, 100 Hz [ms] | injected: max error, 10 Hz [ms] |
|---|---|---|---|---|---|---|
| 2011_09_30_drive_0027 | 553 | 68.94 | 116.00 | 0.64 | 0.00 | 0.00 |
| 2011_09_26_drive_0009 | 222 | 66.15 | 110.61 | 0.72 | 0.94 | 0.01 |
| 2011_09_26_drive_0014 | 157 | 63.27 | 110.12 | 0.90 | 0.02 | 0.06 |
| 2011_09_26_drive_0023 | 237 | 72.18 | 114.26 | 0.87 | 0.03 | 0.13 |
| 2011_09_26_drive_0032 | 195 | 73.03 | 116.70 | 0.83 | 0.06 | 0.24 |
| 2011_09_26_drive_0039 | 198 | 64.00 | 118.34 | 0.30 | 0.03 | 0.08 |
<!-- END imu_time_offset -->

- **100 Hz.** The six drives agree on 63–73 ms. Injected offsets are recovered within 1 ms.
- **10 Hz.** The sync OXTS gives 110–118 ms, 42–54 ms more. That matches the half-period lag
  of a zero-order hold (50 ms at 10 Hz minus 5 ms at 100 Hz): the hold treats each rate sample as
  constant over the *following* interval. This is a property of the estimator's signal model, not
  a second clock offset. The same hold adds about 5 ms to the 100 Hz values themselves.
- **What the 65–70 ms means.** It is the offset between the Velodyne timestamps and the OXTS
  clock *as seen by this odometry's pose convention*: a scan pose is taken at the deskew
  reference time. It is not a measured trigger offset.
- **LIO input.** The LIO runs use the per-drive 100 Hz estimate.

## Tightly coupled LiDAR-inertial odometry

The LiDAR-inertial smoothing above is loosely coupled: it fuses finished LiDAR odometry poses with
the IMU. This section adds a second, tightly coupled estimator (`TightLio`, `apps/lml_tlio.cpp`),
compares it with the LiDAR-only and loosely coupled pipelines on the same drives, and stresses all
of them with low scan rates and LiDAR outages. Everything is offline processing of the public
KITTI raw recordings.

### What "tightly coupled" means here

State per scan k: pose X_k = T_nav_imu, velocity V_k, accelerometer and gyro bias B_k, in an iSAM2
smoother over the whole drive.

```
IMU 100 Hz ──► preintegrate (t_k-1+τ, t_k+τ] ──► CombinedImuFactor(X,V,B at k-1 → X,V,B at k)
                                │                                  │
                         predict X_k, V_k                          ▼
                                │                  ┌──────── iSAM2 (joint) ◄──┐
raw scan k ─► IMU deskew from current (X_k, V_k, B_k) ─► point-to-plane       │
              association at X_k ─► PointToPlaneFactor(X_k): all residuals ───┘
                                │   repeat (≤ 6 rounds) until the pose stops moving
                                ▼
                        keyframe? ─► insert deskewed scan into the voxel map
```

- **In the same graph.** Every point-to-plane residual of a scan,
  e_i = √w_i / σ · n_iᵀ (X_k · T_imu_velo · p_i − q_i), is one row of a `PointToPlaneFactor` on
  X_k. The analytic Jacobian (GTSAM right perturbation) is n_iᵀ R [−[s_i]× I] with
  s_i = T_imu_velo p_i, tested against numerical derivatives. The factor is optimised jointly with
  the `CombinedImuFactor`s, so velocity and both biases are estimated from the LiDAR geometry
  through the IMU factors, and the IMU constrains the LiDAR solution.
- **Iterated association.** Correspondences and Huber weights are fixed within one iSAM2 update.
  Between rounds the scan is re-deskewed and re-associated at the new estimate, and the scan's
  LiDAR factor is replaced (`removeFactorIndices`). This is an ICP-style outer loop inside the
  smoother, similar in purpose to the iterated update of FAST-LIO's IEKF. It is not an IEKF, and
  no comparison with FAST-LIO or LIO-SAM was run.
- **IMU deskewing.** Each point gets its sweep time from its azimuth. It is moved with the IMU pose
  propagated (forwards and, with the exact inverse steps, backwards) from the current estimate of
  X_k, V_k and B_k, through the LiDAR–IMU extrinsic. The sweep is cut into 101 bins of 1 ms.
- **Initialisation.** The first 8 scans also run through the LiDAR-only odometry. With those poses
  mapped into the IMU frame, the preintegration equations are linear in the velocities and the
  gravity vector; g is solved, constrained to |g| = 9.81 and refined on the sphere. The resulting
  roll/pitch are compared with the OXTS INS attitude for validation only
  (`results/tight_lio/init_bias.md`): roll agrees within 0.93° and pitch within 2.93° on the six
  drives, and the unconstrained |g| lies between 9.68 and 9.88 m/s².
- **What is not tight:** old scans keep the correspondences they converged with (smoothing moves
  their poses but does not re-associate them); the local map is built from poses at insertion
  time; the extrinsic and the time offset τ are the offline values from the sections above, not
  states; the causal output of scan k is the estimate right after scan k.

### Noise parameters (tuned on one drive, evaluated on five others)

1. **Allan deviation** on the only stationary recording, drive 0017 (12.4 s at 100 Hz, car at rest,
   `results/tight_lio/noise/allan_0017.json`). The −1/2-slope fit gives floors of
   3.1·10⁻³ m/s²/√Hz and 9.9·10⁻⁵ rad/s/√Hz. The curves are not clean white noise: there is a
   vibration bump near τ ≈ 0.15 s and the free log-log slopes are between −0.31 and +0.20. Twelve
   seconds cannot show a bias random walk, so the bias random walks keep their earlier values.

   ![allan](results/plots/tight_lio_allan_0017.png)

2. **Grid on the train drive 0009 only:** IMU noise = floor × {1, 3, 10, 30, 100}, point sigma
   {0.05, 0.1, 0.2, 0.5, 1, 2} m. The objective is the mean causal ATE over three versions of 0009
   (nominal, every 4th scan, outages). The selected setting is floor × 1 with σ = 0.5 m, at
   a mean ATE of 0.557 m, against 0.62–0.63 m for every setting with σ = 0.05 m
   (`results/tight_lio/tuning.md`).
3. **Held-out evaluation** on 0027, 0014, 0023, 0032 and 0039.

**The train-tuned setting does not generalise.** On the held-out drives it is worse than LiDAR-only
odometry at the nominal rate (mean ATE 2.26 m against 0.57 m). The planned ablation with the
untuned P17 values (acc 0.05 m/s²/√Hz, gyro 0.005 rad/s/√Hz, σ = 0.05 m) did much better on all
five held-out drives. It was then also run on the stress configurations. Below it is labelled
**post-hoc**: it was not selected by the protocol, and choosing it after seeing held-out results
would be tuning on the test drives. Both are reported. The P17 values themselves were hand-set
during the earlier P17 work on these same drives (including 0027), so they are not independent of
the held-out set either. The time offset τ of each drive is estimated from that drive's own LiDAR
and gyro data (no ground truth), as in the sections above.

### Comparison and stress tests

All variants run on the same scans. "Time-aware CV" is the P17 odometry with the
constant-velocity prediction scaled by the actual scan gap and a coarse-to-fine first registration
(`--cv-dt`; off by default, so the published numbers above do not change). The loosely coupled rows
are the P17 smoother run over each LiDAR-only trajectory. The tightly coupled rows are causal unless
marked. Stress configurations keep the first 2 s at 5 Hz for every method, so all start from the same
data and the LIO initialises there:

- **sub2:** every 4th original scan (2.5 Hz);
- **sub4:** every 8th original scan (1.25 Hz);
- **drop:** 5 Hz with LiDAR outages of 1 s and 2 s alternating every 10 s.

Mean over the five held-out drives (`results/tight_lio/aggregate.md`; per drive in
`results/tight_lio/table_*.md`):

<!-- BEGIN tight_lio/aggregate -->
Held-out drives: 2011_09_30_drive_0027, 2011_09_26_drive_0014, 2011_09_26_drive_0023, 2011_09_26_drive_0032, 2011_09_26_drive_0039.

| config | method | mean ATE [m] | median ATE [m] | max ATE [m] | mean drift /50 m [%] | mean RPE rot /50 m [deg] |
|---|---|---|---|---|---|---|
| nominal | LiDAR-only odometry (P17) | 0.574 | 0.512 | 0.862 | 0.996 | 0.326 |
| nominal | LiDAR-only, time-aware CV | 0.560 | 0.513 | 0.785 | 0.986 | 0.327 |
| nominal | loosely coupled (P17 smoother) over P17 LO | 0.514 | 0.445 | 1.127 | 1.028 | 0.244 |
| nominal | loosely coupled over time-aware LO | 0.430 | 0.439 | 0.711 | 0.948 | 0.152 |
| nominal | tightly coupled (train-tuned), causal | 2.263 | 2.187 | 3.689 | 1.931 | 0.331 |
| nominal | tightly coupled (train-tuned), smoothed | 2.252 | 2.168 | 3.698 | 1.910 | 0.331 |
| nominal | tightly coupled, P17 noise (post-hoc), causal | 0.554 | 0.517 | 0.778 | 0.982 | 0.309 |
| nominal | tightly coupled, P17 noise (post-hoc), smoothed | 0.554 | 0.517 | 0.778 | 0.982 | 0.309 |
| sub2 | LiDAR-only odometry (P17) | 0.681 | 0.576 | 1.386 | 1.111 | 0.314 |
| sub2 | LiDAR-only, time-aware CV | 0.555 | 0.575 | 0.776 | 0.994 | 0.315 |
| sub2 | loosely coupled (P17 smoother) over P17 LO | 0.667 | 0.489 | 1.826 | 1.183 | 0.283 |
| sub2 | loosely coupled over time-aware LO | 0.438 | 0.459 | 0.705 | 0.975 | 0.175 |
| sub2 | tightly coupled (train-tuned), causal | 1.909 | 2.299 | 2.878 | 1.809 | 0.307 |
| sub2 | tightly coupled (train-tuned), smoothed | 1.891 | 2.305 | 2.852 | 1.783 | 0.307 |
| sub2 | tightly coupled, P17 noise (post-hoc), causal | 0.565 | 0.576 | 0.776 | 0.985 | 0.302 |
| sub2 | tightly coupled, P17 noise (post-hoc), smoothed | 0.565 | 0.576 | 0.776 | 0.985 | 0.302 |
| sub4 | LiDAR-only odometry (P17) | 55.930 | 69.331 | 115.414 | 94.983 | 36.093 |
| sub4 | LiDAR-only, time-aware CV | 24.744 | 3.895 | 59.754 | 21.684 | 19.732 |
| sub4 | loosely coupled (P17 smoother) over P17 LO | 56.121 | 71.806 | 112.541 | 92.380 | 32.026 |
| sub4 | loosely coupled over time-aware LO | 25.800 | 4.359 | 65.742 | 18.330 | 15.177 |
| sub4 | tightly coupled (train-tuned), causal | 1.027 | 1.175 | 1.284 | 1.291 | 0.293 |
| sub4 | tightly coupled (train-tuned), smoothed | 1.010 | 1.168 | 1.257 | 1.276 | 0.294 |
| sub4 | tightly coupled, P17 noise (post-hoc), causal | 0.547 | 0.593 | 0.787 | 1.016 | 0.295 |
| sub4 | tightly coupled, P17 noise (post-hoc), smoothed | 0.547 | 0.593 | 0.787 | 1.016 | 0.295 |
| drop | LiDAR-only odometry (P17) | 23.722 | 19.250 | 43.405 | 19.735 | 3.555 |
| drop | LiDAR-only, time-aware CV | 5.790 | 0.722 | 26.592 | 2.822 | 2.066 |
| drop | loosely coupled (P17 smoother) over P17 LO | 39.589 | 40.428 | 49.499 | 44.301 | 9.779 |
| drop | loosely coupled over time-aware LO | 4.490 | 0.505 | 20.141 | 2.519 | 1.619 |
| drop | tightly coupled (train-tuned), causal | 1.725 | 1.778 | 2.941 | 1.702 | 0.317 |
| drop | tightly coupled (train-tuned), smoothed | 1.713 | 1.762 | 2.920 | 1.686 | 0.314 |
| drop | tightly coupled, P17 noise (post-hoc), causal | 0.550 | 0.523 | 0.764 | 0.982 | 0.309 |
| drop | tightly coupled, P17 noise (post-hoc), smoothed | 0.550 | 0.523 | 0.764 | 0.982 | 0.309 |

- nominal: lower ATE than every baseline on 0/5 held-out drives (train-tuned), 1/5 (P17 noise, post-hoc)
- sub2: lower ATE than every baseline on 0/5 held-out drives (train-tuned), 0/5 (P17 noise, post-hoc)
- sub4: lower ATE than every baseline on 3/5 held-out drives (train-tuned), 3/5 (P17 noise, post-hoc)
- drop: lower ATE than every baseline on 1/5 held-out drives (train-tuned), 1/5 (P17 noise, post-hoc)
<!-- END tight_lio/aggregate -->

Drive 0027 (loop, 694 m), from `results/tight_lio/table_*.md`:

| config | method | ATE RMSE [m] | drift /50 m [%] | RPE rot /50 m [deg] | end-point error [m] |
|---|---|---|---|---|---|
| nominal | LiDAR-only odometry (P17) | 0.333 | 0.724 | 0.381 | 0.336 |
| nominal | loosely coupled (P17 smoother) | 0.445 | 0.662 | 0.177 | 1.211 |
| nominal | tightly coupled, train-tuned | 3.689 | 1.952 | 0.400 | 9.367 |
| nominal | tightly coupled, P17 noise (post-hoc) | 0.302 | 0.715 | 0.346 | 0.099 |
| sub4 | LiDAR-only, time-aware CV | 58.621 | 53.077 | 52.254 | 22.831 |
| sub4 | loosely coupled over time-aware LO | 65.742 | 41.867 | 38.039 | 42.184 |
| sub4 | tightly coupled, P17 noise (post-hoc) | 0.303 | 0.673 | 0.317 | 0.390 |
| drop | LiDAR-only, time-aware CV | 26.592 | 9.799 | 9.066 | 63.467 |
| drop | loosely coupled over time-aware LO | 20.141 | 8.164 | 7.255 | 43.576 |
| drop | tightly coupled, P17 noise (post-hoc) | 0.325 | 0.724 | 0.337 | 0.836 |

![tight lio ate](results/plots/tight_lio_ate.png)

![0027 with outages](results/plots/tight_lio_0027_drop.png)

Reading the results:

- **Where tight coupling helps.** At 1.25 Hz and with 1–2 s outages, the post-hoc P17-noise
  variant is the only method that stays at its nominal accuracy on every held-out drive (mean ATE
  0.55 m in both stress cases). The LiDAR-only odometry fails on several drives and so does the
  smoother built on it, because a scan-matcher that has diverged gives the smoother wrong relative
  poses. The IMU prediction gives the tight estimator an initial guess good enough for data
  association across a 0.8 s gap or a 2 s outage. The train-tuned setting has a mean ATE of
  1.03 m (1.25 Hz) and 1.73 m (outages), against 24.7–56.1 m and 4.5–39.6 m for the four
  baselines.
- **The outage means rest on one drive.** With outages, the gap between tight coupling and the
  best baselines comes from drive 0027 alone: it is the longest drive (11 outages, against 3–5 on
  the others), and both time-aware baselines fail there (20.1 m and 26.6 m). Without 0027, the mean
  ATE with outages is 0.58 m for the loosely coupled smoother over time-aware odometry, 0.59 m for
  time-aware LiDAR-only odometry, 0.61 m for the post-hoc tight variant and 1.64 m for the
  train-tuned one (`results/tight_lio/table_drop.md`).
- **Where it does not.** At 5 Hz and 2.5 Hz, the loosely coupled smoother over the time-aware
  odometry has the lowest mean ATE (0.43–0.44 m against 0.55–0.57 m for the post-hoc tight
  variant). Its rotational drift is also about half (0.15–0.18° against 0.30–0.31° per 50 m). Two
  reasons: that smoother is a batch optimisation over the full drive, and with σ = 0.05 m the tight
  estimator is dominated by the LiDAR term. Tight coupling has the lowest ATE on only 1 of 5
  held-out drives at nominal rate and 0 of 5 at 2.5 Hz.
- **Not a win everywhere under stress either.** With outages, the best baseline on each drive
  (time-aware LiDAR-only odometry or its smoother) beats tight coupling on four of the five
  held-out drives, for example 0014 with 0.226 m loosely coupled against 0.523 m. Their mean is
  dominated by the failure on 0027 (20–27 m). At 1.25 Hz, tight coupling has the lowest ATE on
  three of five held-out drives; the time-aware baselines fail on 0027 and 0014 (58–66 m) and
  degrade on 0039 (3.9–4.4 m), but are better on 0023 and 0032.
- **Smoothing vs causal.** The smoothed tight trajectories differ from the causal ones by at most
  0.03 m of ATE in any run. The LiDAR factors dominate the IMU at these weights, so later
  information barely revises earlier poses.
- **Tuning lesson.** One train drive was not enough to choose the IMU/LiDAR weighting. The setting
  it picked trusts the IMU far more than the held-out drives support.

Ablations (nominal, `results/tight_lio/ablation.md`): with the P17 noise values, IMU
deskewing and constant-velocity deskewing (from the estimator's own last two states) are within
0.005 m of ATE and 0.014° of rotational RPE of each other on every drive, and both beat no
deskewing on all five held-out drives (0027: 0.302 m with IMU deskew, 0.409 m without). At 5 Hz on
a car the motion over one sweep is close to constant velocity, so the IMU adds little to deskewing
here. On the train drive 0009, no deskewing is better (0.466 m against 0.611 m); this is not
explained. With the train-tuned noise the ranking is inconsistent across drives.

Runtime (`results/tight_lio/runtime.md`), offline on a laptop under WSL2: in sequential runs with 4 OpenMP threads at the nominal
rate, the tight estimator (P17 noise) takes 21–75 ms per scan on average (p95 39–134 ms) with
2.5–3.1 re-association rounds. These per-scan times exclude the one-off initialisation (LiDAR-only
odometry over the first 8 scans, whose estimates are all emitted after the 8th scan). The
LiDAR-only odometry measured in the same session took 49–193 ms per scan. The laptop was shared with other workloads during these runs (load average about 10–13
on 12 logical CPUs). All timings here are therefore higher than the idle-machine numbers above
(36.5 ms per scan for the same LiDAR-only odometry on 0027). Compare them with each other only.

**Caveat.** The IMU and the ground truth come from the same OXTS RT3003, and the reference is that
unit's GPS-aided INS solution. IMU-aided results are therefore not independent of the reference.
They rank variants; they are not an independent accuracy claim.

**Repeatability.** The LiDAR-only and loosely coupled runs are repeatable to the printed digits.
The tightly coupled runs are not bit-for-bit repeatable: GTSAM is built with TBB, and its parallel
elimination changes the floating-point order between runs. In an independent rerun on 0027 and 0014
(nominal and outages, both noise settings), tight ATE moved by up to 2.2 % from the committed
values (0027: train-tuned 3.689 → 3.749 m nominal and 2.061 → 2.016 m with outages; P17 noise
0.302 → 0.301–0.304 m and 0.325 → 0.317–0.318 m), and by under 0.5 % on 0014. Treat differences
of a few per cent between tight variants as noise.

## Reproduce

Dependencies on Ubuntu 24.04:

```bash
sudo apt-get install cmake g++ libeigen3-dev libgtsam-dev libgtest-dev libopencv-dev libtbb-dev \
  libboost-serialization-dev libboost-system-dev libboost-filesystem-dev libboost-thread-dev \
  libboost-timer-dev libboost-chrono-dev clang-format-18
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # evo, numpy, matplotlib, pytest, ruff
```

- **Sophus** (header-only) is fetched at tag 1.22.10 by CMake.
- **GTSAM:** Ubuntu's `libgtsam-dev` 4.2 ships a CMake config that points to a missing
  `libCppUnitLite.a`, so `src/CMakeLists.txt` links the library directly.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j4

# data (OXTS for the 2011_09_26 drives, drive 0027 with every 2nd scan, 2011_09_30 calibration)
for d in 0009 0014 0017 0023 0032 0039 0093; do
  python3 scripts/fetch_kitti_raw.py 2011_09_26_drive_$d --out ~/data/av/kitti_raw_e2 --include '*/oxts/*'
done
python3 scripts/fetch_kitti_raw.py 2011_09_30_drive_0027 --out ~/data/av/kitti_raw_e2 \
  --include '*/oxts/*' '*/velodyne_points/*' --stride 2
# 100 Hz OXTS: only the oxts/ members of the *_extract archives, one concatenated file per drive
for dd in 2011_09_30_drive_0027 2011_09_26_drive_0009 2011_09_26_drive_0014 2011_09_26_drive_0023 \
          2011_09_26_drive_0032 2011_09_26_drive_0039; do
  python3 scripts/fetch_kitti_raw.py $dd --archive extract --out ~/data/av/kitti_raw_e2/extract \
    --include '*/oxts/*' --concat ~/data/av/kitti_raw_e2/extract/${dd}_oxts100.txt
done
# (the 2011_09_26 scans, images and calibration come from the regular KITTI raw downloads)

scripts/run_experiments.sh          # runs everything, then scripts/evaluate.py writes results/
# tightly coupled LIO: Allan floor (needs the 100 Hz OXTS of 2011_09_26_drive_0017 in KITTI_EXTRA),
# tuning on 0009, evaluation on all drives and stress configs, timing, then results/tight_lio/
python3 scripts/fetch_kitti_raw.py 2011_09_26_drive_0017 --archive extract --out EXTRA_DIR \
  --include '*/oxts/*' --concat EXTRA_DIR/2011_09_26_drive_0017_oxts100.txt
KITTI_EXTRA=EXTRA_DIR scripts/run_tight_lio.sh
python3 scripts/update_readme_tables.py
```

Single runs:

```bash
build/apps/lml_slam --drive DRIVE_DIR --oxts DRIVE_DIR/oxts --calib-imu calib_imu_to_velo.txt \
  --out out/ --method point_to_plane|gicp [--no-loops] [--scan-to-scan] [--no-deskew] [--save-map map.bin]
build/apps/lml_reloc --map map.bin --drive DRIVE_DIR --oxts DRIVE_DIR/oxts --calib-imu ... --out reloc/
build/apps/lml_calib_check --drives D1,D2 --calib-dir CALIB_DIR --out trials.csv
build/apps/lml_imu --drive DRIVE_DIR --oxts DRIVE_DIR/oxts --calib-imu calib_imu_to_velo.txt \
  --odometry out/odometry.tum --imu100 DRIVE_oxts100.txt --imu100-timestamps EXTRACT/oxts/timestamps.txt --out imu/
build/apps/lml_tlio --drive DRIVE_DIR --oxts DRIVE_DIR/oxts --calib-imu calib_imu_to_velo.txt \
  --imu100 DRIVE_oxts100.txt --imu100-timestamps EXTRACT/oxts/timestamps.txt --time-offset-ms TAU \
  --out tlio/ [--deskew imu|cv|none] [--acc-noise X --gyro-noise X --lidar-sigma X]
# stress options for lml_slam, lml_imu and lml_tlio: --stride N, --drop a:b,c:d, --keep-head S;
# lml_slam --cv-dt: time-aware constant velocity; lml_imu --lio-only --time-offset-ms TAU
```

## Tests and CI

- **gtest** (`ctest`): 82 tests on synthetic fixtures only. They cover:
  - SE(3) identities and analytic vs numeric Jacobians;
  - voxel map and plane fitting, including the reach of the neighbour search;
  - point-to-plane and GICP recovery of a known transform, and coarse-to-fine recovery of a 6.7 m
    offset;
  - OXTS/Mercator conversion and calibration parsing;
  - deskewing;
  - Scan Context yaw recovery;
  - pose-graph drift reduction and robust-kernel behaviour;
  - loop detection and rejection;
  - map IO;
  - relocalization accept and reject;
  - the inverse distance transform against brute force, edge extraction, and calibration
    recovery;
  - IMU preintegration against a known trajectory and against GTSAM, bias Jacobians against
    finite differences, and the SO(3) right Jacobian;
  - hand-eye recovery on synthetic AX = XB, including the yaw-only degeneracy;
  - time-offset recovery on a synthetic gyro;
  - IMU propagation against a known motion, backward propagation as the exact inverse, bias
    removal, IMU deskewing of a synthetically distorted scan, gravity/velocity initialisation;
  - the point-to-plane factor Jacobian against numerical derivatives, GTSAM preintegration against
    the known motion and the own preintegrator, bias recovery from known poses, accelerometer-bias
    observability (marginal covariances, straight vs weaving), and an end-to-end regression of
    the tightly coupled LIO on a 21-scan synthetic clip with a biased IMU;
  - frame selection for the stress tests.
- **pytest** (`tests/python`, 11 tests): metric helpers, the Allan deviation, IMU calibration summaries, evo ATE/RPE on synthetic trajectories, threshold
  selection, the ground-truth sanity check, and README table sync.
- **CI:** `scripts/ci_local.sh` runs clang-format, build, ctest, ruff and pytest.
  `.github/workflows/ci.yml` does the same on `ubuntu-24.04`. No dataset is used in CI.

## Limitations

- **Offline only.** Everything is offline processing of recorded KITTI data. Timings are laptop
  measurements under WSL2, not an embedded or in-vehicle budget.
- **5 Hz input.** Only every 2nd scan is used, to fit a disk budget, so motion between scans is
  about 2× what a 10 Hz pipeline sees.
- **One loop drive.** The loop-closure evidence comes from a single drive (sequence 07, one loop).
  On it, scan-to-map odometry is already within the OXTS noise, so the ATE gain of loop closure
  only shows in the scan-to-scan ablation.
- **Map not re-anchored.** The odometry local map is not re-anchored after a loop closure. Loops
  are applied in the pose graph only.
- **Relocalization range.** Relocalization fails beyond about 4 m lateral offset from the mapped
  path, and costs about 0.4–0.7 s per query on 4 threads. The map is built from odometry poses of
  one drive, and long-term appearance change is not tested.
- **Calibration detector:**
  - it detects most rotation errors of 1° or more, but only about half of 0.5° errors;
  - translation errors of 5–10 cm are mostly undetectable with edge alignment at these ranges;
  - the "true" extrinsic is KITTI's provided calibration, which has its own error;
  - refinement estimates rotation only.
- **Deskewing.** The LiDAR-only odometry uses a constant-velocity model from the previous frame.
  The tightly coupled LIO deskews with the IMU; at 5 Hz on these drives that is no better than
  its constant-velocity deskew.
- **LiDAR–IMU:**
  - The IMU and the ground truth come from the same OXTS unit, so IMU-aided accuracy is not
    independently verified.
  - The P17 LiDAR-inertial graph is a batch smoother over LiDAR odometry poses (loosely coupled).
    The tightly coupled LIO is a separate estimator. It does not re-associate old scans, does not
    move the map after smoothing, and keeps the extrinsic and time offset fixed at offline values.
  - Tight-LIO noise tuning on one train drive picked a setting that did not generalise; the
    better-performing P17 noise values are a post-hoc choice (see the section). At the nominal
    rate the loosely coupled smoother has lower ATE and rotational drift than the tight estimator.
  - The Allan analysis uses 12.4 s of one stationary drive; the bias random walks are not
    identified from data.
  - Hand-eye yaw and the vertical lever arm are poorly or not observable from road driving.
    Translation uses INS increments, not pure IMU data.
  - The time offset reflects the pose-time convention as well as any clock offset. No independent
    reference was available.
- **Neighbour search reach.** k-NN in the voxel map searches only the 3×3×3 voxel block, so
  correspondence gates above one voxel size are only partly applied (see Scan Context and
  verification). An exact search that honours the full gate was tried once during verification
  and was not adopted: it made odometry less accurate (0027 point-to-plane ATE 0.33 → 0.38 m,
  2011_09_26 GICP mean ATE 1.10 → 1.32 m) and negative relocalization queries about 3× slower
  (`results/knn_search_ablation.md`).
- **Fixed parameters.** Voxel sizes, thresholds and sigmas are fixed by hand. The calibration
  threshold is the only parameter chosen on a held-out split.

## License

MIT for the code (see `LICENSE`). KITTI data: CC BY-NC-SA 3.0, not included.
