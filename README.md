# lidar-mapping-localization

A C++17 3D LiDAR odometry and mapping stack evaluated on KITTI raw data. It has four parts:

- **LOAM-style scan-to-map registration.** Point-to-plane ICP or GICP runs Gauss-Newton on SE(3)
  with Sophus. Its analytic Jacobians are unit-tested against numeric ones.
- **GTSAM pose graph.** Loop closures come from Scan Context plus a radius search, each verified
  by ICP.
- **Global relocalization in a prebuilt map.** It starts from no initial pose.
- **LiDAR–camera extrinsic mis-alignment detector.** It aligns LiDAR depth discontinuities with
  image edges.

All results come from offline processing of public KITTI raw drives on a laptop (WSL2, Ubuntu
24.04, 4 OpenMP threads). Every number below comes from a file in [`results/`](results), which
`scripts/run_experiments.sh` regenerates.

![trajectories](results/plots/trajectories_0027.png)

## Contents

1. [Architecture](#architecture)
2. [The math](#the-math)
3. [Data](#data)
4. [Results](#results)
5. [Reproduce](#reproduce)
6. [Tests and CI](#tests-and-ci)
7. [Limitations](#limitations)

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
                 └── BetweenFactor(loop) ◄── ICP verification (8 m → 3 m → 1.5 m gates)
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
| Apps | `apps/lml_slam.cpp`, `apps/lml_reloc.cpp`, `apps/lml_calib_check.cpp` |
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
- **Verification:** coarse-to-fine ICP (8 m, then 3 m, then 1.5 m correspondence gates). A loop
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

## Data

All data is KITTI raw (Geiger et al., IJRR 2013, CC BY-NC-SA 3.0). None of it is in this repo;
the test fixtures are synthetic.

| Use | Drives | On disk |
|---|---|---|
| Loop closure, relocalization | `2011_09_30_drive_0027` (KITTI odometry sequence 07, a real loop: the car returns to its start after about 100 s) | 1.07 GB: every 2nd Velodyne scan (553 of 1106) + OXTS + calibration |
| Odometry, false-loop check, calibration detector | `2011_09_26` drives 0009, 0014, 0017, 0023, 0032, 0039, 0093 | already present locally, with every 2nd scan + `image_02`. Only the OXTS packets (≈0.2 MB per drive) were added |

`scripts/fetch_kitti_raw.py` reads the zip central directory through HTTP range requests. It
extracts only the members it needs (OXTS, and even-numbered scans), so no zip is ever stored. For
drive 0027 the server archive is 4.4 GB, and about 1.6 GB was transferred.

All drives are processed at 5 Hz (every 2nd scan). The sweep period used for deskewing is still
0.1 s.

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
through the nearest map keyframe, so map drift is not counted.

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
# (the 2011_09_26 scans, images and calibration come from the regular KITTI raw downloads)

scripts/run_experiments.sh          # runs everything, then scripts/evaluate.py writes results/
python3 scripts/update_readme_tables.py
```

Single runs:

```bash
build/apps/lml_slam --drive DRIVE_DIR --oxts DRIVE_DIR/oxts --calib-imu calib_imu_to_velo.txt \
  --out out/ --method point_to_plane|gicp [--no-loops] [--scan-to-scan] [--no-deskew] [--save-map map.bin]
build/apps/lml_reloc --map map.bin --drive DRIVE_DIR --oxts DRIVE_DIR/oxts --calib-imu ... --out reloc/
build/apps/lml_calib_check --drives D1,D2 --calib-dir CALIB_DIR --out trials.csv
```

## Tests and CI

- **gtest** (`ctest`): 53 tests on synthetic fixtures only. They cover:
  - SE(3) identities and analytic vs numeric Jacobians;
  - voxel map and plane fitting;
  - point-to-plane and GICP recovery of a known transform;
  - OXTS/Mercator conversion and calibration parsing;
  - deskewing;
  - Scan Context yaw recovery;
  - pose-graph drift reduction and robust-kernel behaviour;
  - loop detection and rejection;
  - map IO;
  - relocalization accept and reject;
  - the inverse distance transform against brute force, edge extraction, and calibration
    recovery.
- **pytest** (`tests/python`): metric helpers, evo ATE/RPE on synthetic trajectories, threshold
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
- **Deskewing.** It uses a constant-velocity model from the previous frame, with no IMU.
- **Fixed parameters.** Voxel sizes, thresholds and sigmas are fixed by hand. The calibration
  threshold is the only parameter chosen on a held-out split.

## License

MIT for the code (see `LICENSE`). KITTI data: CC BY-NC-SA 3.0, not included.
