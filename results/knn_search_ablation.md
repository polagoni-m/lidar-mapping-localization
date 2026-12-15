# Ablation: exact k-NN search vs the 3x3x3 voxel block

`VoxelMap::knn` searches only the 27 voxels around a query point, so a correspondence gate larger
than one voxel (1 m) is only partly applied. During an independent verification pass the search
was replaced once by an exact shell-by-shell search that honours the full gate (8 m and 3 m in
the coarse ICP passes, 1.5 m in odometry), and `scripts/run_experiments.sh` was rerun on the same
data and settings. The change was not adopted; the shipped code keeps the 3x3x3 search and every
other table in `results/` comes from it.

Same laptop under WSL2, 4 OpenMP threads, offline. Timing in this run was taken with other jobs
running on the machine, so only the relative relocalization timing is quoted.

## Drive 2011_09_30_drive_0027 (point-to-plane unless noted)

| config | search | ATE odometry [m] | ATE + loops [m] | end-point odometry [m] | end-point + loops [m] | loops (consistent with GT) |
|---|---|---|---|---|---|---|
| p2pl scan-to-map | 3x3x3 block (shipped) | 0.33 | 0.36 | 0.34 | 0.08 | 8 (8) |
| p2pl scan-to-map | exact | 0.38 | 0.35 | 0.71 | 0.08 | 8 (8) |
| GICP scan-to-map | 3x3x3 block (shipped) | 0.38 | 0.39 | 0.60 | 0.10 | 8 (8) |
| GICP scan-to-map | exact | 0.46 | 0.37 | 0.82 | 0.10 | 7 (7) |
| p2pl scan-to-scan | 3x3x3 block (shipped) | 4.31 | 1.16 | 12.95 | 0.19 | 15 (15) |
| p2pl scan-to-scan | exact | 4.23 | 1.16 | 12.66 | 0.19 | 15 (15) |

## 2011_09_26 drives (5 scored drives, 2021.59 m)

| method | search | mean ATE [m] | mean drift /50 m [%] | false loops |
|---|---|---|---|---|
| point_to_plane | 3x3x3 block (shipped) | 0.63 | 1.10 | 0 |
| point_to_plane | exact | 0.63 | 1.10 | 0 |
| gicp | 3x3x3 block (shipped) | 1.10 | 1.30 | 0 |
| gicp | exact | 1.32 | 1.40 | 0 |

GICP on 0032 goes from 3.00 m to 4.11 m ATE with the exact search.

## Relocalization (map from the first 500 scans of 0027)

| set | search | success | wrong accepts | median ms/query (same run) |
|---|---|---|---|---|
| heldout | exact | 249/249 | 0 | 714 |
| revisit | exact | 13/41 | 0 | 676 |
| negative | exact | 0/260 accepted | 0 | 2348 |

The success counts equal the shipped search (249/249, 13/41, 0/260). In the shipped-search
rerun under the same machine load the negative median was 818 ms, so the exact search was about
3x slower on negatives, where points far from any map surface search every shell up to the gate.
