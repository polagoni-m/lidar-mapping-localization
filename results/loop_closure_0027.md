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
