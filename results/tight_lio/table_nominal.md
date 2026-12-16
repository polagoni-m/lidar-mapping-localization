Configuration: every 2nd scan (5 Hz, as published).

| drive | config | method | ATE RMSE [m] | RPE trans /50 m [m] | drift [%] | RPE rot /50 m [deg] | end-point error [m] |
|---|---|---|---|---|---|---|---|
| 2011_09_30_drive_0027 | nominal | LiDAR-only odometry (P17) | 0.333 | 0.362 | 0.724 | 0.381 | 0.336 |
| 2011_09_30_drive_0027 | nominal | LiDAR-only, time-aware CV | 0.337 | 0.362 | 0.723 | 0.382 | 0.370 |
| 2011_09_30_drive_0027 | nominal | loosely coupled (P17 smoother) over P17 LO | 0.445 | 0.331 | 0.662 | 0.177 | 1.211 |
| 2011_09_30_drive_0027 | nominal | loosely coupled over time-aware LO | 0.439 | 0.331 | 0.662 | 0.177 | 1.192 |
| 2011_09_30_drive_0027 | nominal | tightly coupled (train-tuned), causal | 3.689 | 0.976 | 1.952 | 0.400 | 9.367 |
| 2011_09_30_drive_0027 | nominal | tightly coupled (train-tuned), smoothed | 3.698 | 0.953 | 1.906 | 0.448 | 9.367 |
| 2011_09_30_drive_0027 | nominal | tightly coupled, P17 noise (post-hoc), causal | 0.302 | 0.358 | 0.715 | 0.346 | 0.099 |
| 2011_09_30_drive_0027 | nominal | tightly coupled, P17 noise (post-hoc), smoothed | 0.302 | 0.358 | 0.715 | 0.345 | 0.099 |
| 2011_09_26_drive_0009 (train) | nominal | LiDAR-only odometry (P17) | 0.611 | 0.626 | 1.251 | 0.328 | 4.297 |
| 2011_09_26_drive_0009 (train) | nominal | LiDAR-only, time-aware CV | 0.610 | 0.625 | 1.250 | 0.328 | 4.307 |
| 2011_09_26_drive_0009 (train) | nominal | loosely coupled (P17 smoother) over P17 LO | 0.528 | 0.650 | 1.300 | 0.216 | 4.039 |
| 2011_09_26_drive_0009 (train) | nominal | loosely coupled over time-aware LO | 0.544 | 0.648 | 1.296 | 0.218 | 3.962 |
| 2011_09_26_drive_0009 (train) | nominal | tightly coupled (train-tuned), causal | 0.552 | 0.619 | 1.239 | 0.299 | 4.335 |
| 2011_09_26_drive_0009 (train) | nominal | tightly coupled (train-tuned), smoothed | 0.557 | 0.613 | 1.225 | 0.290 | 4.334 |
| 2011_09_26_drive_0009 (train) | nominal | tightly coupled, P17 noise (post-hoc), causal | 0.611 | 0.623 | 1.247 | 0.330 | 4.224 |
| 2011_09_26_drive_0009 (train) | nominal | tightly coupled, P17 noise (post-hoc), smoothed | 0.611 | 0.623 | 1.246 | 0.330 | 4.224 |
| 2011_09_26_drive_0014 | nominal | LiDAR-only odometry (P17) | 0.512 | 0.231 | 0.462 | 0.253 | 6.415 |
| 2011_09_26_drive_0014 | nominal | LiDAR-only, time-aware CV | 0.513 | 0.231 | 0.462 | 0.253 | 6.428 |
| 2011_09_26_drive_0014 | nominal | loosely coupled (P17 smoother) over P17 LO | 0.212 | 0.228 | 0.455 | 0.111 | 0.474 |
| 2011_09_26_drive_0014 | nominal | loosely coupled over time-aware LO | 0.213 | 0.228 | 0.456 | 0.111 | 0.480 |
| 2011_09_26_drive_0014 | nominal | tightly coupled (train-tuned), causal | 1.093 | 0.510 | 1.020 | 0.281 | 6.006 |
| 2011_09_26_drive_0014 | nominal | tightly coupled (train-tuned), smoothed | 1.070 | 0.497 | 0.993 | 0.281 | 6.005 |
| 2011_09_26_drive_0014 | nominal | tightly coupled, P17 noise (post-hoc), causal | 0.517 | 0.229 | 0.458 | 0.252 | 6.325 |
| 2011_09_26_drive_0014 | nominal | tightly coupled, P17 noise (post-hoc), smoothed | 0.517 | 0.229 | 0.458 | 0.252 | 6.325 |
| 2011_09_26_drive_0023 | nominal | LiDAR-only odometry (P17) | 0.757 | 0.812 | 1.624 | 0.333 | 5.820 |
| 2011_09_26_drive_0023 | nominal | LiDAR-only, time-aware CV | 0.759 | 0.813 | 1.625 | 0.334 | 5.832 |
| 2011_09_26_drive_0023 | nominal | loosely coupled (P17 smoother) over P17 LO | 0.548 | 0.825 | 1.650 | 0.202 | 3.719 |
| 2011_09_26_drive_0023 | nominal | loosely coupled over time-aware LO | 0.549 | 0.825 | 1.651 | 0.203 | 3.743 |
| 2011_09_26_drive_0023 | nominal | tightly coupled (train-tuned), causal | 0.906 | 0.818 | 1.636 | 0.291 | 4.775 |
| 2011_09_26_drive_0023 | nominal | tightly coupled (train-tuned), smoothed | 0.897 | 0.821 | 1.641 | 0.292 | 4.776 |
| 2011_09_26_drive_0023 | nominal | tightly coupled, P17 noise (post-hoc), causal | 0.763 | 0.812 | 1.624 | 0.335 | 5.977 |
| 2011_09_26_drive_0023 | nominal | tightly coupled, P17 noise (post-hoc), smoothed | 0.763 | 0.812 | 1.624 | 0.335 | 5.977 |
| 2011_09_26_drive_0032 | nominal | LiDAR-only odometry (P17) | 0.862 | 0.652 | 1.304 | 0.254 | 18.415 |
| 2011_09_26_drive_0032 | nominal | LiDAR-only, time-aware CV | 0.785 | 0.626 | 1.253 | 0.254 | 17.511 |
| 2011_09_26_drive_0032 | nominal | loosely coupled (P17 smoother) over P17 LO | 1.127 | 0.752 | 1.505 | 0.533 | 48.588 |
| 2011_09_26_drive_0032 | nominal | loosely coupled over time-aware LO | 0.711 | 0.551 | 1.102 | 0.074 | 8.412 |
| 2011_09_26_drive_0032 | nominal | tightly coupled (train-tuned), causal | 3.442 | 1.262 | 2.524 | 0.345 | 21.937 |
| 2011_09_26_drive_0032 | nominal | tightly coupled (train-tuned), smoothed | 3.425 | 1.258 | 2.515 | 0.343 | 21.936 |
| 2011_09_26_drive_0032 | nominal | tightly coupled, P17 noise (post-hoc), causal | 0.778 | 0.625 | 1.250 | 0.253 | 18.018 |
| 2011_09_26_drive_0032 | nominal | tightly coupled, P17 noise (post-hoc), smoothed | 0.778 | 0.625 | 1.250 | 0.253 | 18.019 |
| 2011_09_26_drive_0039 | nominal | LiDAR-only odometry (P17) | 0.405 | 0.434 | 0.867 | 0.411 | 6.092 |
| 2011_09_26_drive_0039 | nominal | LiDAR-only, time-aware CV | 0.405 | 0.433 | 0.866 | 0.411 | 6.097 |
| 2011_09_26_drive_0039 | nominal | loosely coupled (P17 smoother) over P17 LO | 0.238 | 0.435 | 0.870 | 0.194 | 4.519 |
| 2011_09_26_drive_0039 | nominal | loosely coupled over time-aware LO | 0.237 | 0.434 | 0.868 | 0.195 | 4.512 |
| 2011_09_26_drive_0039 | nominal | tightly coupled (train-tuned), causal | 2.187 | 1.260 | 2.520 | 0.339 | 8.495 |
| 2011_09_26_drive_0039 | nominal | tightly coupled (train-tuned), smoothed | 2.168 | 1.248 | 2.496 | 0.293 | 8.495 |
| 2011_09_26_drive_0039 | nominal | tightly coupled, P17 noise (post-hoc), causal | 0.413 | 0.432 | 0.864 | 0.357 | 6.191 |
| 2011_09_26_drive_0039 | nominal | tightly coupled, P17 noise (post-hoc), smoothed | 0.413 | 0.432 | 0.864 | 0.356 | 6.191 |
