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
