Configuration: every 8th scan (1.25 Hz).

| drive | config | method | ATE RMSE [m] | RPE trans /50 m [m] | drift [%] | RPE rot /50 m [deg] | end-point error [m] |
|---|---|---|---|---|---|---|---|
| 2011_09_30_drive_0027 | sub4 | LiDAR-only odometry (P17) | 69.331 | 33.658 | 67.316 | 67.826 | 146.016 |
| 2011_09_30_drive_0027 | sub4 | LiDAR-only, time-aware CV | 58.621 | 26.539 | 53.077 | 52.254 | 22.831 |
| 2011_09_30_drive_0027 | sub4 | loosely coupled (P17 smoother) over P17 LO | 71.806 | 27.529 | 55.057 | 52.242 | 148.307 |
| 2011_09_30_drive_0027 | sub4 | loosely coupled over time-aware LO | 65.742 | 20.934 | 41.867 | 38.039 | 42.184 |
| 2011_09_30_drive_0027 | sub4 | tightly coupled (train-tuned), causal | 1.175 | 0.476 | 0.951 | 0.343 | 3.187 |
| 2011_09_30_drive_0027 | sub4 | tightly coupled (train-tuned), smoothed | 1.183 | 0.466 | 0.932 | 0.356 | 3.187 |
| 2011_09_30_drive_0027 | sub4 | tightly coupled, P17 noise (post-hoc), causal | 0.303 | 0.336 | 0.673 | 0.317 | 0.390 |
| 2011_09_30_drive_0027 | sub4 | tightly coupled, P17 noise (post-hoc), smoothed | 0.303 | 0.336 | 0.672 | 0.317 | 0.390 |
| 2011_09_26_drive_0009 (train) | sub4 | LiDAR-only odometry (P17) | 49.616 | 51.328 | 102.655 | 26.210 | 135.933 |
| 2011_09_26_drive_0009 (train) | sub4 | LiDAR-only, time-aware CV | 47.483 | 42.223 | 84.445 | 39.519 | 137.513 |
| 2011_09_26_drive_0009 (train) | sub4 | loosely coupled (P17 smoother) over P17 LO | 54.996 | 55.861 | 111.722 | 60.299 | 88.769 |
| 2011_09_26_drive_0009 (train) | sub4 | loosely coupled over time-aware LO | 48.682 | 42.192 | 84.383 | 34.916 | 115.118 |
| 2011_09_26_drive_0009 (train) | sub4 | tightly coupled (train-tuned), causal | 0.600 | 0.704 | 1.408 | 0.253 | 4.105 |
| 2011_09_26_drive_0009 (train) | sub4 | tightly coupled (train-tuned), smoothed | 0.604 | 0.705 | 1.410 | 0.250 | 4.105 |
| 2011_09_26_drive_0009 (train) | sub4 | tightly coupled, P17 noise (post-hoc), causal | 0.664 | 0.728 | 1.456 | 0.305 | 4.008 |
| 2011_09_26_drive_0009 (train) | sub4 | tightly coupled, P17 noise (post-hoc), smoothed | 0.664 | 0.728 | 1.456 | 0.305 | 4.008 |
| 2011_09_26_drive_0014 | sub4 | LiDAR-only odometry (P17) | 115.414 | 138.651 | 277.303 | 105.009 | 400.155 |
| 2011_09_26_drive_0014 | sub4 | LiDAR-only, time-aware CV | 59.754 | 23.054 | 46.108 | 39.948 | 537.140 |
| 2011_09_26_drive_0014 | sub4 | loosely coupled (P17 smoother) over P17 LO | 112.541 | 136.352 | 272.703 | 97.700 | 398.137 |
| 2011_09_26_drive_0014 | sub4 | loosely coupled over time-aware LO | 57.655 | 20.740 | 41.481 | 32.388 | 497.607 |
| 2011_09_26_drive_0014 | sub4 | tightly coupled (train-tuned), causal | 0.741 | 0.346 | 0.692 | 0.310 | 4.692 |
| 2011_09_26_drive_0014 | sub4 | tightly coupled (train-tuned), smoothed | 0.713 | 0.336 | 0.671 | 0.321 | 4.692 |
| 2011_09_26_drive_0014 | sub4 | tightly coupled, P17 noise (post-hoc), causal | 0.593 | 0.202 | 0.404 | 0.255 | 5.419 |
| 2011_09_26_drive_0014 | sub4 | tightly coupled, P17 noise (post-hoc), smoothed | 0.593 | 0.202 | 0.404 | 0.255 | 5.419 |
| 2011_09_26_drive_0023 | sub4 | LiDAR-only odometry (P17) | 0.664 | 0.826 | 1.651 | 0.315 | 5.044 |
| 2011_09_26_drive_0023 | sub4 | LiDAR-only, time-aware CV | 0.660 | 0.825 | 1.650 | 0.315 | 4.940 |
| 2011_09_26_drive_0023 | sub4 | loosely coupled (P17 smoother) over P17 LO | 0.518 | 0.867 | 1.733 | 0.211 | 3.412 |
| 2011_09_26_drive_0023 | sub4 | loosely coupled over time-aware LO | 0.515 | 0.866 | 1.733 | 0.212 | 3.343 |
| 2011_09_26_drive_0023 | sub4 | tightly coupled (train-tuned), causal | 0.739 | 0.827 | 1.654 | 0.285 | 3.916 |
| 2011_09_26_drive_0023 | sub4 | tightly coupled (train-tuned), smoothed | 0.730 | 0.830 | 1.659 | 0.285 | 3.917 |
| 2011_09_26_drive_0023 | sub4 | tightly coupled, P17 noise (post-hoc), causal | 0.673 | 0.823 | 1.646 | 0.317 | 5.204 |
| 2011_09_26_drive_0023 | sub4 | tightly coupled, P17 noise (post-hoc), smoothed | 0.673 | 0.823 | 1.646 | 0.317 | 5.205 |
| 2011_09_26_drive_0032 | sub4 | LiDAR-only odometry (P17) | 90.561 | 61.326 | 122.652 | 1.745 | 229.436 |
| 2011_09_26_drive_0032 | sub4 | LiDAR-only, time-aware CV | 0.791 | 0.658 | 1.316 | 0.249 | 16.050 |
| 2011_09_26_drive_0032 | sub4 | loosely coupled (P17 smoother) over P17 LO | 91.630 | 63.601 | 127.201 | 5.124 | 247.629 |
| 2011_09_26_drive_0032 | sub4 | loosely coupled over time-aware LO | 0.729 | 0.602 | 1.203 | 0.109 | 8.838 |
| 2011_09_26_drive_0032 | sub4 | tightly coupled (train-tuned), causal | 1.284 | 0.771 | 1.543 | 0.251 | 16.481 |
| 2011_09_26_drive_0032 | sub4 | tightly coupled (train-tuned), smoothed | 1.257 | 0.762 | 1.524 | 0.251 | 16.481 |
| 2011_09_26_drive_0032 | sub4 | tightly coupled, P17 noise (post-hoc), causal | 0.787 | 0.656 | 1.311 | 0.243 | 16.444 |
| 2011_09_26_drive_0032 | sub4 | tightly coupled, P17 noise (post-hoc), smoothed | 0.787 | 0.655 | 1.311 | 0.243 | 16.444 |
| 2011_09_26_drive_0039 | sub4 | LiDAR-only odometry (P17) | 3.679 | 2.995 | 5.991 | 5.570 | 18.932 |
| 2011_09_26_drive_0039 | sub4 | LiDAR-only, time-aware CV | 3.895 | 3.133 | 6.266 | 5.892 | 19.976 |
| 2011_09_26_drive_0039 | sub4 | loosely coupled (P17 smoother) over P17 LO | 4.110 | 2.601 | 5.202 | 4.853 | 40.663 |
| 2011_09_26_drive_0039 | sub4 | loosely coupled over time-aware LO | 4.359 | 2.684 | 5.368 | 5.137 | 43.164 |
| 2011_09_26_drive_0039 | sub4 | tightly coupled (train-tuned), causal | 1.195 | 0.806 | 1.612 | 0.277 | 6.064 |
| 2011_09_26_drive_0039 | sub4 | tightly coupled (train-tuned), smoothed | 1.168 | 0.795 | 1.591 | 0.257 | 6.063 |
| 2011_09_26_drive_0039 | sub4 | tightly coupled, P17 noise (post-hoc), causal | 0.380 | 0.524 | 1.048 | 0.343 | 5.966 |
| 2011_09_26_drive_0039 | sub4 | tightly coupled, P17 noise (post-hoc), smoothed | 0.380 | 0.524 | 1.048 | 0.343 | 5.966 |
