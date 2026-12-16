Configuration: every 4th scan (2.5 Hz).

| drive | config | method | ATE RMSE [m] | RPE trans /50 m [m] | drift [%] | RPE rot /50 m [deg] | end-point error [m] |
|---|---|---|---|---|---|---|---|
| 2011_09_30_drive_0027 | sub2 | LiDAR-only odometry (P17) | 0.297 | 0.362 | 0.725 | 0.350 | 0.323 |
| 2011_09_30_drive_0027 | sub2 | LiDAR-only, time-aware CV | 0.276 | 0.361 | 0.723 | 0.352 | 0.253 |
| 2011_09_30_drive_0027 | sub2 | loosely coupled (P17 smoother) over P17 LO | 0.489 | 0.339 | 0.678 | 0.243 | 1.518 |
| 2011_09_30_drive_0027 | sub2 | loosely coupled over time-aware LO | 0.459 | 0.337 | 0.675 | 0.239 | 1.380 |
| 2011_09_30_drive_0027 | sub2 | tightly coupled (train-tuned), causal | 2.299 | 0.788 | 1.575 | 0.332 | 6.310 |
| 2011_09_30_drive_0027 | sub2 | tightly coupled (train-tuned), smoothed | 2.305 | 0.758 | 1.515 | 0.373 | 6.310 |
| 2011_09_30_drive_0027 | sub2 | tightly coupled, P17 noise (post-hoc), causal | 0.315 | 0.349 | 0.699 | 0.336 | 0.065 |
| 2011_09_30_drive_0027 | sub2 | tightly coupled, P17 noise (post-hoc), smoothed | 0.314 | 0.349 | 0.698 | 0.336 | 0.065 |
| 2011_09_26_drive_0009 (train) | sub2 | LiDAR-only odometry (P17) | 0.643 | 0.666 | 1.333 | 0.312 | 4.147 |
| 2011_09_26_drive_0009 (train) | sub2 | LiDAR-only, time-aware CV | 0.638 | 0.667 | 1.335 | 0.314 | 4.221 |
| 2011_09_26_drive_0009 (train) | sub2 | loosely coupled (P17 smoother) over P17 LO | 0.648 | 0.665 | 1.330 | 0.207 | 3.403 |
| 2011_09_26_drive_0009 (train) | sub2 | loosely coupled over time-aware LO | 0.650 | 0.665 | 1.330 | 0.209 | 3.416 |
| 2011_09_26_drive_0009 (train) | sub2 | tightly coupled (train-tuned), causal | 0.559 | 0.664 | 1.328 | 0.275 | 4.361 |
| 2011_09_26_drive_0009 (train) | sub2 | tightly coupled (train-tuned), smoothed | 0.562 | 0.655 | 1.311 | 0.267 | 4.360 |
| 2011_09_26_drive_0009 (train) | sub2 | tightly coupled, P17 noise (post-hoc), causal | 0.640 | 0.664 | 1.328 | 0.319 | 4.141 |
| 2011_09_26_drive_0009 (train) | sub2 | tightly coupled, P17 noise (post-hoc), smoothed | 0.640 | 0.664 | 1.327 | 0.318 | 4.141 |
| 2011_09_26_drive_0014 | sub2 | LiDAR-only odometry (P17) | 0.576 | 0.230 | 0.460 | 0.249 | 6.030 |
| 2011_09_26_drive_0014 | sub2 | LiDAR-only, time-aware CV | 0.575 | 0.228 | 0.456 | 0.248 | 6.027 |
| 2011_09_26_drive_0014 | sub2 | loosely coupled (P17 smoother) over P17 LO | 0.222 | 0.230 | 0.459 | 0.109 | 0.439 |
| 2011_09_26_drive_0014 | sub2 | loosely coupled over time-aware LO | 0.225 | 0.227 | 0.455 | 0.111 | 0.486 |
| 2011_09_26_drive_0014 | sub2 | tightly coupled (train-tuned), causal | 1.092 | 0.490 | 0.980 | 0.283 | 5.737 |
| 2011_09_26_drive_0014 | sub2 | tightly coupled (train-tuned), smoothed | 1.062 | 0.472 | 0.944 | 0.285 | 5.737 |
| 2011_09_26_drive_0014 | sub2 | tightly coupled, P17 noise (post-hoc), causal | 0.576 | 0.224 | 0.447 | 0.244 | 5.930 |
| 2011_09_26_drive_0014 | sub2 | tightly coupled, P17 noise (post-hoc), smoothed | 0.576 | 0.223 | 0.447 | 0.244 | 5.930 |
| 2011_09_26_drive_0023 | sub2 | LiDAR-only odometry (P17) | 0.748 | 0.815 | 1.630 | 0.338 | 5.904 |
| 2011_09_26_drive_0023 | sub2 | LiDAR-only, time-aware CV | 0.748 | 0.815 | 1.629 | 0.338 | 5.917 |
| 2011_09_26_drive_0023 | sub2 | loosely coupled (P17 smoother) over P17 LO | 0.551 | 0.840 | 1.681 | 0.207 | 3.748 |
| 2011_09_26_drive_0023 | sub2 | loosely coupled over time-aware LO | 0.552 | 0.841 | 1.682 | 0.207 | 3.773 |
| 2011_09_26_drive_0023 | sub2 | tightly coupled (train-tuned), causal | 0.919 | 0.823 | 1.647 | 0.287 | 4.764 |
| 2011_09_26_drive_0023 | sub2 | tightly coupled (train-tuned), smoothed | 0.906 | 0.826 | 1.652 | 0.288 | 4.765 |
| 2011_09_26_drive_0023 | sub2 | tightly coupled, P17 noise (post-hoc), causal | 0.753 | 0.816 | 1.632 | 0.332 | 5.963 |
| 2011_09_26_drive_0023 | sub2 | tightly coupled, P17 noise (post-hoc), smoothed | 0.753 | 0.816 | 1.632 | 0.332 | 5.963 |
| 2011_09_26_drive_0032 | sub2 | LiDAR-only odometry (P17) | 1.386 | 0.900 | 1.800 | 0.245 | 18.342 |
| 2011_09_26_drive_0032 | sub2 | LiDAR-only, time-aware CV | 0.776 | 0.610 | 1.220 | 0.246 | 16.919 |
| 2011_09_26_drive_0032 | sub2 | loosely coupled (P17 smoother) over P17 LO | 1.826 | 1.066 | 2.131 | 0.630 | 43.417 |
| 2011_09_26_drive_0032 | sub2 | loosely coupled over time-aware LO | 0.705 | 0.547 | 1.095 | 0.090 | 8.587 |
| 2011_09_26_drive_0032 | sub2 | tightly coupled (train-tuned), causal | 2.878 | 1.064 | 2.128 | 0.315 | 19.984 |
| 2011_09_26_drive_0032 | sub2 | tightly coupled (train-tuned), smoothed | 2.852 | 1.060 | 2.119 | 0.312 | 19.984 |
| 2011_09_26_drive_0032 | sub2 | tightly coupled, P17 noise (post-hoc), causal | 0.776 | 0.608 | 1.215 | 0.245 | 17.412 |
| 2011_09_26_drive_0032 | sub2 | tightly coupled, P17 noise (post-hoc), smoothed | 0.776 | 0.608 | 1.215 | 0.245 | 17.412 |
| 2011_09_26_drive_0039 | sub2 | LiDAR-only odometry (P17) | 0.399 | 0.471 | 0.942 | 0.390 | 6.008 |
| 2011_09_26_drive_0039 | sub2 | LiDAR-only, time-aware CV | 0.398 | 0.470 | 0.940 | 0.389 | 5.964 |
| 2011_09_26_drive_0039 | sub2 | loosely coupled (P17 smoother) over P17 LO | 0.249 | 0.484 | 0.967 | 0.224 | 4.488 |
| 2011_09_26_drive_0039 | sub2 | loosely coupled over time-aware LO | 0.249 | 0.484 | 0.968 | 0.225 | 4.476 |
| 2011_09_26_drive_0039 | sub2 | tightly coupled (train-tuned), causal | 2.359 | 1.358 | 2.716 | 0.318 | 8.922 |
| 2011_09_26_drive_0039 | sub2 | tightly coupled (train-tuned), smoothed | 2.330 | 1.343 | 2.685 | 0.275 | 8.921 |
| 2011_09_26_drive_0039 | sub2 | tightly coupled, P17 noise (post-hoc), causal | 0.404 | 0.465 | 0.931 | 0.355 | 6.137 |
| 2011_09_26_drive_0039 | sub2 | tightly coupled, P17 noise (post-hoc), smoothed | 0.404 | 0.465 | 0.931 | 0.355 | 6.137 |
