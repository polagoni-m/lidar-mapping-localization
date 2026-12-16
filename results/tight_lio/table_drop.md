Configuration: 5 Hz with 1 s / 2 s LiDAR outages every 10 s.

| drive | config | method | ATE RMSE [m] | RPE trans /50 m [m] | drift [%] | RPE rot /50 m [deg] | end-point error [m] |
|---|---|---|---|---|---|---|---|
| 2011_09_30_drive_0027 | drop | LiDAR-only odometry (P17) | 43.405 | 15.275 | 30.551 | 15.058 | 137.596 |
| 2011_09_30_drive_0027 | drop | LiDAR-only, time-aware CV | 26.592 | 4.900 | 9.799 | 9.066 | 63.467 |
| 2011_09_30_drive_0027 | drop | loosely coupled (P17 smoother) over P17 LO | 41.926 | 22.763 | 45.527 | 15.651 | 145.711 |
| 2011_09_30_drive_0027 | drop | loosely coupled over time-aware LO | 20.141 | 4.082 | 8.164 | 7.255 | 43.576 |
| 2011_09_30_drive_0027 | drop | tightly coupled (train-tuned), causal | 2.061 | 0.723 | 1.446 | 0.375 | 4.686 |
| 2011_09_30_drive_0027 | drop | tightly coupled (train-tuned), smoothed | 2.067 | 0.711 | 1.421 | 0.383 | 4.686 |
| 2011_09_30_drive_0027 | drop | tightly coupled, P17 noise (post-hoc), causal | 0.325 | 0.362 | 0.724 | 0.337 | 0.836 |
| 2011_09_30_drive_0027 | drop | tightly coupled, P17 noise (post-hoc), smoothed | 0.324 | 0.362 | 0.724 | 0.337 | 0.836 |
| 2011_09_26_drive_0009 (train) | drop | LiDAR-only odometry (P17) | 10.941 | 6.585 | 13.170 | 0.568 | 28.082 |
| 2011_09_26_drive_0009 (train) | drop | LiDAR-only, time-aware CV | 1.610 | 0.929 | 1.857 | 0.454 | 6.190 |
| 2011_09_26_drive_0009 (train) | drop | loosely coupled (P17 smoother) over P17 LO | 22.947 | 16.516 | 33.031 | 7.045 | 61.726 |
| 2011_09_26_drive_0009 (train) | drop | loosely coupled over time-aware LO | 3.592 | 1.235 | 2.471 | 0.888 | 12.384 |
| 2011_09_26_drive_0009 (train) | drop | tightly coupled (train-tuned), causal | 0.561 | 0.611 | 1.222 | 0.278 | 4.211 |
| 2011_09_26_drive_0009 (train) | drop | tightly coupled (train-tuned), smoothed | 0.566 | 0.606 | 1.213 | 0.271 | 4.210 |
| 2011_09_26_drive_0009 (train) | drop | tightly coupled, P17 noise (post-hoc), causal | 0.625 | 0.625 | 1.249 | 0.319 | 4.157 |
| 2011_09_26_drive_0009 (train) | drop | tightly coupled, P17 noise (post-hoc), smoothed | 0.625 | 0.625 | 1.249 | 0.319 | 4.157 |
| 2011_09_26_drive_0014 | drop | LiDAR-only odometry (P17) | 19.049 | 8.510 | 17.021 | 0.399 | 51.796 |
| 2011_09_26_drive_0014 | drop | LiDAR-only, time-aware CV | 0.517 | 0.226 | 0.452 | 0.252 | 6.164 |
| 2011_09_26_drive_0014 | drop | loosely coupled (P17 smoother) over P17 LO | 40.428 | 23.780 | 47.559 | 10.874 | 115.373 |
| 2011_09_26_drive_0014 | drop | loosely coupled over time-aware LO | 0.226 | 0.230 | 0.461 | 0.129 | 0.525 |
| 2011_09_26_drive_0014 | drop | tightly coupled (train-tuned), causal | 1.029 | 0.522 | 1.044 | 0.299 | 5.861 |
| 2011_09_26_drive_0014 | drop | tightly coupled (train-tuned), smoothed | 1.005 | 0.506 | 1.013 | 0.298 | 5.860 |
| 2011_09_26_drive_0014 | drop | tightly coupled, P17 noise (post-hoc), causal | 0.523 | 0.223 | 0.446 | 0.250 | 6.095 |
| 2011_09_26_drive_0014 | drop | tightly coupled, P17 noise (post-hoc), smoothed | 0.523 | 0.223 | 0.446 | 0.250 | 6.095 |
| 2011_09_26_drive_0023 | drop | LiDAR-only odometry (P17) | 19.250 | 8.924 | 17.847 | 1.227 | 65.381 |
| 2011_09_26_drive_0023 | drop | LiDAR-only, time-aware CV | 0.727 | 0.801 | 1.603 | 0.322 | 5.637 |
| 2011_09_26_drive_0023 | drop | loosely coupled (P17 smoother) over P17 LO | 40.106 | 22.853 | 45.705 | 5.936 | 132.173 |
| 2011_09_26_drive_0023 | drop | loosely coupled over time-aware LO | 0.505 | 0.798 | 1.597 | 0.204 | 3.108 |
| 2011_09_26_drive_0023 | drop | tightly coupled (train-tuned), causal | 0.818 | 0.808 | 1.616 | 0.278 | 4.309 |
| 2011_09_26_drive_0023 | drop | tightly coupled (train-tuned), smoothed | 0.810 | 0.810 | 1.620 | 0.280 | 4.311 |
| 2011_09_26_drive_0023 | drop | tightly coupled, P17 noise (post-hoc), causal | 0.734 | 0.802 | 1.604 | 0.320 | 5.654 |
| 2011_09_26_drive_0023 | drop | tightly coupled, P17 noise (post-hoc), smoothed | 0.734 | 0.802 | 1.604 | 0.320 | 5.654 |
| 2011_09_26_drive_0032 | drop | LiDAR-only odometry (P17) | 23.819 | 8.809 | 17.618 | 0.454 | 89.511 |
| 2011_09_26_drive_0032 | drop | LiDAR-only, time-aware CV | 0.722 | 0.675 | 1.349 | 0.255 | 17.397 |
| 2011_09_26_drive_0032 | drop | loosely coupled (P17 smoother) over P17 LO | 49.499 | 22.697 | 45.393 | 11.229 | 181.569 |
| 2011_09_26_drive_0032 | drop | loosely coupled over time-aware LO | 1.334 | 0.735 | 1.470 | 0.274 | 10.585 |
| 2011_09_26_drive_0032 | drop | tightly coupled (train-tuned), causal | 2.941 | 1.121 | 2.242 | 0.323 | 21.253 |
| 2011_09_26_drive_0032 | drop | tightly coupled (train-tuned), smoothed | 2.920 | 1.113 | 2.226 | 0.321 | 21.253 |
| 2011_09_26_drive_0032 | drop | tightly coupled, P17 noise (post-hoc), causal | 0.764 | 0.614 | 1.229 | 0.249 | 17.736 |
| 2011_09_26_drive_0032 | drop | tightly coupled, P17 noise (post-hoc), smoothed | 0.764 | 0.614 | 1.229 | 0.249 | 17.736 |
| 2011_09_26_drive_0039 | drop | LiDAR-only odometry (P17) | 13.089 | 7.819 | 15.639 | 0.639 | 42.587 |
| 2011_09_26_drive_0039 | drop | LiDAR-only, time-aware CV | 0.390 | 0.454 | 0.908 | 0.437 | 5.917 |
| 2011_09_26_drive_0039 | drop | loosely coupled (P17 smoother) over P17 LO | 25.984 | 18.661 | 37.321 | 5.206 | 86.326 |
| 2011_09_26_drive_0039 | drop | loosely coupled over time-aware LO | 0.244 | 0.452 | 0.904 | 0.232 | 4.633 |
| 2011_09_26_drive_0039 | drop | tightly coupled (train-tuned), causal | 1.778 | 1.082 | 2.165 | 0.310 | 7.463 |
| 2011_09_26_drive_0039 | drop | tightly coupled (train-tuned), smoothed | 1.762 | 1.076 | 2.152 | 0.287 | 7.463 |
| 2011_09_26_drive_0039 | drop | tightly coupled, P17 noise (post-hoc), causal | 0.404 | 0.453 | 0.906 | 0.390 | 6.176 |
| 2011_09_26_drive_0039 | drop | tightly coupled, P17 noise (post-hoc), smoothed | 0.404 | 0.453 | 0.906 | 0.389 | 6.176 |
