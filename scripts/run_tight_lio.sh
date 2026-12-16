#!/usr/bin/env bash
# Tightly coupled LIO experiments behind results/tight_lio/. Trajectories (OXTS-derived) go to
# $WORK, outside the repository; scripts/evaluate_tight_lio.py then writes results/tight_lio/.
#
#   KITTI_RAW     folder with 2011_09_26/ (velodyne_points, calibration)
#   KITTI_E2      folder written by scripts/fetch_kitti_raw.py (OXTS, drive 0027, extract/ 100 Hz)
#   KITTI_EXTRA   folder with the 100 Hz OXTS of the stationary drive 0017 (Allan analysis):
#                 2011_09_26_drive_0017_oxts100.txt and 2011_09_26/..._extract/oxts/timestamps.txt
#   WORK          scratch folder for trajectories
#   STAGES        any of "allan tune eval timing report" (default: all)
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
KITTI_RAW=${KITTI_RAW:-$HOME/data/av/kitti_raw}
KITTI_E2=${KITTI_E2:-$HOME/data/av/kitti_raw_e2}
KITTI_EXTRA=${KITTI_EXTRA:-$KITTI_E2/extract}
WORK=${WORK:-$HOME/data/av/lml_tight_work}
BIN=${BIN:-$ROOT/build/apps}
PY=${PYTHON:-$ROOT/.venv/bin/python}
JOBS=${JOBS:-2}
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
STAGES=${STAGES:-"allan tune eval timing report"}
mkdir -p "$WORK/tight" "$ROOT/results/tight_lio"

# Stress configurations. The first 2 s always stay at the on-disk 5 Hz rate (every method starts
# from the same data; the LIO initialises there). Dropouts: 1 s and 2 s outages every 10 s.
DROP="6:7,16:18,26:27,36:38,46:47,56:58,66:67,76:78,86:87,96:98,106:107"
declare -A CFG=(
  [nominal]=""
  [sub2]="--stride 2 --keep-head 2"
  [sub4]="--stride 4 --keep-head 2"
  [drop]="--drop $DROP --keep-head 2"
)
CONFIGS=(nominal sub2 sub4 drop)
TRAIN=0009
DRIVES=(0027 0009 0014 0023 0032 0039)

# drive id -> "drive_dir oxts_dir calib date_drive results/imu run name"
drive_args() {
  local d=$1
  if [ "$d" = 0027 ]; then
    local dd=$KITTI_E2/2011_09_30/2011_09_30_drive_0027_sync
    echo "$dd $dd/oxts $KITTI_E2/2011_09_30/calib_imu_to_velo.txt 2011_09_30_drive_0027 0027_p2pl"
  else
    echo "$KITTI_RAW/2011_09_26/2011_09_26_drive_${d}_sync" \
      "$KITTI_E2/2011_09_26/2011_09_26_drive_${d}_sync/oxts" \
      "$KITTI_RAW/2011_09_26/calib_imu_to_velo.txt 2011_09_26_drive_$d 0926_$d"
  fi
}

# LiDAR-IMU time offset: the offline 100 Hz estimate committed in results/imu (no ground truth).
tau_ms() {
  awk -F, '$1=="100hz" && $2=="0.0" {print $3}' "$ROOT/results/imu/$1/time_offset.csv"
}

imu_args() {  # date_drive
  echo "--imu100 $KITTI_E2/extract/$1_oxts100.txt" \
    "--imu100-timestamps $KITTI_E2/extract/${1:0:10}/$1_extract/oxts/timestamps.txt"
}

run_jobs() {  # file with one command per line
  xargs -P "$JOBS" -I{} bash -c '{} > /dev/null 2>&1 || echo "FAILED: {}"' < "$1"
}

if [[ " $STAGES " == *" allan "* ]]; then
  echo "== Allan deviation, stationary drive 0017"
  "$PY" "$ROOT/scripts/imu_noise_allan.py" --oxts100 "$KITTI_EXTRA/2011_09_26_drive_0017_oxts100.txt" \
    --timestamps "$KITTI_EXTRA/2011_09_26/2011_09_26_drive_0017_extract/oxts/timestamps.txt" \
    --out-json "$ROOT/results/tight_lio/noise/allan_0017.json" \
    --out-plot "$ROOT/results/plots/tight_lio_allan_0017.png"
fi
NOISE=$("$PY" -c "import json; d=json.load(open('$ROOT/results/tight_lio/noise/allan_0017.json'))['derived']; print(d['acc_noise'], d['gyro_noise'])")
ACC0=${NOISE% *}
GYRO0=${NOISE#* }

if [[ " $STAGES " == *" tune "* ]]; then
  echo "== tuning grid on the train drive $TRAIN (nominal, sub2, drop)"
  read -r dd ox cal dn run <<< "$(drive_args $TRAIN)"
  tau=$(tau_ms "$run")
  jobs=$WORK/tight/tune_jobs.txt
  : > "$jobs"
  for k in 1 3 10 30 100; do
    acc=$("$PY" -c "print($ACC0 * $k)")
    gyro=$("$PY" -c "print($GYRO0 * $k)")
    for s in 0.05 0.1 0.2 0.5 1 2; do
      for c in nominal sub2 drop; do
        [ -f "$WORK/tight/tune/k${k}_s${s}/$c/summary.json" ] && continue  # resumable
        echo "$BIN/lml_tlio --drive $dd --oxts $ox --calib-imu $cal $(imu_args "$dn") --time-offset-ms $tau" \
          "--acc-noise $acc --gyro-noise $gyro --lidar-sigma $s ${CFG[$c]}" \
          "--out $WORK/tight/tune/k${k}_s${s}/$c" >> "$jobs"
      done
    done
  done
  run_jobs "$jobs"
  "$PY" "$ROOT/scripts/evaluate_tight_lio.py" tune --work "$WORK" --results "$ROOT/results" \
    --acc0 "$ACC0" --gyro0 "$GYRO0"
fi

if [[ " $STAGES " == *" eval "* ]]; then
  SEL=$("$PY" -c "import json; d=json.load(open('$ROOT/results/tight_lio/tuning.json'))['selected']; print(d['acc_noise'], d['gyro_noise'], d['lidar_sigma'])")
  read -r ACC GYRO SIG <<< "$SEL"
  echo "== evaluation (selected: acc $ACC gyro $GYRO lidar sigma $SIG)"
  jobs=$WORK/tight/eval_jobs.txt
  : > "$jobs"
  for d in "${DRIVES[@]}"; do
    read -r dd ox cal dn run <<< "$(drive_args "$d")"
    tau=$(tau_ms "$run")
    for c in "${CONFIGS[@]}"; do
      o=$WORK/tight/eval/$d/$c
      lo="$BIN/lml_slam --drive $dd --oxts $ox --calib-imu $cal --no-loops ${CFG[$c]}"
      loose="$BIN/lml_imu --drive $dd --oxts $ox --calib-imu $cal $(imu_args "$dn") --lio-only --time-offset-ms $tau ${CFG[$c]}"
      # LiDAR-only odometry (as published, and time-aware), each followed by the loosely coupled
      # smoother over its poses.
      job() {  # output_marker command: skipped when the marker exists (resumable)
        local marker=$1
        shift
        [ -f "$marker" ] || echo "$*" >> "$jobs"
      }
      job "$o/loose_lo/lio.json" "$lo --out $o/lo && $loose --odometry $o/lo/odometry.tum --out $o/loose_lo"
      job "$o/loose_lodt/lio.json" \
        "$lo --cv-dt --out $o/lodt && $loose --odometry $o/lodt/odometry.tum --out $o/loose_lodt"
      tl="$BIN/lml_tlio --drive $dd --oxts $ox --calib-imu $cal $(imu_args "$dn") --time-offset-ms $tau ${CFG[$c]}"
      sel="--acc-noise $ACC --gyro-noise $GYRO --lidar-sigma $SIG"
      job "$o/tight/summary.json" "$tl $sel --out $o/tight"
      # The untuned P17 noise values (acc 0.05, gyro 0.005, LiDAR sigma 0.05). Planned as a nominal
      # ablation; after it beat the train-tuned setting on the held-out nominal drives it was also
      # run on the stress configurations, and is reported as a post-hoc variant, not a selection.
      job "$o/tight_p17noise/summary.json" "$tl --out $o/tight_p17noise"
      if [ "$c" = nominal ]; then
        # Ablations: deskew model.
        job "$o/tight_cvdeskew/summary.json" "$tl $sel --deskew cv --out $o/tight_cvdeskew"
        job "$o/tight_nodeskew/summary.json" "$tl $sel --deskew none --out $o/tight_nodeskew"
        job "$o/tight_p17noise_cvdeskew/summary.json" "$tl --deskew cv --out $o/tight_p17noise_cvdeskew"
        job "$o/tight_p17noise_nodeskew/summary.json" "$tl --deskew none --out $o/tight_p17noise_nodeskew"
      fi
    done
  done
  run_jobs "$jobs"
fi

if [[ " $STAGES " == *" timing "* ]]; then
  # Runtime on its own: one process at a time, 4 OpenMP threads, nominal configuration (the eval
  # stage runs two jobs at once, so its timings include contention).
  SEL=$("$PY" -c "import json; d=json.load(open('$ROOT/results/tight_lio/tuning.json'))['selected']; print(d['acc_noise'], d['gyro_noise'], d['lidar_sigma'])")
  read -r ACC GYRO SIG <<< "$SEL"
  echo "== timing (sequential, 4 threads)"
  for d in "${DRIVES[@]}"; do
    read -r dd ox cal dn run <<< "$(drive_args "$d")"
    tau=$(tau_ms "$run")
    o=$WORK/tight/timing/$d
    OMP_NUM_THREADS=4 "$BIN/lml_slam" --drive "$dd" --oxts "$ox" --calib-imu "$cal" --no-loops --out "$o/lo" > /dev/null 2>&1
    # shellcheck disable=SC2046
    OMP_NUM_THREADS=4 "$BIN/lml_tlio" --drive "$dd" --oxts "$ox" --calib-imu "$cal" $(imu_args "$dn") \
      --time-offset-ms "$tau" --out "$o/tight_p17noise" > /dev/null 2>&1
    # shellcheck disable=SC2046
    OMP_NUM_THREADS=4 "$BIN/lml_tlio" --drive "$dd" --oxts "$ox" --calib-imu "$cal" $(imu_args "$dn") \
      --time-offset-ms "$tau" --acc-noise "$ACC" --gyro-noise "$GYRO" --lidar-sigma "$SIG" --out "$o/tight" > /dev/null 2>&1
  done
fi

if [[ " $STAGES " == *" report "* ]]; then
  echo "== report"
  "$PY" "$ROOT/scripts/evaluate_tight_lio.py" report --work "$WORK" --results "$ROOT/results"
fi
