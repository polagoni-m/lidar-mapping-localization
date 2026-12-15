#!/usr/bin/env bash
# Runs every experiment behind the README numbers. Trajectories (which contain OXTS-derived
# poses) go to $WORK, outside the repository; scripts/evaluate.py then writes results/.
#
#   KITTI_RAW   folder with 2011_09_26/ (local drives with velodyne_points + image_02 + calib)
#   KITTI_E2    folder written by scripts/fetch_kitti_raw.py (OXTS, 2011_09_30 drive 0027)
#   WORK        scratch folder for trajectories and the saved map
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
KITTI_RAW=${KITTI_RAW:-$HOME/data/av/kitti_raw}
KITTI_E2=${KITTI_E2:-$HOME/data/av/kitti_raw_e2}
WORK=${WORK:-$HOME/data/av/lml_work}
BIN=${BIN:-$ROOT/build/apps}
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}
mkdir -p "$WORK/runs" "$WORK/maps" "$ROOT/results"

D26=(0009 0014 0017 0023 0032 0039 0093)
R26=$KITTI_RAW/2011_09_26
D27=$KITTI_E2/2011_09_30/2011_09_30_drive_0027_sync
CAL27=$KITTI_E2/2011_09_30/calib_imu_to_velo.txt

slam() {  # name drive oxts calib args...
  local name=$1 drive=$2 oxts=$3 calib=$4
  shift 4
  echo "== $name"
  "$BIN/lml_slam" --drive "$drive" --oxts "$oxts" --calib-imu "$calib" --out "$WORK/runs/$name" "$@" 2>&1 | tail -1
}

# 1) Loop drive (2011_09_30_drive_0027, KITTI odometry sequence 07): main configs and ablations.
slam 0027_p2pl "$D27" "$D27/oxts" "$CAL27" --method point_to_plane
slam 0027_gicp "$D27" "$D27/oxts" "$CAL27" --method gicp
slam 0027_p2pl_scan2scan "$D27" "$D27/oxts" "$CAL27" --method point_to_plane --scan-to-scan --keyframe-dist 0.5
slam 0027_p2pl_nodeskew "$D27" "$D27/oxts" "$CAL27" --method point_to_plane --no-deskew

# 2) Seven 2011_09_26 drives (no revisits): odometry accuracy and false loop detections.
for d in "${D26[@]}"; do
  for m in point_to_plane gicp; do
    slam "0926_${d}_${m}" "$R26/2011_09_26_drive_${d}_sync" \
      "$KITTI_E2/2011_09_26/2011_09_26_drive_${d}_sync/oxts" "$R26/calib_imu_to_velo.txt" --method "$m"
  done
done

# 3) Prior map from the first 500 scans of drive 0027, then global relocalization.
slam 0027_map500 "$D27" "$D27/oxts" "$CAL27" --max-frames 500 --save-map "$WORK/maps/0027_first500.bin"
NEG=$(printf "$R26/2011_09_26_drive_%s_sync," "${D26[@]}")
echo "== relocalization"
"$BIN/lml_reloc" --map "$WORK/maps/0027_first500.bin" --drive "$D27" --oxts "$D27/oxts" \
  --calib-imu "$CAL27" --out "$WORK/reloc" --negatives "${NEG%,}" --negative-stride 5 2>&1 | tail -3

# 4) LiDAR-camera mis-alignment detection on the 2011_09_26 drives (images + scans + calib).
echo "== calibration check"
DRIVES=$(printf "$R26/2011_09_26_drive_%s_sync," "${D26[@]}")
"$BIN/lml_calib_check" --drives "${DRIVES%,}" --calib-dir "$R26" --out "$WORK/calib_trials.csv" \
  --window 20 --window-stride 30 --trials 2 --seed 2026 2>&1 | tail -2

# 5) LiDAR-IMU: preintegration + LiDAR-inertial smoothing, hand-eye extrinsic, time offset.
#    100 Hz OXTS comes from the *_extract archives (OXTS members only, see README).
X=$KITTI_E2/extract
imu() {  # name drive oxts calib odometry date_drive
  echo "== imu $1"
  "$BIN/lml_imu" --drive "$2" --oxts "$3" --calib-imu "$4" --odometry "$5" \
    --imu100 "$X/$6_oxts100.txt" --imu100-timestamps "$X/${6:0:10}/$6_extract/oxts/timestamps.txt" \
    --out "$WORK/imu/$1" 2>&1 | tail -3
}
imu 0027_p2pl "$D27" "$D27/oxts" "$CAL27" "$WORK/runs/0027_p2pl/odometry.tum" 2011_09_30_drive_0027
imu 0027_scan2scan "$D27" "$D27/oxts" "$CAL27" "$WORK/runs/0027_p2pl_scan2scan/odometry.tum" 2011_09_30_drive_0027
for d in 0009 0014 0023 0032 0039; do
  imu "0926_$d" "$R26/2011_09_26_drive_${d}_sync" "$KITTI_E2/2011_09_26/2011_09_26_drive_${d}_sync/oxts" \
    "$R26/calib_imu_to_velo.txt" "$WORK/runs/0926_${d}_point_to_plane/odometry.tum" "2011_09_26_drive_$d"
done

echo "== evaluate"
"$ROOT/.venv/bin/python" "$ROOT/scripts/evaluate.py" --work "$WORK" --results "$ROOT/results"
