#!/bin/bash
# Offline part of the speed scenarios, per seed and scenario, with the A5 tools unchanged: each scenario dir gets a link to
# the NO-SUV drive of its ego speed, then paired_offline.sh (ORACLE-B masks, RAW / ORACLE-B / NO-SUV replays; a NO-SUV replay
# already done for the other scenario is skipped), cam_autolabel.py, cam_yolo_masks.py (seed A, threshold 0.458, gate 0.6,
# FP32, name yolo_2x120) and paired_layout_offline.sh yolo_2x120 (replay YOLO-2x120). No ORACLE-2x120. Steps already done are skipped.
# Usage: speed_offline.sh <root> <label_root> <params.yaml> <weights.pt> <seed> [<seed> ...]
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
ROOT=$1; LAB=$2; P=$3; W=$4; shift 4
HERE=$(dirname "$(readlink -f "$0")")
ts() { date +%H:%M:%S; }
for S in "$@"; do
  for SC in S1:e08 S2:e08 S3:e03 S4:e03; do
    R="$ROOT/${SC%:*}"; N="$ROOT/nosuv_${SC#*:}/s${S}_nosuv"; A="$R/s${S}_suv"; L="$LAB/${SC%:*}"
    echo "$(ts) offline ${SC%:*} seed $S"
    ln -sfn "$N" "$R/s${S}_nosuv"
    bash "$HERE/paired_offline.sh" "$R" "$P" "$S"
    mkdir -p "$L"
    [ -e "$L/s${S}_suv_camera_rear/meta.csv" ] || python3 "$HERE/cam_autolabel.py" "$A" "$L" >> "$L/autolabel.log" 2>&1
    [ -e "$A/extract/masks_yolo_2x120.npz" ] || ~/venvs/yolo_eval/bin/python "$HERE/cam_yolo_masks.py" "$A" "$L" yolo_2x120 yolo "$W" 0.458 0.6 2>&1 | tail -1 | tee -a "$R/yolo_masks.log"
    bash "$HERE/paired_layout_offline.sh" "$R" "$P" "yolo_2x120" "$S"
  done
done
echo "$(ts) offline done"
