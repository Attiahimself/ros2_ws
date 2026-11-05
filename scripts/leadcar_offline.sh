#!/bin/bash
# Offline part of the lead-car study (2026-11-05), per seed, with the A5 / speed-study tools: SUV_BAND="-1.1 -0.5" (the ego's
# lane) for drift_extract.py of both drives, SUV_SPAWN="-6.556 -0.8 0" for the SUV drive (drift_extract.py, cam_autolabel.py).
#   detect : drift_extract.py (both drives), drift_masks.py (ORACLE-B truth), cam_autolabel.py (vertex labels, both cameras)
#            and cam_yolo_masks.py (seed A, threshold 0.458, gate 0.6, FP32, imgsz 1280; name yolo_2x120) on the SUV drive
#   replay : detect, then paired_offline.sh (RAW / ORACLE-B / NO-SUV replays, seed_imu.txt) and paired_layout_offline.sh
#            yolo_2x120 (YOLO-2x120 replay)
# Steps already done are skipped. Usage: leadcar_offline.sh <root> <label_root> <params.yaml> <weights.pt> <detect|replay> <seed> ...
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
ROOT=$1; LAB=$2; P=$3; W=$4; PHASE=$5; shift 5
HERE=$(dirname "$(readlink -f "$0")")
ts() { date +%H:%M:%S; }
export SUV_BAND="-1.1 -0.5"
mkdir -p "$LAB"
for S in "$@"; do
  A="$ROOT/s${S}_suv"; N="$ROOT/s${S}_nosuv"
  echo "$(ts) $PHASE seed $S"
  [ -e "$A/extract/scans.npz" ] || SUV_SPAWN="-6.556 -0.8 0" python3 "$HERE/drift_extract.py" "$A" 2>&1 | grep -v INFO > "$A/extract.log"
  [ -e "$N/extract/scans.npz" ] || python3 "$HERE/drift_extract.py" "$N" 2>&1 | grep -v INFO > "$N/extract.log"
  [ -e "$A/extract/masks.npz" ] || python3 "$HERE/drift_masks.py" "$A" > "$A/masks.log" 2>&1
  [ -e "$LAB/s${S}_suv_camera_rear/meta.csv" ] || SUV_SPAWN="-6.556 -0.8 0" python3 "$HERE/cam_autolabel.py" "$A" "$LAB" >> "$LAB/autolabel.log" 2>&1
  [ -e "$A/extract/masks_yolo_2x120.npz" ] || ~/venvs/yolo_eval/bin/python "$HERE/cam_yolo_masks.py" "$A" "$LAB" yolo_2x120 yolo "$W" 0.458 0.6 2>&1 | tail -1 | tee -a "$ROOT/yolo_masks.log"
  if [ "$PHASE" = replay ]; then
    bash "$HERE/paired_offline.sh" "$ROOT" "$P" "$S"
    bash "$HERE/paired_layout_offline.sh" "$ROOT" "$P" "yolo_2x120" "$S"
  fi
done
echo "$(ts) offline $PHASE done"
