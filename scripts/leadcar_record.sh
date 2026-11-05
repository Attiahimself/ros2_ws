#!/bin/bash
# Lead-car study recordings (owner decision 2026-11-05): the same-direction pilot's scenario (docs/thesis_samedir_pilot_
# 2026-11-03.txt): SUV spawned at (-6.556, -0.8, yaw 0), 2.0 m ahead of the ego in the ego's lane, both 0.5 m/s +x; ego stop
# x 6.175, SUV stop odom x 14.175. Per seed: the SUV drive, then the NO-SUV drive (same ego stop point; default SUV spawn,
# SUV removed while the world is paused). paired_record.sh with the paused start, both cameras' frames saved, MAX_ATTEMPTS 2,
# POST_CHECK leadcar_post_check.sh; then tf_late_check.py (lines in <root>/late_check.txt). STOP (exit 3): a drive failing
# the gap check in any attempt, a late odom->base_link delivery, no valid recording, or more than <max_fail> failed attempts.
# Drives already recorded are skipped.
# Usage: leadcar_record.sh <root> <max_fail> <seed> [<seed> ...]
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
ROOT=$1; MAXF=$2; shift 2
HERE=$(dirname "$(readlink -f "$0")")
export SAVE_CAMS="camera_front camera_rear" MAX_ATTEMPTS=2 POST_CHECK="bash $HERE/leadcar_post_check.sh"
BASE="cameras:=front_rear_120 ego_stop_x:=6.175 suv_stop_odom_x:=14.175"
ts() { date +%H:%M:%S; }
nvidia-smi --query-gpu=driver_version --format=csv,noheader
for S in "$@"; do
  for M in suv nosuv; do
    N="s${S}_$M"
    [ -e "$ROOT/$N/bag" ] && { echo "skip $N: recorded"; continue; }
    [ "$(df --output=avail -BG "$ROOT" 2>/dev/null | tail -1 | tr -dc 0-9)" -lt 10 ] && { echo "$(ts) STOP: under 10 GB free"; exit 3; }
    MODES=$M EXTRA_LARGS="$BASE $([ $M = suv ] && echo suv_pose:=-6.556,-0.8,0)" bash "$HERE/paired_record.sh" "$ROOT" "$S"
    if grep -l "odom->base_link on /tf.*FAIL" "$ROOT/${N}"_failed*.console.txt 2>/dev/null; then echo "$(ts) STOP: $N failed the gap check"; exit 3; fi
    [ -e "$ROOT/$N/bag" ] || { echo "$(ts) STOP: $N has no valid recording"; exit 3; }
    L=$(python3 "$HERE/tf_late_check.py" "$ROOT/$N" 2>&1 | grep -v rosbag2_storage | tee -a "$ROOT/late_check.txt"); echo "$L"
    echo "$L" | grep -q "late 0 " || { echo "$(ts) STOP: $N has late odom->base_link deliveries"; exit 3; }
    F=$(find "$ROOT" -maxdepth 1 -type d -name '*_failed[0-9]' | wc -l)
    echo "$(ts) $N done; failed attempts in total: $F"
    [ "$F" -gt "$MAXF" ] && { echo "$(ts) STOP: $F failed attempts, limit $MAXF"; exit 3; }
  done
done
echo "$(ts) recording done"
