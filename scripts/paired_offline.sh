#!/bin/bash
# Offline part of the paired experiment, per seed (recordings from paired_record.sh):
#   s<seed>_suv  : drift_extract.py, drift_masks.py (ORACLE-B only: SUV footprint + 0.15 m from the true poses),
#                  drift_make_bags.py raw oracle_b, replays RAW and ORACLE-B
#   s<seed>_nosuv: drift_extract.py, drift_make_bags.py raw, replay NO-SUV
# Replays: drift_replay.sh with <params> (committed slam_params + map_update_interval 1.0) and every /map logged.
# Also writes seed_imu.txt (seed_imu_check.py on the pair: leading bit-identical IMU samples = same per-run biases).
# Steps already done (output present) are skipped, so the script can be re-run after an interruption.
# Usage: paired_offline.sh <root> <params.yaml> <seed> [<seed> ...]
source /opt/ros/humble/setup.bash
ROOT=$1; P=$2; shift 2
HERE=$(dirname "$(readlink -f "$0")")
ts() { date +%H:%M:%S; }
for S in "$@"; do
  A="$ROOT/s${S}_suv"; N="$ROOT/s${S}_nosuv"
  for D in "$A" "$N"; do
    [ -e "$D/extract/scans.npz" ] || python3 "$HERE/drift_extract.py" "$D" 2>&1 | grep -v INFO > "$D/extract.log"
  done
  [ -e "$A/extract/masks.npz" ] || python3 "$HERE/drift_masks.py" "$A" > "$A/masks.log" 2>&1
  [ -e "$A/derived/raw" ] || python3 "$HERE/drift_make_bags.py" "$A" raw oracle_b 2>&1 | grep -v INFO > "$A/make_bags.log"
  [ -e "$N/derived/raw" ] || python3 "$HERE/drift_make_bags.py" "$N" raw 2>&1 | grep -v INFO > "$N/make_bags.log"
  [ -e "$ROOT/s${S}_seed_imu.txt" ] || python3 "$HERE/seed_imu_check.py" "suv=$A" "nosuv=$N" 2>&1 | grep -v INFO > "$ROOT/s${S}_seed_imu.txt"
  for job in "$A raw" "$A oracle_b" "$N raw"; do
    read -r D C <<< "$job"
    [ -e "$D/replay_${C}_mu1/replay.npz" ] && continue
    echo "$(ts) replay $D $C"
    DRIFT_LOGGER_ALL_MAPS=1 bash "$HERE/drift_replay.sh" "$D/derived/$C" "$D/replay_${C}_mu1" "$P" > "$D/replay_${C}_mu1.console.txt" 2>&1
    grep -E "^saved|warnings/errors|LEFTOVER" "$D/replay_${C}_mu1.console.txt"
  done
done
