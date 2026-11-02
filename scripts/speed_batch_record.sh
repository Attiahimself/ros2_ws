#!/bin/bash
# Speed-scenario batch, step 2: for each seed the 2 NO-SUV drives (ego 0.8, ego 0.3) then the 4 SUV drives S1..S4 (all
# paired_record.sh, cameras:=front_rear_120, frames saved). A drive fails on paired_record.sh's validity check or on
# speed_drive_check.py; it is re-recorded once (MAX_ATTEMPTS=2) and the failed attempt kept as <dir>_failed<N>. More than
# <max_fail> failed attempts in total stop the batch (exit 3). Drives already recorded are skipped, so it can be restarted.
# <root>/{S1..S4}/s<seed>_suv, <root>/nosuv_e08/s<seed>_nosuv, <root>/nosuv_e03/s<seed>_nosuv. NO-SUV drives keep the
# default SUV speed: the SUV is removed at 2 s, before it is in LiDAR range.
# Usage: speed_batch_record.sh <root> <max_fail> <seed> [<seed> ...]
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
ROOT=$1; MAXF=$2; shift 2
HERE=$(dirname "$(readlink -f "$0")")
export SAVE_CAMS="camera_front camera_rear" MAX_ATTEMPTS=2
E08=5.669; E03=8.419; S08=14.669; S03=17.419
fails() { find "$ROOT" -mindepth 2 -maxdepth 2 -type d -name '*_failed[0-9]' | wc -l; }
drive() {  # <subdir> <mode> <seed> <ego> <ego stop> <suv> <suv stop> <min drive s>
  local SUB=$1 M=$2 S=$3 EV=$4 ES=$5 SV=$6 SS=$7 T=$8
  local NR="$ROOT/nosuv_e${EV/./}"
  [ -e "$ROOT/$SUB/s${S}_$M/bag" ] && { echo "skip $SUB s${S}_$M: recorded"; return; }
  [ "$(df --output=avail -BG "$ROOT" | tail -1 | tr -dc 0-9)" -lt 10 ] && { echo "STOP: under 10 GB free"; exit 4; }
  MODES=$M MIN_DRIVE_S=$T EXTRA_LARGS="cameras:=front_rear_120 ego_speed:=$EV ego_stop_x:=$ES ${SV:+suv_speed:=$SV suv_stop_odom_x:=$SS}" \
    POST_CHECK="python3 $HERE/speed_drive_check.py $EV $ES ${SV:-0} ${SS:-0} $NR" bash "$HERE/paired_record.sh" "$ROOT/$SUB" "$S"
  local F=$(fails)
  echo "$(date +%H:%M:%S) drive $SUB s${S}_$M finished; failed attempts in total: $F"
  [ "$F" -gt "$MAXF" ] && { echo "STOP: $F failed attempts, limit $MAXF"; exit 3; }
}
for S in "$@"; do
  drive nosuv_e08 nosuv "$S" 0.8 $E08 "" "" 33
  drive nosuv_e03 nosuv "$S" 0.3 $E03 "" "" 60
  drive S1 suv "$S" 0.8 $E08 0.3 $S03 33
  drive S2 suv "$S" 0.8 $E08 0.8 $S08 33
  drive S3 suv "$S" 0.3 $E03 0.3 $S03 60
  drive S4 suv "$S" 0.3 $E03 0.8 $S08 60
done
echo "$(date +%H:%M:%S) batch done; failed attempts in total: $(fails)"
