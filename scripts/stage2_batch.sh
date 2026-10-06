#!/bin/bash
# Records the 26 Stage 2 recordings in order and checks each one (stage2_check_run.py) before the next.
# Stops at the first failure (recorder exit status != 0 or check FAIL) and never re-records: a run directory
# that exists without a passing check.txt stops the batch too. Runs that already passed are skipped.
# Design (docs/thesis_yolo_training_2026-10-06.txt): train t01-t09 L9 array, t10 default, t11-t14 extremes;
# val v1-v3 and test x1-x3 Latin sets; no-SUV tn1-tn4 / vn1 / xn1.
# Usage: stage2_batch.sh <runs_root>
HERE=$(dirname "$(readlink -f "$0")")
ROOT=$1; mkdir -p "$ROOT"
LOG="$ROOT/batch.log"
#      name  mode   suv_speed suv_x0 suv_y0 ego_speed
RUNS="t01 suv 0.3 5.0 0.55 0.3
t02 suv 0.3 7.0 0.80 0.5
t03 suv 0.3 9.0 1.05 0.7
t04 suv 0.5 5.0 0.80 0.7
t05 suv 0.5 7.0 1.05 0.3
t06 suv 0.5 9.0 0.55 0.5
t07 suv 0.8 5.0 1.05 0.5
t08 suv 0.8 7.0 0.55 0.7
t09 suv 0.8 9.0 0.80 0.3
t10 suv 0.5 9.0 0.80 0.5
t11 suv 0.8 9.0 1.05 0.7
t12 suv 0.3 9.0 1.05 0.3
t13 suv 0.8 5.0 0.55 0.7
t14 suv 0.3 7.0 1.05 0.7
v1 suv 0.3 5.0 0.55 0.5
v2 suv 0.5 7.0 0.80 0.7
v3 suv 0.8 9.0 1.05 0.3
x1 suv 0.3 7.0 0.80 0.7
x2 suv 0.5 9.0 1.05 0.3
x3 suv 0.8 5.0 0.55 0.5
tn1 nosuv 0.30
tn2 nosuv 0.40
tn3 nosuv 0.60
tn4 nosuv 0.70
vn1 nosuv 0.45
xn1 nosuv 0.55"
ts() { date +%H:%M:%S; }
echo "$(ts) batch start, ros2_ws HEAD $(git -C "$HERE/.." rev-parse --short HEAD)" | tee -a "$LOG"
while read -r NAME MODE A B C E; do
  D="$ROOT/$NAME"
  if [ -f "$D/check.txt" ] && grep -q "^RESULT PASS" "$D/check.txt"; then
    echo "$(ts) $NAME already passed, skipped" | tee -a "$LOG"; continue
  fi
  [ -e "$D" ] && { echo "$(ts) $NAME exists without a passing check: STOP (no silent re-record)" | tee -a "$LOG"; exit 1; }
  echo "$(ts) $NAME recording: $MODE $A $B $C $E" | tee -a "$LOG"
  mkdir -p "$D"
  if [ "$MODE" = suv ]; then
    "$HERE/stage2_record_pass.sh" "$D" suv "$A" "$B" "$C" "$E" > "$D/record.log" 2>&1; RS=$?
  else
    "$HERE/stage2_record_pass.sh" "$D" nosuv "$A" > "$D/record.log" 2>&1; RS=$?
  fi
  ( source /opt/ros/humble/setup.bash; python3 "$HERE/stage2_check_run.py" "$D" 2>&1 | grep -v rosbag2_storage ) > "$D/check.txt"
  grep -E "^(PASS|FAIL|info)" "$D/check.txt" | sed "s/^/    /" | tee -a "$LOG"
  if [ $RS -ne 0 ] || ! grep -q "^RESULT PASS" "$D/check.txt"; then
    echo "$(ts) $NAME FAILED (recorder exit $RS, $(grep '^RESULT' "$D/check.txt")): STOP" | tee -a "$LOG"; exit 1
  fi
  echo "$(ts) $NAME PASS" | tee -a "$LOG"
done <<< "$RUNS"
echo "$(ts) batch complete: all 26 passed" | tee -a "$LOG"
