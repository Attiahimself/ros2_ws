#!/bin/bash
# Records one moving-ego pass of the committed two-way-road scenario for the drift experiment.
# Usage: drift_record_pass.sh <run_dir> <suv|nosuv>
#   suv   : scenario as committed (SUV present)
#   nosuv : the SUV is deleted through Gazebo's UserCommands remove service as soon as it exists,
#           before either vehicle moves (verified 2026-09-29, docs/thesis_drift_experiment_2026-09-29.txt)
# The bag is stamped in sim time (--use-sim-time) and holds everything the offline conditions need.
# drift_scan_band_check.py runs live as the per-run SUV-presence check and as the stop trigger: it exits
# once the ego has been stopped for 8 s of sim time (drift window = ego stopped + 5 s).
set -m
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
HERE=$(dirname "$(readlink -f "$0")")
D=$1; MODE=$2
[ "$MODE" = suv ] || [ "$MODE" = nosuv ] || { echo "mode must be suv or nosuv"; exit 2; }
[ -e "$D/bag" ] && { echo "$D/bag exists, refusing to overwrite"; exit 2; }
mkdir -p "$D"
ts() { date +%H:%M:%S.%N | cut -c1-12; }
TOPICS="/scan /image_raw /camera_info /odom_combined /crossing_vehicle/odom /tf /tf_static /clock"

echo "$(ts) run $D mode $MODE, package HEAD $(git -C /home/attiahimself/ros2_ws/src/robotverseny_gazebo24 rev-parse --short HEAD)"
python3 "$HERE/drift_scan_band_check.py" "$D/band_check.csv" 8.0 > "$D/band_check.log" 2>&1 & CHK=$!
ros2 bag record --use-sim-time -o "$D/bag" $TOPICS > "$D/bag_record.log" 2>&1 & BAG=$!
sleep 2
ros2 launch robotverseny_bringup roboworks.launch.py rviz:=false slam:=false > "$D/launch.log" 2>&1 & LCH=$!
echo "$(ts) checker $CHK, recorder $BAG, launch $LCH"

if [ "$MODE" = nosuv ]; then
  for i in $(seq 1 600); do gz service -l 2>/dev/null | grep -qx /world/demo/remove && break; sleep 0.1; done
  echo "$(ts) sim clock before removal: $(timeout 5 gz topic -e -t /clock -n 1 2>&1 | tr '\n' ' ')"
  CMD=(gz service -s /world/demo/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "crossing_vehicle" type: MODEL')
  echo "$(ts) \$ ${CMD[*]}"
  echo "$(ts) reply: $("${CMD[@]}" 2>&1 | tr '\n' ' ')"
  echo "$(ts) models after removal: $(timeout 10 gz model --list 2>/dev/null | grep -- '- ' | tr -d ' ' | tr '\n' ' ')"
fi

for i in $(seq 1 300); do kill -0 $CHK 2>/dev/null || break; sleep 1; done
kill -0 $CHK 2>/dev/null && { echo "$(ts) checker still running after 300 s, SIGINT"; kill -INT $CHK; sleep 2; }
echo "$(ts) stopping recorder, then launch"
kill -INT -- -$BAG; for i in $(seq 1 20); do kill -0 -- -$BAG 2>/dev/null || break; sleep 0.5; done
kill -INT -- -$LCH; for i in $(seq 1 30); do kill -0 -- -$LCH 2>/dev/null || break; sleep 1; done
kill -0 -- -$LCH 2>/dev/null && echo "$(ts) WARNING launch group still alive"
echo "--- band check ---"; cat "$D/band_check.log"
grep -h "stop point reached" "$D/launch.log" | sed 's/^/  /'
echo "--- leftovers ---"
ps -eo pid,pgid,cmd | grep -E "gz sim|ros_gz|scan_merger|_driver|path_and_steering|robot_state_pub|static_transform|band_check|bag record" | grep -v grep || echo none
