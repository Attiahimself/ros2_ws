#!/bin/bash
# Records one Stage 2 pass of the two-way-road scenario for YOLO fine-tuning, with the SUV's start
# pose, both speeds and both stop points set per recording.
# Usage: stage2_record_pass.sh <run_dir> suv   <suv_speed> <suv_x0> <suv_y0> <ego_speed>
#        stage2_record_pass.sh <run_dir> nosuv <ego_speed>
# The launch's own drivers are disabled (ego_move:=false suv_move:=false). The SUV is moved to
# (suv_x0, suv_y0, yaw pi) with Gazebo's UserCommands set_pose service, or deleted with remove for
# nosuv (stage2_place_suv.sh), then both drivers are started together with the speeds and stop points from
# stage2_stop_points.py (0.75 m wall clearance at the commanded speed), written to <run_dir>/params.json.
# If placing the SUV fails, the drivers are not started, the sim is shut down and the exit status is 1.
# The SUV's wheel odometry starts at 0 wherever it is placed, so the true world poses of both
# vehicles are logged too (stage2_gt_pose_logger.py, gz-transport, to <run_dir>/gt_pose.csv).
# stage2_stop_watch.py exits once every moving vehicle has stopped for 5 s of sim time.
# Optional environment (2026-10-20, camera layouts): EXTRA_LARGS (more launch arguments, e.g.
# cameras:=front_rear_120) and SAVE_CAMS (camera topic prefixes): with SAVE_CAMS the bag no longer records
# /image_raw /camera_info and paired_frame_saver.py saves the scan-paired frames of those cameras instead.
set -m
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
HERE=$(dirname "$(readlink -f "$0")")
LIB=/home/attiahimself/ros2_ws/install/robotverseny_bringup/lib/robotverseny_bringup
D=$1; MODE=$2
if [ "$MODE" = suv ]; then
  [ $# -eq 6 ] || { echo "suv mode needs <suv_speed> <suv_x0> <suv_y0> <ego_speed>"; exit 2; }
  SV=$3; SX=$4; SY=$5; EV=$6
elif [ "$MODE" = nosuv ]; then
  [ $# -eq 3 ] || { echo "nosuv mode needs <ego_speed>"; exit 2; }
  EV=$3
else
  echo "mode must be suv or nosuv"; exit 2
fi
[ -e "$D/bag" ] && { echo "$D/bag exists, refusing to overwrite"; exit 2; }
mkdir -p "$D"
ts() { date +%H:%M:%S.%N | cut -c1-12; }
TOPICS="/scan /image_raw /camera_info /odom_combined /crossing_vehicle/odom /tf /tf_static /clock"
[ -n "${SAVE_CAMS:-}" ] && TOPICS="/scan /odom_combined /crossing_vehicle/odom /tf /tf_static /clock"

if [ "$MODE" = suv ]; then
  python3 "$HERE/stage2_stop_points.py" suv "$SV" "$SX" "$SY" "$EV" > "$D/params.json" || exit 2
else
  python3 "$HERE/stage2_stop_points.py" nosuv "$EV" > "$D/params.json" || exit 2
fi
param() { python3 -c "import json; print(json.load(open('$D/params.json'))['$1'])"; }
EGO_STOP=$(param ego_stop_x); [ "$MODE" = suv ] && SUV_STOP_ODOM=$(param suv_stop_odom_x)
echo "$(ts) run $D: $(cat "$D/params.json")"
echo "$(ts) package HEAD $(git -C /home/attiahimself/ros2_ws/src/robotverseny_gazebo24 rev-parse --short HEAD)"

python3 "$HERE/stage2_stop_watch.py" "$MODE" 5.0 > "$D/stop_watch.log" 2>&1 & WCH=$!
ros2 bag record --use-sim-time -o "$D/bag" $TOPICS > "$D/bag_record.log" 2>&1 & BAG=$!
sleep 2
ros2 launch robotverseny_bringup roboworks.launch.py rviz:=false slam:=false ego_move:=false suv_move:=false ${EXTRA_LARGS:-} \
  > "$D/launch.log" 2>&1 & LCH=$!
SAV=""
if [ -n "${SAVE_CAMS:-}" ]; then
  python3 "$HERE/paired_frame_saver.py" "$D" $SAVE_CAMS > "$D/extra.log" 2>&1 & SAV=$!
fi
python3 "$HERE/stage2_gt_pose_logger.py" "$D/gt_pose.csv" > "$D/gt_logger.log" 2>&1 & GTB=$!
echo "$(ts) watcher $WCH, recorder $BAG, launch $LCH, gt logger $GTB"

STATUS=0
if [ "$MODE" = suv ]; then "$HERE/stage2_place_suv.sh" set "$SX" "$SY"; else "$HERE/stage2_place_suv.sh" remove; fi
if [ $? -ne 0 ]; then
  echo "$(ts) SUV placement failed: drivers not started"; STATUS=1; kill -INT $WCH
else
  # Both drivers start together, after the SUV is in place.
  "$LIB/ego_vehicle_driver" --ros-args -p speed:=$EV -p stop_x:=$EGO_STOP > "$D/ego_driver.log" 2>&1 & EGD=$!
  if [ "$MODE" = suv ]; then
    "$LIB/crossing_vehicle_driver" --ros-args -p speed:=$SV -p stop_odom_x:=$SUV_STOP_ODOM > "$D/suv_driver.log" 2>&1 & SUD=$!
  fi
  echo "$(ts) ego driver $EGD, suv driver ${SUD:-none}"
  for i in $(seq 1 300); do kill -0 $WCH 2>/dev/null || break; sleep 1; done
  kill -0 $WCH 2>/dev/null && { echo "$(ts) watcher still running after 300 s, SIGINT"; kill -INT $WCH; sleep 2; STATUS=1; }
fi
echo "$(ts) stopping drivers, frame saver, recorder, gt logger, then launch"
for P in $EGD $SUD; do kill -INT -- -$P 2>/dev/null; done
if [ -n "$SAV" ]; then kill -INT -- -$SAV; for i in $(seq 1 30); do kill -0 -- -$SAV 2>/dev/null || break; sleep 0.5; done; fi
kill -INT -- -$BAG; for i in $(seq 1 20); do kill -0 -- -$BAG 2>/dev/null || break; sleep 0.5; done
kill -INT -- -$GTB; for i in $(seq 1 10); do kill -0 -- -$GTB 2>/dev/null || break; sleep 0.5; done
kill -INT -- -$LCH; for i in $(seq 1 30); do kill -0 -- -$LCH 2>/dev/null || break; sleep 1; done
for P in $EGD $SUD $GTB $LCH $SAV; do kill -0 -- -$P 2>/dev/null && echo "$(ts) WARNING group $P still alive"; done
echo "--- gt logger ---"; cat "$D/gt_logger.log"
echo "--- stop watch ---"; cat "$D/stop_watch.log"
grep -h "stop point reached" "$D/ego_driver.log" "$D/suv_driver.log" 2>/dev/null | sed 's/^/  /'
echo "--- leftovers ---"
ps -eo pid,pgid,cmd | grep -E "gz sim|ros_gz|parameter_bridge|scan_merger|_driver|path_and_steering|robot_state_pub|static_transform|stop_watch|gt_pose_logger|bag record|frame_saver" | grep -v grep && STATUS=1 || echo none
exit $STATUS
