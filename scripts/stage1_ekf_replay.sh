#!/bin/bash
# Offline EKF replay: feeds a recorded drive's /wheel/odom, /imu and /tf_static into a fresh robot_localization ekf_node
# with the given params file (sim time from the bag's /clock), records /odometry/filtered and the true pose
# /odom_combined (scoring only), then stops everything by process group. Same inputs for every config, so EKF variants
# are compared on identical data.
# Usage: stage1_ekf_replay.sh <drive_run_dir> <ekf_params.yaml> <out_dir>
set -m
source /opt/ros/humble/setup.bash
SRC=$1; P=$2; D=$3
[ -e "$D/bag" ] && { echo "$D/bag exists, refusing to overwrite"; exit 2; }
mkdir -p "$D"
ros2 bag record --use-sim-time -o "$D/bag" /odometry/filtered /odom_combined /clock > "$D/record.log" 2>&1 & REC=$!
/opt/ros/humble/lib/robot_localization/ekf_node --ros-args -r __node:=ekf_filter_node --params-file "$P" > "$D/ekf.log" 2>&1 & EKF=$!
sleep 3
ros2 bag play "$SRC/bag" --clock 100 --topics /wheel/odom /imu /tf_static /odom_combined > "$D/play.log" 2>&1 < /dev/null
sleep 2
kill -INT -- -$EKF; kill -INT -- -$REC
for i in $(seq 1 20); do kill -0 -- -$EKF 2>/dev/null || kill -0 -- -$REC 2>/dev/null || break; sleep 0.5; done
echo "ekf log warnings/errors: $(grep -c -i -E 'warn|error' "$D/ekf.log")"
ps -eo pid,cmd | grep -E "ekf_node|bag play|bag record" | grep -v grep || echo "no leftovers"
