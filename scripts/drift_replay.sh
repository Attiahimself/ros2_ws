#!/bin/bash
# Replays one derived drift-experiment bag into a fresh SLAM Toolbox (committed slam_params.yaml,
# use_sim_time) with no simulator running. /clock comes from the bag's sim-time stamps
# (ros2 bag play --clock 100), verified 2026-09-29. After the bag ends, waits 12 s wall so SLAM Toolbox's
# map timer (observed every ~10 s wall) publishes a map that includes the last scan.
# Usage: [PLAY_TOPICS="/scan /tf ..."] drift_replay.sh <bag_dir> <out_dir> [<slam_params.yaml>]   (default: the committed file;
#        PLAY_TOPICS restricts what is played, e.g. to replay a live recording without its SLAM outputs)
set -m
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
HERE=$(dirname "$(readlink -f "$0")")
BAG=$1; D=$2
[ -e "$D/replay.npz" ] && { echo "$D/replay.npz exists, refusing to overwrite"; exit 2; }
mkdir -p "$D"
ts() { date +%H:%M:%S.%N | cut -c1-12; }
if ros2 topic info /clock 2>/dev/null | grep -q "Publisher count: [1-9]"; then
  echo "another /clock publisher is running, abort"; ros2 topic info /clock; exit 3
fi
PARAMS=${3:-$(ros2 pkg prefix robotverseny_bringup)/share/robotverseny_bringup/config/slam_params.yaml}
echo "$(ts) SLAM params: $PARAMS" 
SLAMEXE=$(ros2 pkg prefix slam_toolbox)/lib/slam_toolbox/async_slam_toolbox_node
python3 "$HERE/drift_replay_logger.py" "$D/replay.npz" > "$D/logger.log" 2>&1 & LOG=$!
$SLAMEXE --ros-args -r __node:=slam_toolbox --params-file "$PARAMS" -p use_sim_time:=true > "$D/slam.log" 2>&1 & SLAM=$!
sleep 3
echo "$(ts) \$ ros2 bag play $BAG --clock 100 ${PLAY_TOPICS:+--topics $PLAY_TOPICS}"
W0=$(date +%s.%N)
ros2 bag play "$BAG" --clock 100 ${PLAY_TOPICS:+--topics $PLAY_TOPICS} > "$D/play.log" 2>&1 < /dev/null
W1=$(date +%s.%N)
echo "$(ts) play wall duration $(echo "$W1 - $W0" | bc) s"
sleep 12
kill -INT -- -$SLAM; kill -INT -- -$LOG
for i in $(seq 1 20); do kill -0 -- -$SLAM 2>/dev/null || kill -0 -- -$LOG 2>/dev/null || break; sleep 0.5; done
cat "$D/logger.log"
echo "slam log warnings/errors: $(grep -v 'minimum laser range setting' "$D/slam.log" | grep -c -i -E 'warn|error|drop|queue|full|fail|timeout')"
ps -eo pid,cmd | grep -E "slam_toolbox|drift_replay_logger|bag play" | grep -v grep && echo "LEFTOVER PROCESSES" || true
