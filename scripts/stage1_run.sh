#!/bin/bash
# Stage 1 verification run: launches the scenario with the given launch arguments, records the given topics on sim
# time for a fixed wall-clock duration (or until the ego stops, with --until-stop), then stops every process group
# it started and lists leftovers. Each process is started with & under set -m so its PID is its process group.
# Usage: [PROBE="cmd" PROBE_AT=s] stage1_run.sh <out_dir> <wall_seconds> "<launch args>" <topic> [<topic> ...]
#        stage1_run.sh <out_dir> --until-stop "<launch args>" <topic> ...   (waits for the ego to stand still 8 s sim,
#                                                                           via drift_scan_band_check.py, max 300 s)
#        EXTRA="cmd" runs cmd for the whole run in its own process group (output in extra.log) and stops it with
#        SIGINT before the recorder (e.g. scripts/paired_frame_saver.py, which writes its files on SIGINT)
set -m
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
HERE=$(dirname "$(readlink -f "$0")")
D=$1; DUR=$2; LARGS=$3; shift 3
[ -e "$D/bag" ] && { echo "$D/bag exists, refusing to overwrite"; exit 2; }
mkdir -p "$D"
ts() { date +%H:%M:%S; }
echo "$(ts) run $D: launch args [$LARGS], topics [$*], package HEAD $(git -C /home/attiahimself/ros2_ws/src/robotverseny_gazebo24 rev-parse --short HEAD) (+ uncommitted: $(git -C /home/attiahimself/ros2_ws/src/robotverseny_gazebo24 status --short | wc -l) files)"
ros2 bag record --use-sim-time -o "$D/bag" "$@" > "$D/bag_record.log" 2>&1 & BAG=$!
sleep 2
ros2 launch robotverseny_bringup roboworks.launch.py $LARGS > "$D/launch.log" 2>&1 & LCH=$!
CHK=""
EXT=""
if [ -n "${EXTRA:-}" ]; then
  bash -c "$EXTRA" > "$D/extra.log" 2>&1 & EXT=$!
fi
# optional: PROBE="<command>" runs once, PROBE_AT seconds (default 20) after the launch, output in probe.log
# The probe's process group is killed with the run (2026-11-03: a remove probe of a failed launch kept polling for Gazebo
# and removed the SUV from the NEXT drive).
PRB=""
if [ -n "${PROBE:-}" ]; then
  ( sleep "${PROBE_AT:-20}"; echo "\$ $PROBE"; bash -c "$PROBE" ) > "$D/probe.log" 2>&1 & PRB=$!
fi
if [ "$DUR" = "--until-stop" ]; then
  python3 "$HERE/drift_scan_band_check.py" "$D/band_check.csv" 8.0 > "$D/band_check.log" 2>&1 & CHK=$!
  for i in $(seq 1 300); do kill -0 $CHK 2>/dev/null || break; sleep 1; done
  kill -0 $CHK 2>/dev/null && { echo "$(ts) stop check still running after 300 s"; kill -INT $CHK; }
else
  sleep "$DUR"
fi
if [ -n "$EXT" ]; then
  echo "$(ts) stopping extra"
  kill -INT -- -$EXT; for i in $(seq 1 30); do kill -0 -- -$EXT 2>/dev/null || break; sleep 0.5; done
  kill -0 -- -$EXT 2>/dev/null && echo "$(ts) WARNING extra group still alive"
fi
if [ -n "$PRB" ] && kill -0 -- -$PRB 2>/dev/null; then
  echo "$(ts) WARNING probe still running at the end of the run: killing its group"
  kill -TERM -- -$PRB; sleep 1; kill -0 -- -$PRB 2>/dev/null && kill -KILL -- -$PRB
fi
echo "$(ts) stopping recorder, then launch"
kill -INT -- -$BAG; for i in $(seq 1 20); do kill -0 -- -$BAG 2>/dev/null || break; sleep 0.5; done
kill -INT -- -$LCH; for i in $(seq 1 30); do kill -0 -- -$LCH 2>/dev/null || break; sleep 1; done
kill -0 -- -$LCH 2>/dev/null && echo "$(ts) WARNING launch group still alive"
echo "--- leftovers ---"
ps -eo pid,pgid,cmd | grep -E "gz sim|ros_gz|parameter_bridge|scan_merger|_driver|path_and_steering|robot_state_pub|static_transform|band_check|bag record|ekf_node|slam_toolbox|wheel_odom_noise|frame_saver|stage2_place_suv|gz service|gz model" | grep -v -E "grep|stage1_run.sh|tee " || echo none
