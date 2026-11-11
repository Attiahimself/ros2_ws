#!/bin/bash
# Stage 1 verification run: launches the scenario with the given launch arguments, records the given topics on sim
# time for a fixed wall-clock duration (or until the ego stops, with --until-stop), then stops every process group
# it started and lists leftovers. Each process is started with & under set -m so its PID is its process group.
# Usage: [PROBE="cmd" PROBE_AT=s] stage1_run.sh <out_dir> <wall_seconds> "<launch args>" <topic> [<topic> ...]
#        stage1_run.sh <out_dir> --until-stop "<launch args>" <topic> ...   (waits for the ego to stand still 8 s sim,
#                                                                           via drift_scan_band_check.py, max 300 s)
#        EXTRA="cmd" runs cmd for the whole run in its own process group (output in extra.log) and stops it with
#        SIGINT before the recorder (e.g. scripts/paired_frame_saver.py, which writes its files on SIGINT)
#        START_PAUSED=1 (2026-11-05): the world starts paused (launch paused:=true) and both drivers get a start gate at
#        sim DRIVERS_START_AT (default 0.6 s: the ego then moves at ~0.83 s, the median of the earlier drives 0.82 s; 0.75 gave 0.98 s). The world is advanced by
#        one physics step (sim 0.001 s: the recorder only subscribes at a non-zero sim time), and the script unpauses it
#        only after the recorder has logged "All requested topics are subscribed", SLAM Toolbox, both drivers and
#        path_and_steering have started, plus SETTLE_S (default 3) s, so that no subscription and no participant is created
#        while sim data flows (the recorder lost odom -> base_link on /tf for 0.13-1.7 s at 0.24-0.61 s sim in 19 drives).
#        Not ready within 90 s, or the clock not advancing after the unpause: the run is marked "STARTUP FAILED" in
#        startup.log. EXTRA_READY (a grep pattern, 2026-11-07) also waits for that line in extra.log (e.g. the live scan filter
#        node's "warmed up"). PROBE_AT then counts from the unpause; with PROBE_PAUSED=1 the probe instead runs to its end after the
#        settle time, before the unpause (timeout 120 s).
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
[ "${START_PAUSED:-0}" = 1 ] && LARGS="$LARGS paused:=true drivers_start_at:=${DRIVERS_START_AT:-0.6}"
ros2 launch robotverseny_bringup roboworks.launch.py $LARGS > "$D/launch.log" 2>&1 & LCH=$!
CHK=""
EXT=""
if [ -n "${EXTRA:-}" ]; then
  bash -c "$EXTRA" > "$D/extra.log" 2>&1 & EXT=$!
fi
if [ "$DUR" = "--until-stop" ]; then
  python3 "$HERE/drift_scan_band_check.py" "$D/band_check.csv" 8.0 > "$D/band_check.log" 2>&1 & CHK=$!
fi
if [ "${START_PAUSED:-0}" = 1 ]; then
  # every subscriber and publisher of the run exists before the first sim step (see START_PAUSED above)
  ready() {
    grep -q "All requested topics are subscribed" "$D/bag_record.log" &&
    grep -q "SLAM Toolbox started" "$D/launch.log" && grep -q "Using solver plugin" "$D/launch.log" &&
    grep -q "Node started: path_steering" "$D/launch.log" &&
    { [[ "$LARGS" == *ego_move:=false* ]] || grep -q "Ego vehicle driver started" "$D/launch.log"; } &&
    { [[ "$LARGS" == *suv_move:=false* ]] || grep -q "Crossing vehicle driver started" "$D/launch.log"; } &&
    { [ -z "${EXTRA_READY:-}" ] || grep -q "$EXTRA_READY" "$D/extra.log"; }
  }
  # the recorder waits for a NON-ZERO sim time before it subscribes (rclcpp wait_until_started; /clock 0 of the paused world
  # is not enough, test drives 2026-11-05): one physics step (0.001 s) once the world's control service is up
  for i in $(seq 1 300); do gz service -l 2>/dev/null | grep -qx /world/demo/control && break; sleep 0.2; done
  R0=$(gz service -s /world/demo/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 --req 'pause: true multi_step: 1' 2>&1 | tr '\n' ' ')
  echo "$(ts) one step: reply $R0" >> "$D/startup.log"
  for i in $(seq 1 180); do ready && break; sleep 0.5; done
  if ready; then
    echo "$(ts) READY: recorder subscribed, SLAM, drivers and path node started; settling ${SETTLE_S:-3} s" >> "$D/startup.log"
    sleep "${SETTLE_S:-3}"
  else
    echo "$(ts) STARTUP FAILED: not ready after 90 s; unpausing anyway" >> "$D/startup.log"
  fi
  # PROBE_PAUSED=1: the probe runs to its end while the world is still paused (NO-SUV removal before the first sim step)
  if [ -n "${PROBE:-}" ] && [ "${PROBE_PAUSED:-0}" = 1 ]; then
    ( echo "\$ $PROBE (paused)"; timeout 120 bash -c "$PROBE" ) > "$D/probe.log" 2>&1
    echo "$(ts) probe done while paused (exit $?)" >> "$D/startup.log"
  fi
  simclk() { timeout 5 gz topic -e -t /clock -n 1 2>&1 | tr '\n' ' ' | grep -o 'sim {[^}]*}'; }  # real time runs while paused
  C0=$(simclk)
  R=$(gz service -s /world/demo/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 --req 'pause: false' 2>&1 | tr '\n' ' ')
  sleep 1
  C1=$(simclk)
  echo "$(ts) unpause reply: $R | sim clock before: $C0 | 1 s after: $C1" >> "$D/startup.log"
  if echo "$R" | grep -q "data: true" && [ -n "$C1" ] && [ "$C0" != "$C1" ]; then echo "$(ts) UNPAUSED" >> "$D/startup.log"
  else echo "$(ts) STARTUP FAILED: unpause not confirmed" >> "$D/startup.log"; fi
fi
# optional: PROBE="<command>" runs once, PROBE_AT seconds (default 20) after the launch (after the unpause with
# START_PAUSED=1), output in probe.log
# The probe's process group is killed with the run (2026-11-03: a remove probe of a failed launch kept polling for Gazebo
# and removed the SUV from the NEXT drive).
PRB=""
if [ -n "${PROBE:-}" ] && ! { [ "${START_PAUSED:-0}" = 1 ] && [ "${PROBE_PAUSED:-0}" = 1 ]; }; then
  ( sleep "${PROBE_AT:-20}"; echo "\$ $PROBE"; bash -c "$PROBE" ) > "$D/probe.log" 2>&1 & PRB=$!
fi
if [ "$DUR" = "--until-stop" ]; then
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
