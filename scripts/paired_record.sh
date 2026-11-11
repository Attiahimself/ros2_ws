#!/bin/bash
# Paired experiment recorder (realistic stack): for each seed, one drive WITH the SUV and one WITHOUT it, same seed
# (same wheel scale / steering bias and gz IMU biases), recorded with stage1_run.sh --until-stop, live SLAM on.
#   <root>/s<seed>_suv   : rviz:=false slam:=true seed:=<seed>
#   <root>/s<seed>_nosuv : the same, plus stage2_place_suv.sh remove 2 s after the launch (the SUV is first within
#                          LiDAR range at ~9.5 s sim; the removal is checked again offline: 0 SUV-band returns)
# Each drive is validated; a failed drive (gz startup crash, too few messages, odom -> base_link gap >= 0.1 s on /tf,
# ego never stopped, removal not confirmed) is renamed <dir>_failedN and recorded again, at most 3 attempts.
# Optional environment: EXTRA_LARGS (more launch arguments, e.g. cameras:=front_rear_120), MODES (default
# "suv nosuv"), SAVE_CAMS (camera topic prefixes: paired_frame_saver.py runs for the whole drive via stage1_run's
# EXTRA hook, and the drive must have a saved frame for >= 98 % of its scans per camera).
# MIN_DRIVE_S (default 40 s sim) scales the message-count minimums of the validity check: a drive at ego 0.8 m/s
# lasts ~38 s. MAX_ATTEMPTS (default 3) caps the attempts per drive. POST_CHECK (a command, called with <dir> <mode>
# after the validity check passed; nonzero exit = the drive failed) adds checks that need the finished recording.
# START_PAUSED (default 1 since 2026-11-05; 0 = the earlier start) runs stage1_run.sh with the world paused until the
# recorder and every node are up (see stage1_run.sh); the drive must then have "UNPAUSED" and no "STARTUP FAILED" in
# startup.log, and the NO-SUV removal runs while the world is paused (sim 0.001 s) instead of 2 s after the launch (sim
# ~2.8-3.2 s in the speed study; the SUV starts 18 m from the ego, outside the 12 m LiDAR range, in both cases).
# VALIDATE_ONLY=1 (2026-11-06): records nothing; runs the validity check and POST_CHECK on the existing <root>/s<seed>_<mode>
# drives (e.g. after a restart) and prints one line per drive; exit 1 if any fails.
# EXTRA_ADD (a command; @D@ is replaced by the drive folder) runs for the whole drive next to the frame saver, in the same
# process group (stage1_run.sh EXTRA; with EXTRA_READY the paused start waits for it); EXTRA_TOPICS are recorded in addition.
# Usage: [EXTRA_LARGS=.. MODES=.. SAVE_CAMS=.. MIN_DRIVE_S=.. MAX_ATTEMPTS=.. POST_CHECK=..] paired_record.sh <root> <seed> [<seed> ...]
ROOT=$1; shift
HERE=$(dirname "$(readlink -f "$0")")
TOPICS="/scan /tf /tf_static /odom_combined /odometry/filtered /wheel/odom /imu /pose /map /crossing_vehicle/odom /clock"
mkdir -p "$ROOT"
export START_PAUSED=${START_PAUSED:-1}
[ "${VALIDATE_ONLY:-0}" = 1 ] || nvidia-smi --query-gpu=name,driver_version --format=csv,noheader >> "$ROOT/driver.txt"
ts() { date +%H:%M:%S; }

validate() {  # <dir> <mode>; prints the reason and returns 1 if the drive is unusable
  local D=$1 M=$2
  grep -q "Segmentation fault" "$D/launch.log" && { echo "gz segfault"; return 1; }
  if [ "$START_PAUSED" = 1 ]; then
    grep -q "UNPAUSED" "$D/startup.log" 2>/dev/null && ! grep -q "STARTUP FAILED" "$D/startup.log" || {
      echo "paused start failed: $(tail -1 "$D/startup.log" 2>/dev/null)"; return 1; }
  fi
  grep -q "stopped for" "$D/band_check.log" 2>/dev/null || grep -q "ego stopped" "$D/band_check.log" 2>/dev/null || {
    echo "no ego stop in band_check.log"; return 1; }
  python3 - "$D" "${MIN_DRIVE_S:-40}" <<'EOF' || return 1
import sys, yaml
m = yaml.safe_load(open(sys.argv[1] + '/bag/metadata.yaml'))['rosbag2_bagfile_information']
c = {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}
# /tf carries ~1 kHz model poses and the EKF's 50 Hz odom -> base_link: ~50000 per drive; 20000 catches a recorder that
# lost /tf (2026-10-26: cam2x120 s12_suv had 3881, its replays dropped scans; added after that)
T = float(sys.argv[2])  # minimum drive length, s sim (MIN_DRIVE_S, default 40)
need = {'/scan': 10 * T, '/imu': 200 * T, '/odom_combined': 50 * T, '/odometry/filtered': 50 * T, '/pose': 50, '/map': 2 if T < 40 else 3, '/tf': 500 * T}
bad = {k: c.get(k, 0) for k, v in need.items() if c.get(k, 0) < v}
print('counts', {k: c.get(k, 0) for k in need}, 'BAD' if bad else 'ok')
sys.exit(1 if bad else 0)
EOF
  # odom -> base_link continuity on /tf (2026-11-05): the recorder can drop /tf for > 1 s and still pass the count check
  python3 "$HERE/tf_gap_check.py" "$D" 0.1 2>&1 | grep -v rosbag2_storage; [ "${PIPESTATUS[0]}" -eq 0 ] || return 1
  if [ "$M" = nosuv ]; then grep -q "PLACE OK (remove)" "$D/probe.log" || { echo "SUV removal not confirmed"; return 1; }; fi
  if [ -n "${SAVE_CAMS:-}" ]; then
    python3 - "$D" $SAVE_CAMS <<'EOF2' || return 1
import csv, sys, yaml
d, cams = sys.argv[1], sys.argv[2:]
m = yaml.safe_load(open(d + '/bag/metadata.yaml'))['rosbag2_bagfile_information']
n_scan = {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}['/scan']
rows = list(csv.DictReader(open(d + '/frames.csv')))
saved = {c: sum(1 for r in rows if r['cam'] == c and r['saved'] == '1') for c in cams}
bad = {c: v for c, v in saved.items() if v < 0.98 * n_scan}
print('frames saved', saved, 'of', n_scan, 'scans', 'BAD' if bad else 'ok')
sys.exit(1 if bad else 0)
EOF2
  fi
  return 0
}

if [ "${VALIDATE_ONLY:-0}" = 1 ]; then
  BAD=0
  for S in "$@"; do
    for M in ${MODES:-suv nosuv}; do
      D="$ROOT/s${S}_$M"
      R=$(validate "$D" "$M" 2>&1); OK=$?
      if [ $OK -eq 0 ] && [ -n "${POST_CHECK:-}" ]; then R="$R | $($POST_CHECK "$D" "$M" 2>&1)"; OK=$?; fi
      echo "$D: $([ $OK -eq 0 ] && echo VALID || echo INVALID) | $(echo "$R" | grep -v rosbag2_storage | tr '\n' ' ')"
      [ $OK -eq 0 ] || BAD=1
    done
  done
  exit $BAD
fi
for S in "$@"; do
  for M in ${MODES:-suv nosuv}; do
    D="$ROOT/s${S}_$M"
    for attempt in $(seq 1 ${MAX_ATTEMPTS:-3}); do
      if [ "$M" = nosuv ]; then export PROBE="bash $HERE/stage2_place_suv.sh remove" PROBE_AT=2 PROBE_PAUSED=$START_PAUSED; else unset PROBE PROBE_AT PROBE_PAUSED; fi
      X=""; [ -n "${SAVE_CAMS:-}" ] && X="python3 $HERE/paired_frame_saver.py $D $SAVE_CAMS"
      # EXTRA_ADD (2026-11-11): one more process for the whole drive (e.g. the live scan filter node), @D@ = the drive folder
      [ -n "${EXTRA_ADD:-}" ] && X="${X:+$X & }${EXTRA_ADD//@D@/$D}"
      if [ -n "$X" ]; then export EXTRA="$X"; else unset EXTRA; fi
      echo "$(ts) seed $S $M attempt $attempt"
      bash "$HERE/stage1_run.sh" "$D" --until-stop "rviz:=false slam:=true seed:=$S ${EXTRA_LARGS:-}" $TOPICS ${EXTRA_TOPICS:-} > "$D.console.txt" 2>&1
      tail -2 "$D.console.txt"
      R=$(validate "$D" "$M"); OK=$?
      if [ $OK -eq 0 ] && [ -n "${POST_CHECK:-}" ]; then R="$R | $($POST_CHECK "$D" "$M" 2>&1)"; OK=$?; fi
      echo "$(ts)   validate: $R"
      [ $OK -eq 0 ] && break
      mv "$D" "${D}_failed$attempt"; mv "$D.console.txt" "${D}_failed$attempt.console.txt"
    done
    echo "$(ts)   drawn: $(grep -o 'scale error.*seed [0-9-]*)' "$D/launch.log")"
  done
done
