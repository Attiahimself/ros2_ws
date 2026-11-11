#!/bin/bash
# Replay batch of the diagnosis (docs/thesis_diagnosis_2026-11-11.md), unattended. One job per line of <jobs_file>:
#   <run_dir> <derived_cond> <params.yaml> <out_name> [<make command>]
# If <run_dir>/derived/<derived_cond> is missing, <make command> (the rest of the line) is run first. Then drift_replay.sh
# <run_dir>/derived/<derived_cond> -> <run_dir>/<out_name> with <params.yaml>, under a watchdog (WATCHDOG_S, default 360 s =
# 3 x a 120 s replay). Check: scans received = /scan messages in the derived bag, SLAM log warnings/errors 0; a failed or short
# replay is quarantined (<run_dir>/quarantine/<out_name>_a<N>) and redone once; after 2 failures the job is skipped and logged.
# Jobs whose <out_name>/replay.npz exists are skipped. STOP_AFTER (Berlin HH:MM, optional): no new job starts after that time.
# Usage: diag_replay_batch.sh <jobs_file> <status_file> <tag>
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
HERE=$(dirname "$(readlink -f "$0")")
JOBS=$1; ST=$2; TAG=$3
ts() { TZ=Europe/Berlin date +%H:%M:%S; }
n_ok=0; n_fail=0; n_skip=0
while read -r RUN COND PAR OUTN MAKE <&3; do   # jobs on fd 3: replay processes must not consume them from stdin
  [ -z "$RUN" ] && continue
  if [ -n "${STOP_AFTER:-}" ] && [[ "$(TZ=Europe/Berlin date +%H:%M)" > "$STOP_AFTER" ]]; then
    echo "$(ts) $TAG: time limit $STOP_AFTER reached, remaining jobs not started" | tee -a "$ST"; break
  fi
  O="$RUN/$OUTN"
  [ -e "$O/replay.npz" ] && { n_skip=$((n_skip + 1)); continue; }
  if [ ! -e "$RUN/derived/$COND" ] && [ -n "$MAKE" ]; then
    eval "$MAKE" > "$RUN/make_${COND}.log" 2>&1 < /dev/null || { echo "$(ts) $TAG $RUN $COND: bag FAILED: $(tail -1 $RUN/make_${COND}.log)" | tee -a "$ST"; n_fail=$((n_fail + 1)); continue; }
  fi
  NB=$(python3 < /dev/null -c "import yaml,sys; m=yaml.safe_load(open('$RUN/derived/$COND/metadata.yaml'))['rosbag2_bagfile_information']; print({t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}['/scan'])")
  ok=0
  for a in 1 2; do
    timeout -s INT --kill-after=30 ${WATCHDOG_S:-360} bash "$HERE/drift_replay.sh" "$RUN/derived/$COND" "$O" "$PAR" > "$O.console.txt" 2>&1 < /dev/null
    rc=$?
    nrx=$(grep -o "scans [0-9]*" "$O.console.txt" | head -1 | awk '{print $2}'); w=$(grep -o "warnings/errors: [0-9]*" "$O.console.txt" | awk '{print $2}')
    if [ -e "$O/replay.npz" ] && [ "$nrx" = "$NB" ] && [ "$w" = 0 ]; then ok=1; break; fi
    echo "$(ts) $TAG $RUN $OUTN attempt $a BAD (rc $rc, scans $nrx / $NB, warnings $w): quarantined" | tee -a "$ST"
    mkdir -p "$RUN/quarantine"; mv "$O" "$RUN/quarantine/${OUTN}_a$a" 2>/dev/null; mv "$O.console.txt" "$RUN/quarantine/${OUTN}_a$a.console.txt" 2>/dev/null
    pgrep -f "slam_toolbox|drift_replay_logger|ros2 bag play" > /dev/null && { echo "$(ts) $TAG: leftover replay processes after a failure" | tee -a "$ST"; }
  done
  if [ $ok = 1 ]; then n_ok=$((n_ok + 1)); else n_fail=$((n_fail + 1)); echo "$(ts) $TAG $RUN $OUTN: SKIPPED after 2 failed attempts" | tee -a "$ST"; fi
done 3< "$JOBS"
echo "$(ts) $TAG batch end: ok $n_ok, failed $n_fail, already done $n_skip" | tee -a "$ST"
