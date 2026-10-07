#!/bin/bash
# Replays s1-s5 (RAW, YOLO-FT, ORACLE-A, ORACLE-A360, ORACLE-B) and n1-n5 (RAW) into SLAM Toolbox with a params
# file that differs from the committed one only by map_update_interval, logging EVERY /map
# (DRIFT_LOGGER_ALL_MAPS=1). Output: <drift_root>/<rec>/replay_<cond>_<suffix>. Existing directories are skipped.
# Stops at the first replay without a saved log, with a SLAM warning/error line, or with a scan-count mismatch.
# Usage: mu1_replays.sh <drift_root> <params.yaml> <suffix>
HERE=$(dirname "$(readlink -f "$0")")
ROOT=$1; P=$2; SUF=$3
export DRIFT_LOGGER_ALL_MAPS=1
ts() { date +%H:%M:%S; }
JOBS=""
for k in 1 2 3 4 5; do for c in raw yolo_ft oracle_a oracle_a360 oracle_b; do JOBS="$JOBS s$k:$c"; done; done
for k in 1 2 3 4 5; do JOBS="$JOBS n$k:raw"; done
for j in $JOBS; do
  rec=${j%%:*}; cond=${j##*:}
  out="$ROOT/$rec/replay_${cond}_$SUF"
  [ -e "$out/replay.npz" ] && { echo "$(ts) $rec $cond exists, skipped"; continue; }
  echo "$(ts) $rec $cond"
  "$HERE/drift_replay.sh" "$ROOT/$rec/derived/$cond" "$out" "$P" > "$out.log" 2>&1
  mv "$out.log" "$out/replay.log"
  saved=$(grep "^saved" "$out/replay.log")
  warn=$(grep -oE "slam log warnings/errors: [0-9]+" "$out/replay.log" | grep -oE "[0-9]+$")
  rx=$(echo "$saved" | grep -oE "scans [0-9]+" | grep -oE "[0-9]+")
  bag=$(python3 -c "import yaml;m=yaml.safe_load(open('$ROOT/$rec/derived/$cond/metadata.yaml'))['rosbag2_bagfile_information'];print([t['message_count'] for t in m['topics_with_message_count'] if t['topic_metadata']['name']=='/scan'][0])")
  echo "    ${saved#saved *: } | warnings $warn | scans rx $rx / bag $bag $(grep -c 'skipped a message' "$out/replay.log") take errors"
  if [ -z "$saved" ] || [ "$warn" != 0 ] || [ "$rx" != "$bag" ] || grep -q "LEFTOVER" "$out/replay.log"; then
    echo "$(ts) STOP: $rec $cond failed the integrity check"; exit 1
  fi
done
echo "$(ts) all replays done"
