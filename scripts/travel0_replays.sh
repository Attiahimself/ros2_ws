#!/bin/bash
# Replays the drift-experiment recordings into SLAM Toolbox twice per condition: with the committed
# slam_params.yaml (suffix _c) and with a copy whose only change is minimum_travel_distance/heading 0
# (suffix _t0). Conditions: s1-s5 raw, yolo_ft, oracle_a; n1-n5 raw. Existing replay_<cond> directories are
# not touched. Stops at the first replay with a SLAM warning/error line or a scan-count mismatch.
# Usage: travel0_replays.sh <drift_root> <travel0_params.yaml>
HERE=$(dirname "$(readlink -f "$0")")
ROOT=$1; T0=$2
ts() { date +%H:%M:%S; }
JOBS=""
for k in 1 2 3 4 5; do for c in raw yolo_ft oracle_a; do JOBS="$JOBS s$k:$c"; done; done
for k in 1 2 3 4 5; do JOBS="$JOBS n$k:raw"; done
for suffix in t0 c; do
  for j in $JOBS; do
    rec=${j%%:*}; cond=${j##*:}
    out="$ROOT/$rec/replay_${cond}_$suffix"
    [ -e "$out/replay.npz" ] && { echo "$(ts) $rec $cond $suffix exists, skipped"; continue; }
    if [ $suffix = t0 ]; then P=$T0; else P=""; fi
    echo "$(ts) $rec $cond $suffix"
    "$HERE/drift_replay.sh" "$ROOT/$rec/derived/$cond" "$out" $P > "$out.log" 2>&1
    mv "$out.log" "$out/replay.log"
    saved=$(grep "^saved" "$out/replay.log")
    warn=$(grep -oE "slam log warnings/errors: [0-9]+" "$out/replay.log" | grep -oE "[0-9]+$")
    rx=$(echo "$saved" | grep -oE "scans [0-9]+" | grep -oE "[0-9]+")
    bag=$(python3 -c "import yaml;m=yaml.safe_load(open('$ROOT/$rec/derived/$cond/metadata.yaml'))['rosbag2_bagfile_information'];print([t['message_count'] for t in m['topics_with_message_count'] if t['topic_metadata']['name']=='/scan'][0])")
    echo "    $saved | warnings $warn | scans rx $rx / bag $bag"
    if [ -z "$saved" ] || [ "$warn" != 0 ] || [ "$rx" != "$bag" ] || grep -q "LEFTOVER" "$out/replay.log"; then
      echo "$(ts) STOP: $rec $cond $suffix failed the integrity check"; exit 1
    fi
  done
done
echo "$(ts) all replays done"
