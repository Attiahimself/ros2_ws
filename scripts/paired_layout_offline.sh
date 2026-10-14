#!/bin/bash
# Camera-layout conditions of the paired experiment (oracle masks, offline), per seed's SUV drive:
#   rs_layout_masks.py <layout> (if extract/masks_<layout>.npz is missing), drift_make_bags.py --masks ... <layout>,
#   drift_replay.sh with <params> and every /map logged -> s<seed>_suv/replay_<layout>_mu1
# Steps already done are skipped, so the script can be re-run after an interruption.
# Usage: paired_layout_offline.sh <root> <params.yaml> "<layout> [<layout> ...]" <seed> [<seed> ...]
source /opt/ros/humble/setup.bash
ROOT=$1; P=$2; LAYOUTS=$3; shift 3
HERE=$(dirname "$(readlink -f "$0")")
ts() { date +%H:%M:%S; }
for S in "$@"; do
  A="$ROOT/s${S}_suv"
  for L in $LAYOUTS; do
    [ -e "$A/extract/masks_$L.npz" ] || python3 "$HERE/rs_layout_masks.py" "$L" "$A" >> "$A/layout_masks.log"
    [ -e "$A/derived/$L" ] || python3 "$HERE/drift_make_bags.py" "$A" --masks "$A/extract/masks_$L.npz" "$L" 2>&1 | grep -v INFO >> "$A/make_bags.log"
    [ -e "$A/replay_${L}_mu1/replay.npz" ] && continue
    echo "$(ts) replay $A $L"
    DRIFT_LOGGER_ALL_MAPS=1 bash "$HERE/drift_replay.sh" "$A/derived/$L" "$A/replay_${L}_mu1" "$P" > "$A/replay_${L}_mu1.console.txt" 2>&1
    grep -E "^saved|warnings/errors|LEFTOVER" "$A/replay_${L}_mu1.console.txt"
  done
done
