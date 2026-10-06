#!/bin/bash
# Startup step of a Stage 2 recording: puts the SUV at its start pose, or deletes it, through Gazebo's
# UserCommands services, before either driver runs. Needs a running sim (world "demo").
# Usage: stage2_place_suv.sh set <x0> <y0>    set_pose crossing_vehicle to (x0, y0, z 0.0625, yaw pi)
#        stage2_place_suv.sh remove           remove crossing_vehicle (no-SUV recordings)
# Exits 0 only if the service replied "data: true" AND the result is confirmed by reading the world back:
# set: gz model -p reports x0, y0 within 1 mm; remove: crossing_vehicle is no longer in gz model --list.
# (set_pose verified on the dry runs, docs/thesis_yolo_training_2026-10-06.txt; remove verified in the
# drift experiment, docs/thesis_drift_experiment_2026-09-29.txt)
ts() { date +%H:%M:%S.%N | cut -c1-12; }
OP=$1
for i in $(seq 1 600); do gz service -l 2>/dev/null | grep -qx /world/demo/set_pose && break; sleep 0.1; done
echo "$(ts) services: $(gz service -l 2>/dev/null | grep -E '^/world/demo/(set_pose|remove)$' | tr '\n' ' ')"
echo "$(ts) sim clock: $(timeout 5 gz topic -e -t /clock -n 1 2>&1 | tr '\n' ' ')"
if [ "$OP" = set ]; then
  X0=$2; Y0=$3
  CMD=(gz service -s /world/demo/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000
       --req "name: \"crossing_vehicle\" position {x: $X0 y: $Y0 z: 0.0625} orientation {x: 0 y: 0 z: 1 w: 0}")
elif [ "$OP" = remove ]; then
  CMD=(gz service -s /world/demo/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000
       --req 'name: "crossing_vehicle" type: MODEL')
else
  echo "usage: stage2_place_suv.sh set <x0> <y0> | remove"; exit 2
fi
echo "$(ts) \$ ${CMD[*]}"
REPLY=$("${CMD[@]}" 2>&1 | tr '\n' ' ')
echo "$(ts) reply: $REPLY"
sleep 1
MODELS=$(timeout 10 gz model --list 2>/dev/null | grep -- '- ' | tr -d ' ' | tr '\n' ' ')
echo "$(ts) models: $MODELS"
echo "$REPLY" | grep -q "data: true" || { echo "$(ts) PLACE FAILED: service reply not true"; exit 1; }
if [ "$OP" = set ]; then
  POSE=$(timeout 10 gz model -m crossing_vehicle -p 2>&1 | grep -A2 'Pose' | tr -s ' \n' ' ')
  echo "$(ts) SUV pose after set_pose: $POSE"
  python3 - "$POSE" "$X0" "$Y0" <<'EOF' || { echo "$(ts) PLACE FAILED: pose read back does not match"; exit 1; }
import re, sys
xyz = re.search(r'\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]', sys.argv[1])
ok = xyz and abs(float(xyz.group(1)) - float(sys.argv[2])) < 1e-3 and abs(float(xyz.group(2)) - float(sys.argv[3])) < 1e-3
sys.exit(0 if ok else 1)
EOF
else
  echo "$MODELS" | grep -q -- "-crossing_vehicle " && { echo "$(ts) PLACE FAILED: crossing_vehicle still listed"; exit 1; }
fi
echo "$(ts) PLACE OK ($OP)"
