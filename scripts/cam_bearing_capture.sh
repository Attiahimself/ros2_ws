#!/bin/bash
# Camera bearing check, capture part (run inside a parked sim: ego_move:=false suv_move:=false cameras:=<layout>).
# Teleports the ego to (0, -0.8, yaw 0) (room behind it for the rear camera), then places the SUV (yaw pi) at each
# position below, waits 2 s, grabs one settled frame per camera (cam_grab.py) and logs both TRUE poses read back with
# `gz model -p`; finally removes the SUV and grabs background frames. Output in <out_dir>: p<k>_<cam>.png,
# bg_<cam>.png, poses.csv (k, suv x y, ego x y yaw, suv x y yaw read back, frame stamps).
# Usage: cam_bearing_capture.sh <out_dir> <cam> [<cam> ...]
source /opt/ros/humble/setup.bash
OUT=$1; shift; CAMS="$*"
HERE=$(dirname "$(readlink -f "$0")")
mkdir -p "$OUT"
for i in $(seq 1 600); do gz service -l 2>/dev/null | grep -qx /world/demo/set_pose && break; sleep 0.1; done
setpose() {  # name x y yaw_quat_z yaw_quat_w
  gz service -s /world/demo/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"$1\" position {x: $2 y: $3 z: 0.0625} orientation {x: 0 y: 0 z: $4 w: $5}" | tr '\n' ' '
}
# `gz model -p` prints "[ XYZ (m) ] [x y z] [ RPY (rad) ] [r p y]": keep the two numeric brackets
pose() { timeout 10 gz model -m "$1" -p 2>&1 | grep -A4 'Pose' | tr -s ' \n' ' ' | grep -o '\[ *-\?[0-9][^]]*\]' | head -2 | tr '\n' ' '; }
echo "ego: $(setpose roboworks 0 -0.8 0 1)"
sleep 2
POS="1.0,0.8 1.5,0.8 2.5,0.8 4.0,0.8 7.0,0.8 3.0,-0.8 9.0,-0.8 0.75,-1.4 -1.0,0.8 -1.6,0.8 -3.0,0.8 -6.0,0.8 -2.5,-0.8 -9.0,-0.8 -0.4,-1.4 0.2,0.8"
echo "k,suv_set_x,suv_set_y,ego_pose,suv_pose,stamps" > "$OUT/poses.csv"
k=0
for p in $POS; do
  x=${p%,*}; y=${p#*,}
  r=$(setpose crossing_vehicle $x $y 1 0)
  sleep 2
  st=$(python3 "$HERE/cam_grab.py" "$OUT/p$k" $CAMS)
  echo "$k,$x,$y,\"$(pose roboworks)\",\"$(pose crossing_vehicle)\",\"$st\"" >> "$OUT/poses.csv"
  echo "p$k ($x, $y): $r | $st"
  k=$((k + 1))
done
echo "remove: $(gz service -s /world/demo/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "crossing_vehicle" type: MODEL' | tr '\n' ' ')"
sleep 2
echo "bg: $(python3 "$HERE/cam_grab.py" "$OUT/bg" $CAMS) ego $(pose roboworks)"
