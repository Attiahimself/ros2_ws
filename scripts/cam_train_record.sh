#!/bin/bash
# Records the detector-training recordings of a plan (cam_train_plan.py CSV) with a camera layout:
# stage2_record_pass.sh per row (SUV placed at its start pose, drivers with the plan's speeds, true poses logged),
# EXTRA_LARGS="cameras:=<layout>" and SAVE_CAMS for the scan-paired frames. Each recording is validated (recorder exit
# status 0, gz did not crash, >= 98 % of the bag's scans have a saved frame per camera, true-pose log present) and
# recorded again if not, at most 3 attempts; a failed attempt is kept as <name>_failedN.
# Usage: cam_train_record.sh <plan.csv> <root> <layout> "<cams>" [<name> ...]     (no names = every row)
PLAN=$1; ROOT=$2; LAYOUT=$3; CAMS=$4; shift 4
HERE=$(dirname "$(readlink -f "$0")")
mkdir -p "$ROOT"
nvidia-smi --query-gpu=name,driver_version --format=csv,noheader >> "$ROOT/driver.txt"
ts() { date +%H:%M:%S; }
python3 - "$PLAN" "$@" <<'EOF' > "$ROOT/.rows"
import csv, sys
names = set(sys.argv[2:])
for r in csv.DictReader(open(sys.argv[1])):
    if not names or r['name'] in names:
        print(r['name'], r['mode'], r['suv_speed'] or '-', r['suv_x0'] or '-', r['suv_y0'] or '-', r['ego_speed'])
EOF
while read -r N M SV SX SY EV; do
  D="$ROOT/$N"
  for attempt in 1 2 3; do
    echo "$(ts) $N $M attempt $attempt"
    if [ "$M" = suv ]; then ARGS="suv $SV $SX $SY $EV"; else ARGS="nosuv $EV"; fi
    EXTRA_LARGS="cameras:=$LAYOUT" SAVE_CAMS="$CAMS" bash "$HERE/stage2_record_pass.sh" "$D" $ARGS > "$D.console.txt" 2>&1; RC=$?
    R=$(python3 - "$D" "$RC" $CAMS <<'EOF'
import csv, os, sys, yaml
d, rc, cams = sys.argv[1], int(sys.argv[2]), sys.argv[3:]
bad = []
if rc != 0: bad.append(f'recorder exit {rc}')
if 'Segmentation fault' in open(os.path.join(d, 'launch.log')).read(): bad.append('gz segfault')
m = yaml.safe_load(open(d + '/bag/metadata.yaml'))['rosbag2_bagfile_information']
n_scan = {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}.get('/scan', 0)
rows = list(csv.DictReader(open(d + '/frames.csv'))) if os.path.exists(d + '/frames.csv') else []
saved = {c: sum(1 for r in rows if r['cam'] == c and r['saved'] == '1') for c in cams}
if n_scan < 200 or any(v < 0.98 * n_scan for v in saved.values()): bad.append(f'frames {saved} of {n_scan} scans')
gt = sum(1 for _ in open(d + '/gt_pose.csv')) if os.path.exists(d + '/gt_pose.csv') else 0
if gt < 100: bad.append(f'gt_pose rows {gt}')
print(('BAD ' + '; '.join(bad)) if bad else f'ok: scans {n_scan}, frames {saved}, gt_pose rows {gt}')
EOF
)
    echo "$(ts)   $R"
    [[ "$R" == ok* ]] && break
    mv "$D" "${D}_failed$attempt"; mv "$D.console.txt" "${D}_failed$attempt.console.txt"
  done
done < "$ROOT/.rows"
