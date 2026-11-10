#!/bin/bash
# One equivalence run (docs/thesis_live_node_2026-11-07.md step 2): starts scan_filter_node.py (YOLO venv python, its own
# process group, use_sim_time, stats CSV), waits for its ready line, plays the drive with live_node_feeder.py at <rate>, then
# stops the node with SIGINT and lists leftovers. Output in <out_dir>: node.log, node_stats.csv, feeder.log, filtered.npz.
# IMAGE_RELIABILITY (environment, optional): reliable | best_effort, overrides the node's image_reliability parameter.
# Usage: live_node_equiv_run.sh <run_dir> <rate> <out_dir> [<max_scans>]
set -m
source /opt/ros/humble/setup.bash
source /home/attiahimself/ros2_ws/install/setup.bash
RUN=$1; RATE=$2; OUT=$3; MAX=${4:-}
mkdir -p "$OUT"
PKG=/home/attiahimself/ros2_ws/install/cross_modal_scan_filter
~/venvs/yolo_eval/bin/python $PKG/lib/cross_modal_scan_filter/scan_filter_node.py --ros-args \
  --params-file $PKG/share/cross_modal_scan_filter/config/scan_filter.yaml -p use_sim_time:=true -p stats_csv:=$OUT/node_stats.csv ${IMAGE_RELIABILITY:+-p image_reliability:=$IMAGE_RELIABILITY} \
  > "$OUT/node.log" 2>&1 & NODE=$!
for i in $(seq 1 120); do grep -q "warmed up" "$OUT/node.log" && break; kill -0 $NODE 2>/dev/null || break; sleep 0.5; done
grep -q "warmed up" "$OUT/node.log" || { echo "node did not start"; tail -5 "$OUT/node.log"; kill -INT -- -$NODE 2>/dev/null; exit 1; }
python3 /home/attiahimself/ros2_ws/scripts/live_node_feeder.py "$RUN" "$RATE" "$OUT/filtered.npz" $MAX > "$OUT/feeder.log" 2>&1
kill -INT -- -$NODE; for i in $(seq 1 20); do kill -0 -- -$NODE 2>/dev/null || break; sleep 0.5; done
kill -0 -- -$NODE 2>/dev/null && { echo "node still alive: TERM"; kill -TERM -- -$NODE; }
cat "$OUT/feeder.log"; grep -E "camera_info|extrinsics|scans in" "$OUT/node.log" | cut -c1-260
ps -eo pid,cmd | grep -E "scan_filter_node|live_node_feeder" | grep -v grep || echo "no leftovers"
