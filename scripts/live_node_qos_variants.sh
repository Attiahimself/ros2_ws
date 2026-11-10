#!/bin/bash
# Image loss check without the node (docs/thesis_live_node_2026-11-07.md, 2026-11-10 step 3): for each variant one subscriber
# process (live_node_qos_count.py) while live_node_feeder.py plays 150 scans of lead car s12 at 0.25x. Around each run:
# /proc/net/snmp Udp counters (InErrors, RcvbufErrors), the Fast DDS shared-memory files in /dev/shm, sysctl rmem values.
# Usage: live_node_qos_variants.sh <out_dir> <variant> [<variant> ...]
set -m
source /opt/ros/humble/setup.bash
OUT=$1; shift; mkdir -p "$OUT"
udp() { awk '/^Udp:/{n++; if(n==1){split($0,h)} else {for(i=2;i<=NF;i++) printf "%s=%s ", h[i], $i}}' /proc/net/snmp; }
{ echo "rmem_max $(cat /proc/sys/net/core/rmem_max) rmem_default $(cat /proc/sys/net/core/rmem_default) wmem_max $(cat /proc/sys/net/core/wmem_max) wmem_default $(cat /proc/sys/net/core/wmem_default)"
  echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-unset (Humble default rmw_fastrtps_cpp)} FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-unset} RMW_FASTRTPS_USE_QOS_FROM_XML=${RMW_FASTRTPS_USE_QOS_FROM_XML:-unset} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-unset}"
  echo "fastrtps $(dpkg -l | awk '/ros-humble-fastrtps /{print $3}')"; } > "$OUT/system.txt"
for V in "$@"; do
  D="$OUT/$V"; mkdir -p "$D"
  udp > "$D/udp_before.txt"; ls -la /dev/shm > "$D/shm_before.txt"
  python3 /home/attiahimself/ros2_ws/scripts/live_node_qos_count.py 75 "$D/counts.txt" "$V" > "$D/count.log" 2>&1 & C=$!
  sleep 2
  python3 /home/attiahimself/ros2_ws/scripts/live_node_feeder.py /home/attiahimself/thesis_data/leadcar/run/s12_suv 0.25 "$D/unused.npz" 150 > "$D/feeder.log" 2>&1 & F=$!
  sleep 20; ls -la /dev/shm > "$D/shm_during.txt"
  wait $F; wait $C
  udp > "$D/udp_after.txt"
  echo "== $V"; cat "$D/counts.txt" | cut -c1-110; echo "  udp before: $(cat $D/udp_before.txt)"; echo "  udp after : $(cat $D/udp_after.txt)"
  echo "  shm files during: $(grep -c fastrtps $D/shm_during.txt) (before $(grep -c fastrtps $D/shm_before.txt))"
done
ps -eo pid,cmd | grep -E "qos_count|live_node_feeder" | grep -v grep || echo "no leftovers"
