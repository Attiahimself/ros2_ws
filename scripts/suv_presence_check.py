#!/usr/bin/env python3
"""SUV presence check of one recording (POST_CHECK of paired_record.sh: called with <run_dir> <mode>; exit 1 = drive unusable).
ROS 2 Humble system Python. Added 2026-11-03 after the same-direction pilot, where a removal probe left over from a failed
attempt removed the SUV ~8 s into the next SUV drive and the validity check passed it.
  suv   : /crossing_vehicle/odom must cover the whole recording: first message within 2 s of the first /odom_combined stamp,
          last within 1 s of the last, no gap > 1 s; probe.log must not exist or must contain no removal
  nosuv : probe.log must contain "PLACE OK (remove)", and the last /crossing_vehicle/odom stamp must be <= 5 s sim
          (removal at 2 s) and >= 3 s before the end of the recording
Usage: suv_presence_check.py <run_dir> <suv|nosuv>
"""
import os, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

d, mode = sys.argv[1:3]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/odom_combined', '/crossing_vehicle/odom']))
ego, suv = [], []
while r.has_next():
    tp, data, _ = r.read_next()
    h = deserialize_message(data, Odometry).header
    (ego if tp == '/odom_combined' else suv).append(h.stamp.sec + h.stamp.nanosec * 1e-9)
ego.sort(); suv.sort()
probe = open(os.path.join(d, 'probe.log')).read() if os.path.exists(os.path.join(d, 'probe.log')) else ''
removed = 'PLACE OK (remove)' in probe
gap = max((b - a for a, b in zip(suv, suv[1:])), default=float('inf'))
if mode == 'suv':
    ok = bool(suv) and suv[0] <= ego[0] + 2.0 and suv[-1] >= ego[-1] - 1.0 and gap <= 1.0 and 'remove' not in probe
    why = f'SUV odom {len(suv)} msgs, {suv[0]:.2f}..{suv[-1]:.2f} s, max gap {gap:.2f} s; recording {ego[0]:.2f}..{ego[-1]:.2f} s; removal in probe.log {"remove" in probe}' if suv else 'no SUV odom'
else:
    ok = removed and (not suv or (suv[-1] <= 5.0 and suv[-1] <= ego[-1] - 3.0))
    why = f'removal confirmed {removed}; SUV odom {len(suv)} msgs' + (f', last {suv[-1]:.2f} s' if suv else '') + f'; recording ends {ego[-1]:.2f} s'
print(f'SUV presence ({mode}): {"ok" if ok else "FAIL"}: {why}')
sys.exit(0 if ok else 1)
