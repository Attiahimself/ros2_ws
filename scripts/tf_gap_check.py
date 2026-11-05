#!/usr/bin/env python3
"""odom -> base_link continuity on /tf of one recording (validity check of paired_record.sh, added 2026-11-05).
ROS 2 Humble system Python. The recorder has dropped /tf messages while the drive still passed the /tf count check
(2026-11-03 pilot s5_suv: no odom -> base_link for 1.42 s at 0.52-1.94 s, /tf 51495). Reads every /tf message of
<run_dir>/bag, keeps the odom -> base_link transforms (the EKF's), and fails if the largest gap between consecutive
header stamps is >= <max_gap> s (default 0.1; the EKF publishes at 50 Hz, normal gaps 0.02-0.04 s).
Prints count, first / last stamp and the largest gap with its time. Exit 1 = drive unusable.
Usage: tf_gap_check.py <run_dir> [max_gap_s]
"""
import os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

d = sys.argv[1]
lim = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf']))
t = []
while r.has_next():
    _, data, _ = r.read_next()
    for x in deserialize_message(data, TFMessage).transforms:
        if x.header.frame_id == 'odom' and x.child_frame_id == 'base_link':
            t.append(x.header.stamp.sec + x.header.stamp.nanosec * 1e-9)
t = np.unique(np.array(t))
if len(t) < 2:
    print(f'odom->base_link on /tf: {len(t)} transforms: FAIL')
    sys.exit(1)
g = np.diff(t); i = int(np.argmax(g))
ok = g[i] < lim
print(f'odom->base_link on /tf: {len(t)} transforms, {t[0]:.2f}..{t[-1]:.2f} s, max gap {g[i]:.3f} s at {t[i]:.2f} s '
      f'(limit {lim} s): {"ok" if ok else "FAIL"}')
sys.exit(0 if ok else 1)
