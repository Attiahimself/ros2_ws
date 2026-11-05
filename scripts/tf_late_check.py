#!/usr/bin/env python3
"""Start-up diagnosis of recordings (2026-11-05, recorder fix). ROS 2 Humble system Python. Per <run_dir>, from its bag:
  odom->base_link on /tf : first header stamp, largest stamp gap (and where), and LATE deliveries = transforms whose bag
                           receive time (sim time, the recorder runs with --use-sim-time) is > 0.05 s after their stamp;
                           in the 19 drives that failed tf_gap_check.py the lost stretch ends with such a burst of late,
                           re-sent samples, while /odometry/filtered (the same EKF) has no gap
  /odometry/filtered     : largest stamp gap in the first 5 s (EKF output on its own topic: did the EKF itself pause?)
  ego / SUV start        : first stamp at which /odom_combined (frame odom_combined) or /crossing_vehicle/odom has moved
                           > 2 mm from its first pose (true poses; drive timing only)
One line per run. Usage: tf_late_check.py <run_dir> [<run_dir> ...]
"""
import os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

for d in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/odometry/filtered', '/odom_combined', '/crossing_vehicle/odom']))
    tf, filt, p0, start = [], [], {}, {}
    while r.has_next():
        tp, data, rx = r.read_next()
        if tp == '/tf':
            for x in deserialize_message(data, TFMessage).transforms:
                if x.header.frame_id == 'odom' and x.child_frame_id == 'base_link':
                    tf.append((x.header.stamp.sec + x.header.stamp.nanosec * 1e-9, rx * 1e-9))
            continue
        m = deserialize_message(data, Odometry)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if tp == '/odometry/filtered':
            if t <= 5.0:
                filt.append(t)
            continue
        if tp == '/odom_combined' and m.header.frame_id != 'odom_combined':
            continue
        p = (m.pose.pose.position.x, m.pose.pose.position.y)
        p0.setdefault(tp, p)
        if tp not in start and np.hypot(p[0] - p0[tp][0], p[1] - p0[tp][1]) > 0.002:
            start[tp] = t
    a = np.array(sorted(tf))
    s = np.unique(a[:, 0]) if len(a) else np.zeros(0)
    g = np.diff(s); i = int(np.argmax(g)) if len(g) else 0
    late = a[a[:, 1] - a[:, 0] > 0.05] if len(a) else a
    fg = np.diff(np.unique(filt))
    print(f'{d} | odom->base_link {len(s)}, first {s[0] if len(s) else float("nan"):.3f} s, max gap '
          f'{g[i] if len(g) else float("nan"):.3f} s at {s[i] if len(s) else float("nan"):.2f} s, late {len(late)}'
          + (f' (received {late[0, 1]:.2f}..{late[-1, 1]:.2f} s)' if len(late) else '')
          + f' | /odometry/filtered max gap in 0-5 s {fg.max() if len(fg) else float("nan"):.3f} s'
          + f' | ego starts {start.get("/odom_combined", float("nan")):.2f} s, SUV {start.get("/crossing_vehicle/odom", float("nan")):.2f} s',
          flush=True)
