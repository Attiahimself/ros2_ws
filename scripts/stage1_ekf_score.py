#!/usr/bin/env python3
"""Scores EKF outputs (/odometry/filtered) against the true pose (/odom_combined, frame_id odom_combined; scoring only),
each aligned at its first sample: position error RMS / final / max and heading error final / max, over the drive.
Usage: stage1_ekf_score.py <label>=<run_dir> [<label>=<run_dir> ...]
"""
import math, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
for arg in sys.argv[1:]:
    label, d = arg.split('=', 1)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/odometry/filtered', '/odom_combined']))
    est, gt = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, Odometry); p = m.pose.pose
        row = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y, yaw_of(p.orientation))
        if topic == '/odometry/filtered':
            est.append(row)
        elif m.header.frame_id == 'odom_combined':
            gt.append(row)
    est, gt = np.array(sorted(est)), np.array(sorted(gt))
    t = est[:, 0][(est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])]
    E = [np.interp(t, est[:, 0], est[:, 1]), np.interp(t, est[:, 0], est[:, 2]), np.interp(t, est[:, 0], np.unwrap(est[:, 3]))]
    G = [np.interp(t, gt[:, 0], gt[:, 1]), np.interp(t, gt[:, 0], gt[:, 2]), np.interp(t, gt[:, 0], np.unwrap(gt[:, 3]))]
    rot = G[2][0] - E[2][0]
    dx, dy = E[0] - E[0][0], E[1] - E[1][0]
    ax = G[0][0] + dx * math.cos(rot) - dy * math.sin(rot); ay = G[1][0] + dx * math.sin(rot) + dy * math.cos(rot)
    e = np.hypot(ax - G[0], ay - G[1]); h = np.degrees(wrap(E[2] + rot - G[2]))
    print(f'{label:34s}: {len(t)} samples over {t[-1] - t[0]:.1f} s | position error RMS {np.sqrt(np.mean(e ** 2)):.4f} m, final '
          f'{e[-1]:.4f} m, max {e.max():.4f} m | heading final {h[-1]:+.3f} deg, max |.| {np.abs(h).max():.3f} deg')
