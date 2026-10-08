#!/usr/bin/env python3
"""Stage 1 check: EKF and SLAM on realistic odometry, scored against the true pose (motion-capture stand-in).
ROS 2 Humble system Python. From one recorded drive:
  TF tree   : every (parent, child) pair on /tf and /tf_static; the ground-truth pair odom_combined -> base_link must be absent
  EKF       : odom -> base_link from /tf (the EKF's own transform) vs the true pose /odom_combined (frame_id odom_combined),
              both aligned at the first EKF sample: position and heading error over the drive (RMS, final, max)
  SLAM      : base_link in slam_map = (slam_map -> odom) o (odom -> base_link), aligned at the start pose as in the drift
              experiment, vs truth: RMS / final / max position error, heading error, over the drive (first SLAM transform
              to 5 s after the ego stops)
  wheel     : /wheel/odom dead reckoning vs truth (the input the EKF improves on), for comparison
  rates     : /odometry/filtered, /imu, /wheel/odom
Usage: stage1_check_ekf_slam.py <run_dir>
"""
import math, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

d = sys.argv[1]
yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
pairs, static_pairs = {}, set()
TF = {('slam_map', 'odom'): [], ('odom', 'base_link'): []}
gt, wheel, filt, imu_n = [], [], [], 0
while r.has_next():
    topic, data, _ = r.read_next()
    if topic in ('/tf', '/tf_static'):
        for t in deserialize_message(data, TFMessage).transforms:
            k = (t.header.frame_id, t.child_frame_id)
            if topic == '/tf_static':
                static_pairs.add(k)
            else:
                pairs[k] = pairs.get(k, 0) + 1
            if k in TF:
                tr = t.transform
                TF[k].append((st(t.header), tr.translation.x, tr.translation.y, yaw_of(tr.rotation)))
    elif topic == '/odom_combined':
        m = deserialize_message(data, Odometry)
        if m.header.frame_id == 'odom_combined':
            p = m.pose.pose
            gt.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x))
    elif topic == '/wheel/odom':
        m = deserialize_message(data, Odometry); p = m.pose.pose
        wheel.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
    elif topic == '/odometry/filtered':
        m = deserialize_message(data, Odometry); filt.append(st(m.header))
    elif topic == '/imu':
        imu_n += 1
gt, wheel = np.array(gt), np.array(wheel)
for k in TF:
    a = np.array(sorted(TF[k]))
    _, keep = np.unique(a[::-1, 0], return_index=True)  # last value per stamp
    TF[k] = a[::-1][keep]
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
print('TF pairs on /tf:', {f'{a} -> {b}': n for (a, b), n in sorted(pairs.items())})
print('TF pairs on /tf_static:', sorted(f'{a} -> {b}' for a, b in static_pairs))
print(f'ground-truth pair odom_combined -> base_link on /tf: {pairs.get(("odom_combined", "base_link"), 0)} messages (must be 0)')
dur = gt[-1, 0] - gt[0, 0]
print(f'rates over {dur:.1f} s sim: /odometry/filtered {len(filt) / dur:.2f} Hz, odom->base_link TF {len(TF[("odom", "base_link")]) / dur:.2f} Hz, '
      f'/imu {imu_n / dur:.2f} Hz, /wheel/odom {len(wheel) / dur:.2f} Hz, slam_map->odom TF {len(TF[("slam_map", "odom")])} messages')


def interp(tab, t):
    return (np.interp(t, tab[:, 0], tab[:, 1]), np.interp(t, tab[:, 0], tab[:, 2]), np.interp(t, tab[:, 0], np.unwrap(tab[:, 3])))


def compose(a, b):
    return (a[0] + np.cos(a[2]) * b[0] - np.sin(a[2]) * b[1], a[1] + np.sin(a[2]) * b[0] + np.cos(a[2]) * b[1], a[2] + b[2])


def inverse(a):
    x, y, w = a
    return (-np.cos(w) * x - np.sin(w) * y, np.sin(w) * x - np.cos(w) * y, -w)


moving = (gt[:, 1] > 7.0) & (np.abs(gt[:, 4]) < 1e-3)
t_stop = gt[np.argmax(moving), 0] if moving.any() else gt[-1, 0]


def score(name, est_tab, t0):
    sel = (gt[:, 0] >= t0) & (gt[:, 0] <= min(t_stop + 5.0, est_tab[-1, 0]))
    g = gt[sel]; t = g[:, 0]
    E = interp(est_tab, t); G = (g[:, 1], g[:, 2], g[:, 3])
    A = compose(tuple(x[0] for x in G), inverse(tuple(e[0] for e in E)))
    Ea = compose(A, E)
    e = np.hypot(Ea[0] - G[0], Ea[1] - G[1]); h = np.degrees(wrap(Ea[2] - G[2]))
    print(f'{name:28s} over {t[-1] - t[0]:5.1f} s ({len(t)} true-pose samples): position error RMS {np.sqrt(np.mean(e ** 2)):.4f} m, '
          f'final {e[-1]:.4f} m, max {e.max():.4f} m | heading error final {h[-1]:+.3f} deg, max |.| {np.abs(h).max():.3f} deg')


score('wheel odometry (dead reck.)', wheel, wheel[0, 0])
score('EKF (odom -> base_link)', TF[('odom', 'base_link')], TF[('odom', 'base_link')][0, 0])
if len(TF[('slam_map', 'odom')]):
    sm, ob = TF[('slam_map', 'odom')], TF[('odom', 'base_link')]
    t = ob[:, 0][ob[:, 0] >= sm[0, 0]]
    S = compose(interp(sm, t), interp(ob, t))
    score('SLAM (slam_map -> base_link)', np.column_stack([t, S[0], S[1], S[2]]), sm[0, 0])
    c = sm[-1]
    print(f'SLAM correction slam_map -> odom at the end: ({c[1]:+.4f}, {c[2]:+.4f}, {math.degrees(c[3]):+.3f} deg)')
else:
    print('SLAM: no slam_map -> odom transform recorded')
print(f'ego stop (true pose): final x {gt[-1, 1]:.4f}, wall clearance {10 - (gt[-1, 1] + 0.3812):.3f} m')
