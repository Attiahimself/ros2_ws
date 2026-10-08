#!/usr/bin/env python3
"""Stage 1 wheel-odometry check over one drive. ROS 2 Humble system Python.
Inputs from the bag: /wheel/odom_raw (plugin, noise-free), /wheel/odom (wheel_odom_noise), /odom_combined with frame_id
odom_combined (TRUE pose, used here only for scoring). The drawn per-run errors are read from the node's log line.
Reports: message rates; the raw plugin odometry vs truth (should be ~exact: it is the noise-free reference); the noisy
odometry, aligned to the true start pose, vs truth over the drive: position error (final, max, along-track and cross-track
at the end), heading error (final, max), the measured distance scale error vs the drawn scale error, and the measured
heading drift rate while moving vs the expected v tan(steer_bias) / L.
Usage: stage1_check_wheel_odom.py <run_dir>
"""
import math, os, re, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

d = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/wheel/odom_raw', '/wheel/odom', '/odom_combined']))
S = {'raw': [], 'odom': [], 'gt': []}
frames = {}
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
while r.has_next():
    topic, data, _ = r.read_next()
    m = deserialize_message(data, Odometry)
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    p = m.pose.pose
    row = (t, p.position.x, p.position.y, yaw(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z)
    frames.setdefault(topic, set()).add(m.header.frame_id)
    if topic == '/wheel/odom_raw':
        S['raw'].append(row)
    elif topic == '/wheel/odom':
        S['odom'].append(row)
    elif m.header.frame_id == 'odom_combined':
        S['gt'].append(row)
S = {k: np.array(v) for k, v in S.items()}
log = open(os.path.join(d, 'launch.log')).read()
mm = re.search(r'scale error ([+-][\d.]+) %, steering bias ([+-][\d.]+) deg', log)
scale_drawn, bias_drawn = float(mm.group(1)) / 100, math.radians(float(mm.group(2)))
print(f'frames: {frames}')
for k, v in S.items():
    print(f'{k}: {len(v)} messages, {v[0, 0]:.2f} .. {v[-1, 0]:.2f} s -> {len(v) / (v[-1, 0] - v[0, 0]):.2f} Hz')
print(f'drawn per-run errors (node log): scale error {100 * scale_drawn:+.3f} %, steering bias {math.degrees(bias_drawn):+.4f} deg')
gt = S['gt']
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi


def aligned(od):
    """Express odometry (own frame, starting at its first pose) in the world, anchored at the true pose at that time."""
    t0 = od[0, 0]
    g0 = np.array([np.interp(t0, gt[:, 0], gt[:, j]) for j in (1, 2)]); gy0 = np.interp(t0, gt[:, 0], np.unwrap(gt[:, 3]))
    dx, dy, dyaw = od[:, 1] - od[0, 1], od[:, 2] - od[0, 2], od[:, 3] - od[0, 3]
    rot = gy0 - od[0, 3]
    wx = g0[0] + dx * math.cos(rot) - dy * math.sin(rot)
    wy = g0[1] + dx * math.sin(rot) + dy * math.cos(rot)
    return od[:, 0], wx, wy, gy0 + dyaw


for name in ('raw', 'odom'):
    t, wx, wy, wyaw = aligned(S[name])
    gx = np.interp(t, gt[:, 0], gt[:, 1]); gy = np.interp(t, gt[:, 0], gt[:, 2]); gyaw = np.interp(t, gt[:, 0], np.unwrap(gt[:, 3]))
    e = np.hypot(wx - gx, wy - gy); he = np.degrees(wrap(wyaw - gyaw))
    dist_true = np.hypot(gx[-1] - gx[0], gy[-1] - gy[0]); dist_odom = np.hypot(wx[-1] - wx[0], wy[-1] - wy[0])
    along = (wx[-1] - gx[-1]) * math.cos(gyaw[-1]) + (wy[-1] - gy[-1]) * math.sin(gyaw[-1])
    cross = -(wx[-1] - gx[-1]) * math.sin(gyaw[-1]) + (wy[-1] - gy[-1]) * math.cos(gyaw[-1])
    print(f'{name:4s} vs truth over {t[-1] - t[0]:.1f} s, true distance {dist_true:.3f} m: position error final {e[-1]:.4f} m, '
          f'max {e.max():.4f} m (along-track {along:+.4f}, cross-track {cross:+.4f} at the end); heading error final '
          f'{he[-1]:+.3f} deg, max |.| {np.abs(he).max():.3f} deg; distance scale error {100 * (dist_odom / dist_true - 1):+.3f} %')
od = S['odom']; moving = np.abs(od[:, 4]) > 1e-3
if moving.any():
    v_mean = od[moving, 4].mean()
    yr = od[moving, 5].mean()
    print(f'noisy odometry while moving: mean v {v_mean:.4f} m/s, mean yaw rate {math.degrees(yr):+.4f} deg/s; expected from the drawn '
          f'bias v tan(bias)/L = {math.degrees(v_mean * math.tan(bias_drawn) / 0.3187):+.4f} deg/s; speed stddev about the true speed '
          f'{np.std(od[moving, 4] - np.interp(od[moving, 0], S["raw"][:, 0], S["raw"][:, 4]) * (1 + scale_drawn)):.4f} m/s (configured 0.02)')
