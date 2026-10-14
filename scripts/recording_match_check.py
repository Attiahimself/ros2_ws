#!/usr/bin/env python3
"""Do the per-run odometry errors of a new recording set match an existing set with the same seeds?
ROS 2 Humble system Python. Per seed S, new set N (<new_root>/s<S>_suv, _nosuv) vs old set O (<old_root>/...):
  wheel   : drawn scale error and steering bias (launch.log) - N suv, N nosuv, O suv must be equal
  IMU     : N suv vs N nosuv: leading bit-identical samples (> 0 proves equal load-time biases);
            N suv vs O suv: leading identical samples, and the per-axis mean differences of the accelerometer (bias sd
            0.02 m/s^2) and of the gyro x, y (bias sd 8.7e-4 rad/s; x, y carry no driving motion in 2D); a different
            seed differs by ~1e-3 rad/s (seed 101 vs 102)
  EKF     : EKF RMS error (loc_score.py, live bag) N suv, O suv
Usage: recording_match_check.py <new_root> <old_root> <seed> [<seed> ...]
"""
import os, re, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

new, old, seeds = sys.argv[1], sys.argv[2], [int(s) for s in sys.argv[3:]]


def imu(d):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/imu']))
    s = {}
    while r.has_next():
        m = deserialize_message(r.read_next()[1], Imu); a, l = m.angular_velocity, m.linear_acceleration
        s[(m.header.stamp.sec, m.header.stamp.nanosec)] = (a.x, a.y, a.z, l.x, l.y, l.z)
    return s


def lead(a, b):
    common = sorted(set(a) & set(b))
    same = [a[k] == b[k] for k in common]
    return next((i for i, x in enumerate(same) if not x), len(same))


def drawn(d):
    g = re.search(r'scale error ([-+\d.]+) %, steering bias ([-+\d.]+) deg', open(os.path.join(d, 'launch.log')).read())
    return (float(g.group(1)), float(g.group(2)))


print('seed | wheel drawn N suv / N nosuv / O suv | IMU lead N suv-nosuv, N-O suv | N-O suv mean diff: gyro x, y (rad/s) '
      'accel x, y, z (m/s^2) | EKF RMS N, O (m)')
G, A, E = [], [], []
for s in seeds:
    ns, nn, os_ = (os.path.join(new, f's{s}_suv'), os.path.join(new, f's{s}_nosuv'), os.path.join(old, f's{s}_suv'))
    dw = [drawn(d) for d in (ns, nn, os_)]
    a, b, c = imu(ns), imu(nn), imu(os_)
    ma = np.array(list(a.values())).mean(0); mc = np.array(list(c.values())).mean(0)
    d = ma - mc
    en, eo = L.score(L.load(ns))['ekf']['rms'], L.score(L.load(os_))['ekf']['rms']
    G.append(d[:2]); A.append(d[3:]); E.append((en, eo))
    print(f'{s:4d} | {dw[0]} {"=" if dw[0] == dw[1] == dw[2] else "DIFFERENT"} | {lead(a, b):4d} {lead(a, c):4d} | '
          f'{d[0]:+.6f} {d[1]:+.6f} | {d[3]:+.4f} {d[4]:+.4f} {d[5]:+.4f} | {en:.4f} {eo:.4f}')
G, A, E = np.abs(np.array(G)), np.abs(np.array(A)), np.array(E)
print(f'max |gyro x, y mean diff| {G.max():.6f} rad/s (median {np.median(G):.6f}); max |accel mean diff| {A.max():.4f} m/s^2 '
      f'(median {np.median(A):.4f}); EKF RMS N vs O: Pearson r {np.corrcoef(E[:, 0], E[:, 1])[0, 1]:.4f}, mean |diff| '
      f'{np.abs(E[:, 0] - E[:, 1]).mean():.4f} m, max {np.abs(E[:, 0] - E[:, 1]).max():.4f} m')
