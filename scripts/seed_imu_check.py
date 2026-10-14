#!/usr/bin/env python3
"""Seed check for the IMU noise model's per-run biases on parked-ego recordings (ROS 2 Humble system Python).
Per run: mean /imu angular velocity and linear acceleration per axis over the whole recording (with a parked ego
the gyro mean is the bias plus averaged white noise; SE = 0.00346 / sqrt(n)). Per pair of runs, over samples with
the same header stamp: the LEADING run of bit-identical samples (from the first common stamp) and the identical
count after it. A sample is truth + per-run bias + white noise, so identical leading samples (same truth: ego at
rest) mean the per-run biases drawn at sensor load are identical; the white noise diverges once another sensor (the
GPU LiDAR, from ~0.1 s) draws from the shared gz random generator in its own thread.
Usage: seed_imu_check.py <label>=<run_dir> [...]
"""
import os, sys, itertools
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

R = {}
for arg in sys.argv[1:]:
    lab, d = arg.split('=', 1)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/imu']))
    s = {}
    while r.has_next():
        m = deserialize_message(r.read_next()[1], Imu)
        a, l = m.angular_velocity, m.linear_acceleration
        s[(m.header.stamp.sec, m.header.stamp.nanosec)] = (a.x, a.y, a.z, l.x, l.y, l.z)
    R[lab] = s
    A = np.array(list(s.values()))
    print(f'{lab:14s}: {len(A)} samples | gyro mean x,y,z ' + ' '.join(f'{v:+.6f}' for v in A[:, :3].mean(0)) +
          f' rad/s (SE {0.00346 / np.sqrt(len(A)):.6f}) | accel mean x,y,z ' + ' '.join(f'{v:+.4f}' for v in A[:, 3:].mean(0)))
for p, q in itertools.combinations(R, 2):
    common = sorted(set(R[p]) & set(R[q]))
    A = np.array([R[p][k] for k in common]); B = np.array([R[q][k] for k in common])
    same = np.all(A == B, axis=1)
    lead = int(np.argmin(same)) if not same.all() else len(same)
    t = lambda k: k[0] + k[1] * 1e-9
    print(f'{p} vs {q}: {len(common)} common stamps from {t(common[0]):.3f} s; leading bit-identical samples {lead}' +
          (f' (to {t(common[lead - 1]):.3f} s)' if lead else '') + f', identical after that {int(same[lead:].sum())}; '
          f'gyro mean diff ' + ' '.join(f'{v:+.6f}' for v in (A[:, :3] - B[:, :3]).mean(0)))
