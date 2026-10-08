#!/usr/bin/env python3
"""Stage 1 IMU check from a recording of a PARKED ego (true angular velocity 0, true specific force (0, 0, +g)).
ROS 2 Humble system Python. Reports: message rate (header stamps), frame_id, orientation field and its covariance
(orientation output must be off), per axis: mean (= bias for a static robot; accel z minus g), stddev about the mean,
and the configured values for comparison. Bias random walk over the record: mean of the first vs the last 10 s.
Configured (model.sdf, BMI088 class at 200 Hz): gyro stddev 3.46e-3 rad/s, bias_stddev 8.7e-4 rad/s; accel stddev
0.0222 (x, y) / 0.0264 (z) m/s^2, bias_stddev 0.02 m/s^2.
Usage: stage1_check_imu.py <bag_dir>
"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/imu']))
t, w, a, frames, ori, ocov = [], [], [], set(), set(), set()
while r.has_next():
    _, d, _ = r.read_next()
    m = deserialize_message(d, Imu)
    t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    w.append((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
    a.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
    frames.add(m.header.frame_id)
    ori.add(tuple(round(v, 6) for v in (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)))
    ocov.add(round(m.orientation_covariance[0], 6))
t, w, a = np.array(t), np.array(w), np.array(a)
dt = np.diff(t)
print(f'/imu messages {len(t)}, stamps {t[0]:.3f} .. {t[-1]:.3f} s sim -> rate {len(t) / (t[-1] - t[0]):.2f} Hz; '
      f'median dt {np.median(dt) * 1e3:.2f} ms, max dt {dt.max() * 1e3:.2f} ms')
print(f'frame_id {frames}; distinct orientation values {len(ori)} (first {sorted(ori)[0]}); orientation_covariance[0] {ocov}')
g = 9.80665
for name, X, sd_cfg, b_cfg, sub in (('gyro', w, (3.46e-3,) * 3, 8.7e-4, (0, 0, 0)),
                                    ('accel', a, (0.0222, 0.0222, 0.0264), 0.02, (0, 0, g))):
    for k, ax in enumerate('xyz'):
        x = X[:, k] - sub[k]
        early, late = x[t < t[0] + 10].mean(), x[t > t[-1] - 10].mean()
        print(f'  {name} {ax}: mean (bias) {x.mean():+.5f}  stddev {x.std():.5f} (configured {sd_cfg[k]:.5f}, ratio '
              f'{x.std() / sd_cfg[k]:.3f})  bias_stddev configured {b_cfg}  | first-10 s mean {early:+.5f}, last-10 s mean {late:+.5f}')
