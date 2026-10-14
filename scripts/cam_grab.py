#!/usr/bin/env python3
"""One-shot frame grab: waits for the N-th frame (default 4, so frames rendered before a teleport are skipped) from
each camera topic prefix, saves it as PNG (BGR) to <out_prefix>_<cam>.png and prints its header stamp.
Usage: cam_grab.py <out_prefix> <cam> [<cam> ...]
"""
import sys
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

N = 4
rclpy.init()
n = Node('cam_grab')
out, cams = sys.argv[1], sys.argv[2:]
count, done = {c: 0 for c in cams}, {}


def cb(c, m):
    if c in done:
        return
    count[c] += 1
    if count[c] == N:
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, -1)
        cv2.imwrite(f'{out}_{c}.png', arr[:, :, ::-1] if m.encoding == 'rgb8' else arr)
        done[c] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


for c in cams:
    n.create_subscription(Image, f'/{c}/image_raw', lambda m, c=c: cb(c, m), 5)
while rclpy.ok() and len(done) < len(cams):
    rclpy.spin_once(n, timeout_sec=0.5)
print(' '.join(f'{c} {done[c]:.3f}' for c in cams), flush=True)
n.destroy_node(); rclpy.try_shutdown()
