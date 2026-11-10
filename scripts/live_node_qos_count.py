#!/usr/bin/env python3
"""Counts the camera frames one process receives on /camera_front/image_raw and /camera_rear/image_raw, once with sensor-data QoS
(best effort, depth 5: what scan_filter_node.py uses) and once with a reliable depth-10 subscription, while live_node_feeder.py
plays a drive (docs/thesis_live_node_2026-11-07.md step 2: were frames lost in transport?). Stops after <seconds> s of wall
time; prints received counts and the stamps the best-effort subscription missed but the reliable one got.
Variant (2026-11-10): both (default, the 2026-11-07 check), best_effort or reliable: only that subscription per camera.
Usage: live_node_qos_count.py <seconds> <out_txt> [both|best_effort|reliable]
"""
import sys, time
from functools import partial
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

dur, out = float(sys.argv[1]), sys.argv[2]
variant = sys.argv[3] if len(sys.argv) > 3 else 'both'
QS = ('best_effort', 'reliable') if variant == 'both' else (variant,)
rclpy.init()
node = rclpy.create_node('qos_count')
got = {(c, q): set() for c in ('camera_front', 'camera_rear') for q in QS}


def on_img(key, m):
    got[key].add(round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 6))


for c in ('camera_front', 'camera_rear'):
    if 'best_effort' in QS:
        node.create_subscription(Image, f'/{c}/image_raw', partial(on_img, (c, 'best_effort')), qos_profile_sensor_data)
    if 'reliable' in QS:
        node.create_subscription(Image, f'/{c}/image_raw', partial(on_img, (c, 'reliable')), QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
t_end = time.time() + dur
while time.time() < t_end:
    rclpy.spin_once(node, timeout_sec=0.05)
with open(out, 'w') as f:
    for c in ('camera_front', 'camera_rear'):
        if variant == 'both':
            be, rel = got[(c, 'best_effort')], got[(c, 'reliable')]
            line = f'{c}: received best_effort {len(be)}, reliable {len(rel)}; missed by best_effort only {sorted(rel - be)}; missed by reliable only {sorted(be - rel)}'
        else:
            line = f'{c}: received {variant} {len(got[(c, variant)])}: {sorted(got[(c, variant)])}'
        print(line); f.write(line + '\n')
node.destroy_node()
rclpy.try_shutdown()
