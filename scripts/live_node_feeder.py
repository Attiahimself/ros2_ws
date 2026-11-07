#!/usr/bin/env python3
"""Feeds one recorded drive to the live scan filter node (equivalence test, docs/thesis_live_node_2026-11-07.md step 2).
ROS 2 Humble system Python. The bags hold no images (step 0 e), so this script plays, in recorded order on the recorded sim-time
line and at <rate> x real time: /clock, /tf, /tf_static (transient local) and /scan from <run_dir>/bag, plus every saved frame
of frames_<cam>/ (frames.csv rows with saved = 1) as sensor_msgs/Image on /<cam>/image_raw at its recorded img_stamp
(PNG BGR flipped back to rgb8, the live gz encoding; frame_id <cam>_link, the gz_frame_id), each with a /<cam>/camera_info
(1280 x 960, fx = fy = 369.50416564941406, cx 640, cy 480, plumb_bob, D = 0: the values of the offline pipeline).
Before the drive, one all-black warm-up frame per camera stamped -1000 s (never usable: |offset| > max_frame_age). Only the scan-paired frames exist, so the node can only choose among them (frame pairing at full camera rate is not tested here).
Every /scan_filtered received is kept and saved to <out_npz> (stamps, ranges) with the publish lag of this feeder
(actual minus scheduled wall time) per message.
Usage: live_node_feeder.py <run_dir> <rate> <out_npz> [<max_scans>]
"""
import array, csv, os, sys, time
import cv2
import numpy as np
import rclpy
import rosbag2_py
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_msgs.msg import TFMessage

run, rate, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
max_scans = int(sys.argv[4]) if len(sys.argv) > 4 else 10 ** 9
CAMS = ['camera_front', 'camera_rear']
W, H, FX, CX, CY = 1280, 960, 369.50416564941406, 640.0, 480.0

events = []   # (sim time, order, kind, payload)
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(run, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
PLAY = os.environ.get('FEED_TOPICS', '/clock /tf /tf_static /scan').split()   # bag topics to play (default all four)
r.set_filter(rosbag2_py.StorageFilter(topics=PLAY))
n_scan = 0
static = []
while r.has_next():
    tp, data, t = r.read_next()
    if tp == '/tf_static':
        static.append(deserialize_message(data, TFMessage))
        continue
    if tp == '/scan':
        n_scan += 1
        if n_scan > max_scans:
            continue
    events.append((t * 1e-9, len(events), tp, data))
t_last_scan = max(e[0] for e in events if e[2] == '/scan')
events = [e for e in events if e[0] <= t_last_scan + 0.2]   # nothing past the last played scan (max_scans)
for row in csv.DictReader(open(os.path.join(run, 'frames.csv'))):
    if row['saved'] == '1' and float(row['img_stamp']) <= t_last_scan + 0.1:
        events.append((float(row['img_stamp']), len(events), 'frame', (row['cam'], int(row['scan_index']), float(row['img_stamp']))))
events.sort()

rclpy.init()
node = rclpy.create_node('live_node_feeder')
pub = {'/clock': node.create_publisher(Clock, '/clock', 10), '/tf': node.create_publisher(TFMessage, '/tf', 100),
       '/scan': node.create_publisher(LaserScan, '/scan', 10)}
pub_static = node.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                                      reliability=ReliabilityPolicy.RELIABLE))
pub_img = {c: node.create_publisher(Image, f'/{c}/image_raw', 10) for c in CAMS}
pub_info = {c: node.create_publisher(CameraInfo, f'/{c}/camera_info', 10) for c in CAMS}
msg_type = {'/clock': Clock, '/tf': TFMessage, '/scan': LaserScan}
events = [(t, o, k, deserialize_message(p, msg_type[k]) if k in msg_type else p) for t, o, k, p in events]   # once, before playing
got = []


def on_filtered(m):
    got.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.array(m.ranges, dtype=np.float32), time.perf_counter()))


node.create_subscription(LaserScan, '/scan_filtered', on_filtered, 100)
merged = TFMessage(transforms=[x for m in static for x in m.transforms])
pub_static.publish(merged)
# warm-up: the first large message on a new image topic arrived late in the smoke test (scan 0 left without frames); one image +
# camera_info per camera stamped -1000 s (never within max_frame_age of a scan) opens each connection before the drive starts
for c in CAMS:
    w = Image(height=H, width=W, encoding='rgb8', is_bigendian=0, step=W * 3)
    w.header.stamp.sec, w.header.frame_id = -1000, f'{c}_link'
    w.data = array.array('B', bytes(W * H * 3))
    wi = CameraInfo(width=W, height=H, distortion_model='plumb_bob', d=[0.0] * 5, k=[FX, 0.0, CX, 0.0, FX, CY, 0.0, 0.0, 1.0],
                    r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], p=[FX, 0.0, CX, 0.0, 0.0, FX, CY, 0.0, 0.0, 0.0, 1.0, 0.0])
    wi.header = w.header
    pub_info[c].publish(wi)
    pub_img[c].publish(w)
print(f'{run}: {sum(1 for e in events if e[2] == "/scan")} scans, {sum(1 for e in events if e[2] == "frame")} frames, rate {rate}; '
      f'/tf_static {len(merged.transforms)} transforms; waiting 3 s for the node', flush=True)
t_end = time.perf_counter() + 3.0
while time.perf_counter() < t_end:
    rclpy.spin_once(node, timeout_sec=0.05)
t0_sim, t0_wall = events[0][0], time.perf_counter() + 0.5
lags = []
frame_idx = [j for j, e in enumerate(events) if e[2] == 'frame']
pre, cache = 0, {}
for i, (ts, _, kind, payload) in enumerate(events):
    target = t0_wall + (ts - t0_sim) / rate
    while True:
        dt = target - time.perf_counter()
        if dt <= 0:
            break
        # idle: decode the next frames of the coming second ahead of time (a decode at publish time delays everything after it)
        while pre < len(frame_idx) and (frame_idx[pre] <= i or events[frame_idx[pre]][0] < ts + rate * 1.0) and dt > 0.02:
            j = frame_idx[pre]
            if j >= i:
                c_, k_, _ = events[j][3]
                bgr = cv2.imread(os.path.join(run, f'frames_{c_}', f'{k_:05d}.png'), cv2.IMREAD_UNCHANGED)
                cache[j] = array.array('B', np.ascontiguousarray(bgr[:, :, ::-1]).tobytes())   # array.array: no per-byte check
            pre += 1
            dt = target - time.perf_counter()
        if dt > 0:
            rclpy.spin_once(node, timeout_sec=min(dt, 0.002))
    if kind == 'frame':
        cam, k, st = payload
        if i not in cache:
            bgr = cv2.imread(os.path.join(run, f'frames_{cam}', f'{k:05d}.png'), cv2.IMREAD_UNCHANGED)
            cache[i] = array.array('B', np.ascontiguousarray(bgr[:, :, ::-1]).tobytes())
        rgb = cache.pop(i)
    if kind == 'frame':
        im = Image(height=bgr.shape[0], width=bgr.shape[1], encoding='rgb8', is_bigendian=0, step=bgr.shape[1] * 3)
        im.header.stamp.sec, im.header.stamp.nanosec = int(st), int(round((st - int(st)) * 1e9))
        if im.header.stamp.nanosec >= 10 ** 9:
            im.header.stamp.sec, im.header.stamp.nanosec = im.header.stamp.sec + 1, im.header.stamp.nanosec - 10 ** 9
        im.header.frame_id = f'{cam}_link'
        im.data = rgb
        ci = CameraInfo(width=W, height=H, distortion_model='plumb_bob', d=[0.0] * 5,
                        k=[FX, 0.0, CX, 0.0, FX, CY, 0.0, 0.0, 1.0], r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                        p=[FX, 0.0, CX, 0.0, 0.0, FX, CY, 0.0, 0.0, 0.0, 1.0, 0.0])
        ci.header = im.header
        pub_info[cam].publish(ci)
        pub_img[cam].publish(im)
    else:
        pub[kind].publish(payload)
    if kind in ('frame', '/scan'):
        lags.append((ts, kind, time.perf_counter() - target))
t_end = time.perf_counter() + 3.0
while time.perf_counter() < t_end:
    rclpy.spin_once(node, timeout_sec=0.05)
lg = np.array([x[2] for x in lags])
np.savez_compressed(out, stamps=np.array([g[0] for g in got]), ranges=np.array([g[1] for g in got]) if got else np.zeros((0, 0)),
                    recv_wall=np.array([g[2] for g in got]), lag=lg, lag_kind=np.array([x[1] for x in lags]))
for kd in ('/scan', 'frame'):
    v = np.array([x[2] for x in lags if x[1] == kd])
    print(f'  lag {kd}: median {1000 * np.median(v):.1f} ms, p95 {1000 * np.percentile(v, 95):.1f} ms, max {1000 * v.max():.1f} ms', flush=True)
print(f'saved {out}: /scan_filtered received {len(got)}; feeder publish lag (actual - scheduled) median {1000 * np.median(lg):.1f} ms, '
      f'p95 {1000 * np.percentile(lg, 95):.1f} ms, max {1000 * lg.max():.1f} ms', flush=True)
node.destroy_node()
rclpy.try_shutdown()
