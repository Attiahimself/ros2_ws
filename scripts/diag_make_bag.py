#!/usr/bin/env python3
"""Derived replay bags for the corridor diagnosis (docs/thesis_diagnosis_2026-11-11.md, part C). ROS 2 Humble system Python.
Same layout as drift_make_bags.py: <run_dir>/derived/<cond> with /scan, /odom_combined, /tf (slam_map transforms removed),
/tf_static and the original sim-time bag timestamps; only /scan ranges change. Geometry from the TRUE pose of each scan
(extract/scans.npz: ego pose at the scan stamp, laser mount from /tf_static); world frame of the corridor.
  posts   : synthetic static along-track features. Square posts 0.2 m x 0.2 m on the inner face of both side walls (inner faces
            at y = +-1.65), centred every 2.0 m at x = -9, -7, ..., 9 (20 posts, fixed world positions; two of them stand inside
            the parked boxes at (3, 1.5) and (7, -1.5) and are mostly hidden by them). Each beam is ray-cast against the posts;
            a hit at distance p (<= the scan's range_max) gets p + N(0, 0.02) noise (numpy rng seeded with the drive seed) and
            new range = min(recorded range, noisy post range), so the SUV, walls and boxes in front of a post still occlude it.
  noaxial : the along-track-informative returns removed (set to inf): end walls (|world x| >= 9.95, inner faces at +-10.0) and the
            +-x faces of the four parked boxes (within 0.05 m of x = cx +- 0.3 and |y - cy| <= 0.15).
Usage: diag_make_bag.py <run_dir> <posts|noaxial> <seed>
"""
import array, os, re, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

run, cond, seed = sys.argv[1], sys.argv[2], int(sys.argv[3])
out = os.path.join(run, 'derived', cond)
if os.path.exists(out):
    sys.exit(f'{out} exists, refusing to overwrite')
z = np.load(os.path.join(run, 'extract', 'scans.npz'))
stamps, R = z['stamps'], z['ranges'].astype(np.float64)
N, M = R.shape
LX, LY, LW = z['laser']
ego = z['ego']
k = np.arange(M)
ang = z['angle_min'][:, None] + z['angle_inc'][:, None] * k[None, :]
ox = ego[:, 0] + np.cos(ego[:, 2]) * LX - np.sin(ego[:, 2]) * LY      # laser origin in the world, per scan
oy = ego[:, 1] + np.sin(ego[:, 2]) * LX + np.cos(ego[:, 2]) * LY
th = ego[:, 2:3] + LW + ang                                            # world beam angle, N x M
dx, dy = np.cos(th), np.sin(th)
newR = R.copy()
changed = 0
if cond == 'posts':
    xs = np.arange(-9.0, 9.0 + 1e-9, 2.0)
    P = [(x - 0.1, x + 0.1, 1.45, 1.65) for x in xs] + [(x - 0.1, x + 0.1, -1.65, -1.45) for x in xs]
    best = np.full((N, M), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        for x0, x1, y0, y1 in P:   # slab intersection of the ray origin + t * (dx, dy), t > 0
            tx0, tx1 = (x0 - ox[:, None]) / dx, (x1 - ox[:, None]) / dx
            ty0, ty1 = (y0 - oy[:, None]) / dy, (y1 - oy[:, None]) / dy
            tmin = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
            tmax = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
            hit = (tmax >= tmin) & (tmax > 0) & np.isfinite(tmin)
            t = np.where(tmin > 0, tmin, np.inf)
            best = np.where(hit & (t < best), t, best)
    rng = np.random.default_rng(seed)
    noisy = best + rng.normal(0.0, 0.02, best.shape)
    use = np.isfinite(best) & (best <= z['range_max'][:, None]) & ~(np.isfinite(R) & (R <= noisy))
    newR = np.where(use, noisy, R)
    changed = int(use.sum())
elif cond == 'noaxial':
    wx, wy = ox[:, None] + R * dx, oy[:, None] + R * dy
    fin = np.isfinite(R)
    m = fin & (np.abs(wx) >= 9.95)
    for cx, cy in [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]:
        for fx in (cx - 0.3, cx + 0.3):
            m |= fin & (np.abs(wx - fx) <= 0.05) & (np.abs(wy - cy) <= 0.15)
    newR = np.where(m, np.inf, R)
    changed = int(m.sum())
else:
    sys.exit(f'unknown cond {cond}')
newR = newR.astype(np.float32)
os.makedirs(os.path.dirname(out), exist_ok=True)
TOPICS = ['/scan', '/odom_combined', '/tf', '/tf_static']
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(run, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
for md in r.get_all_topics_and_types():
    if md.name in TOPICS:
        w.create_topic(md)
counts = dict.fromkeys(TOPICS, 0)
si = 0
while r.has_next():
    topic, data, t = r.read_next()
    if topic == '/tf':
        m_ = deserialize_message(data, TFMessage)
        keep = [x for x in m_.transforms if x.header.frame_id != 'slam_map']
        if len(keep) != len(m_.transforms):
            if not keep:
                continue
            m_.transforms = keep
            data = serialize_message(m_)
    elif topic == '/scan':
        m_ = deserialize_message(data, LaserScan)
        st = m_.header.stamp.sec + m_.header.stamp.nanosec * 1e-9
        if abs(stamps[si] - st) > 1e-6:
            sys.exit(f'scan {si}: bag stamp {st} != extract stamp {stamps[si]}')
        m_.ranges = array.array('f', newR[si, :len(m_.ranges)].tobytes())
        data = serialize_message(m_)
        si += 1
    w.write(topic, data, t)
    counts[topic] += 1
del w
print(f'{run} {cond}: wrote {out}: ' + ', '.join(f'{k_} {v}' for k_, v in counts.items()) + f'; returns changed: {changed}')
