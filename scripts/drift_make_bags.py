#!/usr/bin/env python3
"""Write one replay bag per condition from a drift-experiment recording.

ROS 2 Humble system Python. Every derived bag has the SAME topics, copied message for message with the
original sim-time bag timestamps and topic QoS metadata: /scan, /odom_combined, /tf, /tf_static. The
only difference between conditions is /scan: masked returns are set to inf, exactly what
cross_modal_scan_filter.py publishes. Camera topics are left out of every condition (SLAM does not use
them), so the replay load is identical across conditions.
  raw      : /scan unchanged
  yolo, oracle_a, oracle_b : boolean per-scan masks from <run_dir>/extract/masks.npz (drift_masks.py)
  any other cond : with --masks <npz>, the boolean mask stored under that cond's name in <npz> (e.g. the
                   Stage 4 YOLO-FT condition, kept out of masks.npz so the drift experiment's file is untouched)
/tf without SLAM (generalised 2026-10-14): realistic-stack drives run SLAM Toolbox live, so their /tf carries
slam_map -> odom. Every transform whose parent is slam_map is removed (a /tf message left empty is dropped), so
the replayed SLAM is the only slam_map publisher; the EKF's odom -> base_link and everything else stay. Old
drift recordings have no slam_map transform and are copied as before.
Usage: drift_make_bags.py <run_dir> [--masks <npz>] <cond> [<cond> ...]
"""
import os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

run, conds = sys.argv[1], sys.argv[2:]
mask_file = os.path.join(run, 'extract', 'masks.npz')
if conds[:1] == ['--masks']:
    mask_file, conds = conds[1], conds[2:]
TOPICS = ['/scan', '/odom_combined', '/tf', '/tf_static']
masks = None
if any(c != 'raw' for c in conds):
    masks = np.load(mask_file)
    mstamps = masks['stamps']

for cond in conds:
    out = os.path.join(run, 'derived', cond)
    if os.path.exists(out):
        sys.exit(f'{out} exists, refusing to overwrite')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(run, 'bag'), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for md in r.get_all_topics_and_types():
        if md.name in TOPICS:
            w.create_topic(md)
    counts = dict.fromkeys(TOPICS, 0)
    si = n_masked = n_slam_tf = n_tf_dropped = 0
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == '/tf':
            m = deserialize_message(data, TFMessage)
            keep = [x for x in m.transforms if x.header.frame_id != 'slam_map']
            if len(keep) != len(m.transforms):
                n_slam_tf += len(m.transforms) - len(keep)
                if not keep:
                    n_tf_dropped += 1
                    continue
                m.transforms = keep
                data = serialize_message(m)
        elif topic == '/scan':
            if cond != 'raw':
                m = deserialize_message(data, LaserScan)
                stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                if abs(mstamps[si] - stamp) > 1e-6:
                    sys.exit(f'scan {si}: bag stamp {stamp} != mask stamp {mstamps[si]}')
                idx = np.nonzero(masks[cond][si])[0]
                if len(idx):
                    rg = list(m.ranges)
                    for i in idx:
                        rg[int(i)] = float('inf')
                    m.ranges = rg
                    n_masked += len(idx)
                data = serialize_message(m)
            si += 1
        w.write(topic, data, t)
        counts[topic] += 1
    del w
    print(f'{run} {cond}: wrote {out}: ' + ', '.join(f'{k} {v}' for k, v in counts.items()) +
          f'; returns set to inf: {n_masked}; slam_map transforms removed from /tf: {n_slam_tf} '
          f'({n_tf_dropped} /tf messages dropped as empty)')
