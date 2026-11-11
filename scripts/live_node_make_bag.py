#!/usr/bin/env python3
"""Replay bag of a closed-loop drive's live-filtered scans (docs/thesis_live_node_2026-11-07.md step 4 (b)).
ROS 2 Humble system Python. Same layout as drift_make_bags.py: <run_dir>/derived/<name> holds /scan, /odom_combined, /tf, /tf_static
with the original sim-time bag timestamps; /scan is the recorded /scan_filtered (the live node's output, topic renamed, messages
byte-identical); /tf without the live SLAM's slam_map transforms, so the replayed SLAM is the only slam_map publisher.
Usage: live_node_make_bag.py <run_dir> [<name>]      (name default live_filtered)
"""
import os, sys
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage

run = sys.argv[1]
name = sys.argv[2] if len(sys.argv) > 2 else 'live_filtered'
out = os.path.join(run, 'derived', name)
if os.path.exists(out):
    sys.exit(f'{out} exists, refusing to overwrite')
os.makedirs(os.path.dirname(out), exist_ok=True)
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(run, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
IN = ['/scan_filtered', '/odom_combined', '/tf', '/tf_static']
r.set_filter(rosbag2_py.StorageFilter(topics=IN))
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
md = {m.name: m for m in r.get_all_topics_and_types()}
if '/scan_filtered' not in md:
    sys.exit(f'{run}: no /scan_filtered in the bag')
for t in IN:
    m = md[t]
    w.create_topic(rosbag2_py.TopicMetadata(name='/scan' if t == '/scan_filtered' else t, type=m.type,
                                            serialization_format=m.serialization_format, offered_qos_profiles=m.offered_qos_profiles))
counts = dict.fromkeys(IN, 0)
n_slam = 0
while r.has_next():
    topic, data, t = r.read_next()
    if topic == '/tf':
        m = deserialize_message(data, TFMessage)
        keep = [x for x in m.transforms if x.header.frame_id != 'slam_map']
        if len(keep) != len(m.transforms):
            n_slam += len(m.transforms) - len(keep)
            if not keep:
                continue
            m.transforms = keep
            data = serialize_message(m)
    w.write('/scan' if topic == '/scan_filtered' else topic, data, t)
    counts[topic] += 1
del w
print(f'{run} {name}: wrote {out}: ' + ', '.join(f'{k} {v}' for k, v in counts.items()) + f'; slam_map transforms removed: {n_slam}')
