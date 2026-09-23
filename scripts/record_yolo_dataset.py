#!/usr/bin/env python3
"""Record one full SUV pass for the offline YOLOv8n detectability test.

Run with the SYSTEM python3 (ROS 2 Humble rclpy, OpenCV 4.5.4). Ego parked, 60 deg camera,
cross_modal_scan_filter NOT running: this records the raw camera stream only.

Writes, outside both git repos:
  <out_dir>/frames/<index>.png   every /image_raw frame, as received, BGR
  <out_dir>/frames.csv           index, png, image sim stamp, SUV x/y/yaw linearly interpolated
                                 from /crossing_vehicle/odom at that exact stamp
  <out_dir>/ego_tf_check.txt     the /tf and /tf_static transforms that carry the ego pose, so the
                                 constant spawn pose used as the ego pose can be checked against TF
  <out_dir>/odom_samples.csv     every raw /crossing_vehicle/odom sample (stamp, x, y, yaw)

Flat script, no function definitions: subscriptions use lambdas that only append to lists, and all
work happens in the loop below.  Usage: record_yolo_dataset.py <out_dir> [stop_suv_x]
"""
import sys, os, csv, math, time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

out_dir = sys.argv[1]
stop_suv_x = float(sys.argv[2]) if len(sys.argv) > 2 else -10.5
os.makedirs(os.path.join(out_dir, 'frames'), exist_ok=True)

rclpy.init()
node = Node('yolo_dataset_recorder')
images = []
odoms = []
tfs = []
node.create_subscription(Image, '/image_raw', lambda m: images.append(m), qos_profile_sensor_data)
node.create_subscription(Odometry, '/crossing_vehicle/odom', lambda m: odoms.append(m), qos_profile_sensor_data)
node.create_subscription(TFMessage, '/tf', lambda m: tfs.append(('tf', m)), 10)
node.create_subscription(TFMessage, '/tf_static', lambda m: tfs.append(('tf_static', m)), 10)

rows = []          # one per saved frame
odom_rows = []     # every odom sample, in arrival order
tf_seen = {}       # (topic, parent, child) -> (count, last translation)
saved = 0
skipped_no_odom = 0
t_start = time.time()
last_suv_x = None
print(f'recorder: writing to {out_dir}, stopping when SUV odom x <= {stop_suv_x}', flush=True)

while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)

    while odoms:
        m = odoms.pop(0)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        odom_rows.append((t, m.pose.pose.position.x, m.pose.pose.position.y, yaw))
        last_suv_x = m.pose.pose.position.x

    while tfs:
        topic, m = tfs.pop(0)
        for tr in m.transforms:
            key = (topic, tr.header.frame_id, tr.child_frame_id)
            prev = tf_seen.get(key, (0, None))
            tf_seen[key] = (prev[0] + 1,
                            (tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z))

    # save images only once an odom sample exists on each side of the image stamp, so the SUV pose
    # is always interpolated and never extrapolated
    while images:
        if len(odom_rows) < 2:
            break
        m = images[0]
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if ts < odom_rows[0][0]:
            images.pop(0)
            skipped_no_odom += 1
            continue
        if ts > odom_rows[-1][0]:
            break
        images.pop(0)
        j = 0
        while j < len(odom_rows) - 1 and odom_rows[j + 1][0] < ts:
            j += 1
        t0, x0, y0, a0 = odom_rows[j]
        t1, x1, y1, a1 = odom_rows[j + 1]
        f = 0.0 if t1 == t0 else (ts - t0) / (t1 - t0)
        sx = x0 + f * (x1 - x0)
        sy = y0 + f * (y1 - y0)
        da = a1 - a0
        while da > math.pi:
            da -= 2 * math.pi
        while da < -math.pi:
            da += 2 * math.pi
        sa = a0 + f * da
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, 3)
        bgr = arr[:, :, ::-1] if m.encoding == 'rgb8' else arr
        name = f'{saved:05d}.png'
        cv2.imwrite(os.path.join(out_dir, 'frames', name), bgr)
        rows.append((saved, name, f'{ts:.6f}', f'{sx:.6f}', f'{sy:.6f}', f'{sa:.6f}',
                     f'{t0:.6f}', f'{t1:.6f}', f'{f:.4f}'))
        saved += 1
        if saved % 100 == 0:
            print(f'  saved {saved} frames, SUV x = {sx:.2f}, wall {time.time() - t_start:.0f} s', flush=True)

    if last_suv_x is not None and last_suv_x <= stop_suv_x:
        print(f'recorder: SUV odom x {last_suv_x:.2f} <= {stop_suv_x}, stopping', flush=True)
        break
    if time.time() - t_start > 300:
        print('recorder: 300 s wall timeout, stopping', flush=True)
        break

with open(os.path.join(out_dir, 'frames.csv'), 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(['index', 'png', 'image_stamp_sim_s', 'suv_x', 'suv_y', 'suv_yaw',
                'odom_t_before', 'odom_t_after', 'interp_fraction'])
    w.writerows(rows)

with open(os.path.join(out_dir, 'odom_samples.csv'), 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(['stamp_sim_s', 'suv_x', 'suv_y', 'suv_yaw'])
    for r in odom_rows:
        w.writerow([f'{r[0]:.6f}', f'{r[1]:.6f}', f'{r[2]:.6f}', f'{r[3]:.6f}'])

with open(os.path.join(out_dir, 'ego_tf_check.txt'), 'w') as fh:
    fh.write('Ego pose used for the ground truth is the constant spawn pose from the world SDF:\n')
    fh.write('  roboworks <pose>-9.0 -0.8 0.0625 0 0 0</pose>  (ego_move:=false, so it never moves)\n')
    fh.write('Every (topic, parent, child) seen while recording, with message count and last translation:\n')
    for k in sorted(tf_seen):
        c, t = tf_seen[k]
        fh.write(f'  {k[0]:<10} {k[1]:<20} -> {k[2]:<32} count {c:<6} last xyz '
                 f'({t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f})\n')

print(f'recorder: {saved} frames saved, {skipped_no_odom} dropped before the first odom sample, '
      f'{len(odom_rows)} odom samples', flush=True)
node.destroy_node()
rclpy.shutdown()
