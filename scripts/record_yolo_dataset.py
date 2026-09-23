#!/usr/bin/env python3
"""Record one full pass for the offline YOLOv8n / masking tests.

Run with the SYSTEM python3 (ROS 2 Humble rclpy, OpenCV 4.5.4). 60 deg camera,
cross_modal_scan_filter NOT running: this records the raw camera stream and the raw /scan.
Works with the ego parked or moving; the ego pose is logged per frame either way.

Writes, outside both git repos:
  <out_dir>/frames/<index>.png   every /image_raw frame, as received, BGR
  <out_dir>/frames.csv           index, png, image sim stamp, the SUV pose and the EGO pose both
                                 linearly interpolated to that exact stamp, and the nearest /scan
                                 (its index into scans.npz, its stamp and the image-to-scan gap)
  <out_dir>/scans.npz            ranges of every recorded /scan (float32, one row per scan), plus
                                 their stamps and the scan geometry
  <out_dir>/camera_info.json     the live /camera_info intrinsics (fx, cx, fy, cy, width, height,
                                 distortion), so the evaluation never hardcodes a focal length
  <out_dir>/ego_tf_check.txt     the /tf and /tf_static transforms seen while recording
  <out_dir>/odom_samples.csv     every raw odometry sample of both vehicles (source, stamp, x, y, yaw)

The ego pose comes from /odom_combined filtered to frame_id == "odom_combined": that topic carries
two interleaved odometries, the world pose from the world SDF's OdometryPublisher (50 Hz in sim
time) and the AckermannSteering plugin's travelled distance under frame_id "roboworks/odom" (1 Hz).
The SUV pose comes from /crossing_vehicle/odom, whose x is likewise distance travelled.

Flat script, no function definitions: subscriptions use lambdas that only append to lists, and all
work happens in the loop below.  Usage: record_yolo_dataset.py <out_dir> [idle_stop_s]
"""
import sys, os, csv, json, math, time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, LaserScan
from tf2_msgs.msg import TFMessage

out_dir = sys.argv[1]
idle_stop_s = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
EGO_FRAME = 'odom_combined'
os.makedirs(os.path.join(out_dir, 'frames'), exist_ok=True)

rclpy.init()
node = Node('yolo_dataset_recorder')
images = []
odoms = []
ego_odoms = []
scans = []
tfs = []
node.create_subscription(Image, '/image_raw', lambda m: images.append(m), qos_profile_sensor_data)
node.create_subscription(Odometry, '/crossing_vehicle/odom', lambda m: odoms.append(m), qos_profile_sensor_data)
node.create_subscription(Odometry, '/odom_combined', lambda m: ego_odoms.append(m), qos_profile_sensor_data)
node.create_subscription(LaserScan, '/scan', lambda m: scans.append(m), qos_profile_sensor_data)
cam_infos = []
node.create_subscription(CameraInfo, '/camera_info', lambda m: cam_infos.append(m), qos_profile_sensor_data)
node.create_subscription(TFMessage, '/tf', lambda m: tfs.append(('tf', m)), 10)
node.create_subscription(TFMessage, '/tf_static', lambda m: tfs.append(('tf_static', m)), 10)

rows = []          # one per saved frame
odom_rows = []     # every SUV odom sample, in arrival order
ego_rows = []      # every ego world-pose sample, in arrival order
scan_rows = []     # (stamp, ranges) for every /scan, in arrival order
scan_meta = {}     # geometry of the first scan, checked against every later one
scan_geom_changed = 0
cam_info = None    # last /camera_info seen; the evaluation reads its fx/cx instead of assuming them
cam_info_changed = 0
tf_seen = {}       # (topic, parent, child) -> (count, last translation)
saved = 0
skipped_no_odom = 0
t_start = time.time()
last_suv_x = None
print(f'recorder: writing to {out_dir}, stopping once both vehicles have been still for '
      f'{idle_stop_s} s of sim time', flush=True)

while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)

    while odoms:
        m = odoms.pop(0)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        odom_rows.append((t, m.pose.pose.position.x, m.pose.pose.position.y, yaw))
        last_suv_x = m.pose.pose.position.x

    while ego_odoms:
        m = ego_odoms.pop(0)
        if m.header.frame_id != EGO_FRAME:
            continue  # AckermannSteering's travelled distance shares this topic; not a world pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ego_rows.append((t, m.pose.pose.position.x, m.pose.pose.position.y, yaw))

    while scans:
        m = scans.pop(0)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not scan_meta:
            scan_meta.update({'angle_min': m.angle_min, 'angle_max': m.angle_max,
                              'angle_increment': m.angle_increment, 'range_min': m.range_min,
                              'range_max': m.range_max, 'scan_time': m.scan_time,
                              'frame_id': m.header.frame_id, 'n': len(m.ranges)})
        elif (m.angle_min != scan_meta['angle_min'] or m.angle_increment != scan_meta['angle_increment']
              or len(m.ranges) != scan_meta['n']):
            scan_geom_changed += 1
        scan_rows.append((t, np.asarray(m.ranges, dtype=np.float32)))

    while cam_infos:
        m = cam_infos.pop(0)
        info = {'fx': m.k[0], 'fy': m.k[4], 'cx': m.k[2], 'cy': m.k[5], 'skew': m.k[1],
                'width': m.width, 'height': m.height, 'distortion_model': m.distortion_model,
                'd': list(m.d), 'k': list(m.k), 'p': list(m.p), 'frame_id': m.header.frame_id,
                'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9}
        if cam_info and (info['fx'] != cam_info['fx'] or info['cx'] != cam_info['cx']
                         or info['width'] != cam_info['width']):
            cam_info_changed += 1
        cam_info = info

    while tfs:
        topic, m = tfs.pop(0)
        for tr in m.transforms:
            key = (topic, tr.header.frame_id, tr.child_frame_id)
            prev = tf_seen.get(key, (0, None))
            tf_seen[key] = (prev[0] + 1,
                            (tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z))

    # save images only once BOTH odometry streams bracket the image stamp, a scan has arrived and
    # the intrinsics are known, so every logged pose is interpolated and never extrapolated
    while images:
        if len(odom_rows) < 2 or len(ego_rows) < 2 or not scan_rows or cam_info is None:
            break
        m = images[0]
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if ts < odom_rows[0][0] or ts < ego_rows[0][0]:
            images.pop(0)
            skipped_no_odom += 1
            continue
        if ts > odom_rows[-1][0] or ts > ego_rows[-1][0] or ts > scan_rows[-1][0]:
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
        k = 0
        while k < len(ego_rows) - 1 and ego_rows[k + 1][0] < ts:
            k += 1
        e0, ex0, ey0, ea0 = ego_rows[k]
        e1, ex1, ey1, ea1 = ego_rows[k + 1]
        g = 0.0 if e1 == e0 else (ts - e0) / (e1 - e0)
        ex = ex0 + g * (ex1 - ex0)
        ey = ey0 + g * (ey1 - ey0)
        dea = ea1 - ea0
        while dea > math.pi:
            dea -= 2 * math.pi
        while dea < -math.pi:
            dea += 2 * math.pi
        ea = ea0 + g * dea
        si = min(range(len(scan_rows)), key=lambda i: abs(scan_rows[i][0] - ts))
        scan_dt = scan_rows[si][0] - ts
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, 3)
        bgr = arr[:, :, ::-1] if m.encoding == 'rgb8' else arr
        name = f'{saved:05d}.png'
        cv2.imwrite(os.path.join(out_dir, 'frames', name), bgr)
        rows.append((saved, name, f'{ts:.6f}', f'{sx:.6f}', f'{sy:.6f}', f'{sa:.6f}',
                     f'{ex:.6f}', f'{ey:.6f}', f'{ea:.6f}',
                     si, f'{scan_rows[si][0]:.6f}', f'{scan_dt:.6f}',
                     f'{t0:.6f}', f'{t1:.6f}', f'{f:.4f}', f'{e0:.6f}', f'{e1:.6f}', f'{g:.4f}'))
        saved += 1
        if saved % 100 == 0:
            print(f'  saved {saved} frames, SUV odom x = {sx:.2f}, ego world x = {ex:.2f}, '
                  f'wall {time.time() - t_start:.0f} s', flush=True)

    # stop once both vehicles have been still for idle_stop_s of sim time: the drivers stop
    # themselves before their walls, so a flat tail on both odometries means the pass is over
    if len(odom_rows) > 2 and len(ego_rows) > 2:
        t_now = max(odom_rows[-1][0], ego_rows[-1][0])
        suv_still = [r for r in odom_rows if r[0] >= t_now - idle_stop_s]
        ego_still = [r for r in ego_rows if r[0] >= t_now - idle_stop_s]
        if (len(suv_still) > 5 and len(ego_still) > 5
                and odom_rows[-1][0] - odom_rows[0][0] > idle_stop_s
                and max(r[1] for r in suv_still) - min(r[1] for r in suv_still) < 0.005
                and max(r[1] for r in ego_still) - min(r[1] for r in ego_still) < 0.005):
            print(f'recorder: both vehicles still for {idle_stop_s} s of sim time '
                  f'(SUV odom x {odom_rows[-1][1]:.2f}, ego world x {ego_rows[-1][1]:.2f}), stopping',
                  flush=True)
            break
    if time.time() - t_start > 300:
        print('recorder: 300 s wall timeout, stopping', flush=True)
        break

with open(os.path.join(out_dir, 'frames.csv'), 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(['index', 'png', 'image_stamp_sim_s', 'suv_x', 'suv_y', 'suv_yaw',
                'ego_x', 'ego_y', 'ego_yaw', 'scan_index', 'scan_stamp_sim_s', 'scan_minus_image_s',
                'suv_odom_t_before', 'suv_odom_t_after', 'suv_interp_fraction',
                'ego_odom_t_before', 'ego_odom_t_after', 'ego_interp_fraction'])
    w.writerows(rows)

np.savez_compressed(os.path.join(out_dir, 'scans.npz'),
                    ranges=np.stack([r[1] for r in scan_rows]) if scan_rows else np.zeros((0, 0), np.float32),
                    stamps=np.asarray([r[0] for r in scan_rows], dtype=np.float64),
                    angle_min=scan_meta.get('angle_min', 0.0),
                    angle_increment=scan_meta.get('angle_increment', 0.0),
                    range_min=scan_meta.get('range_min', 0.0),
                    range_max=scan_meta.get('range_max', 0.0),
                    frame_id=str(scan_meta.get('frame_id', '')))

with open(os.path.join(out_dir, 'odom_samples.csv'), 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(['source', 'stamp_sim_s', 'x', 'y', 'yaw'])
    for r in odom_rows:
        w.writerow(['suv_travelled'] + [f'{v:.6f}' for v in r])
    for r in ego_rows:
        w.writerow(['ego_world'] + [f'{v:.6f}' for v in r])

with open(os.path.join(out_dir, 'camera_info.json'), 'w') as fh:
    json.dump(cam_info if cam_info else {}, fh, indent=2)

with open(os.path.join(out_dir, 'ego_tf_check.txt'), 'w') as fh:
    fh.write('Ego pose used for the ground truth is the constant spawn pose from the world SDF:\n')
    fh.write('  roboworks <pose>-9.0 -0.8 0.0625 0 0 0</pose>  (ego_move:=false, so it never moves)\n')
    fh.write('Every (topic, parent, child) seen while recording, with message count and last translation:\n')
    for k in sorted(tf_seen):
        c, t = tf_seen[k]
        fh.write(f'  {k[0]:<10} {k[1]:<20} -> {k[2]:<32} count {c:<6} last xyz '
                 f'({t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f})\n')

dts = [abs(float(r[11])) for r in rows]
print(f'recorder: {saved} frames saved, {skipped_no_odom} dropped before the odometry started, '
      f'{len(odom_rows)} SUV odom samples, {len(ego_rows)} ego world-pose samples, '
      f'{len(scan_rows)} scans', flush=True)
if dts:
    dts_sorted = sorted(dts)
    print(f'recorder: |scan stamp - image stamp|: median {dts_sorted[len(dts_sorted) // 2] * 1000:.1f} ms, '
          f'max {max(dts) * 1000:.1f} ms, '
          f'{sum(1 for d in dts if d > 0.05)} frames above the node\'s 0.05 s sync slop', flush=True)
print(f'recorder: scans with changed geometry: {scan_geom_changed}', flush=True)
if cam_info:
    print(f'recorder: live /camera_info fx {cam_info["fx"]} cx {cam_info["cx"]} '
          f'{cam_info["width"]}x{cam_info["height"]}, changes during the run: {cam_info_changed}',
          flush=True)
else:
    print('recorder: NO /camera_info was received', flush=True)
node.destroy_node()
rclpy.shutdown()
