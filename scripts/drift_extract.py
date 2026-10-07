#!/usr/bin/env python3
"""Extract one drift-experiment recording into the per-scan arrays the offline masking needs.

Runs with the ROS 2 Humble system Python (rosbag2_py). Reads <run_dir>/bag and writes <run_dir>/extract/:
  scans.npz        per /scan message, in bag order: header stamp, ranges, angle_min/increment,
                   range_min/max, ego world pose (x, y, yaw) and SUV world pose linearly interpolated to the
                   scan stamp, the paired camera frame (nearest /image_raw header stamp, kept only when
                   |dt| <= 0.05 s, the node's ApproximateTimeSynchronizer slop) and the SUV-band count
  frames/NNNNN.png the paired frames only, BGR (rgb8 is flipped, as in record_yolo_dataset.py)
  camera_info.json the first /camera_info (fx, cx, width, height, distortion)

Ego pose: /odom_combined messages with frame_id odom_combined only (the gz OdometryPublisher, world
coordinates); the AckermannSteering odometry interleaved on the same topic is skipped.
SUV pose: /crossing_vehicle/odom is the SUV's AckermannSteering odometry in its own frame, which starts at
the world spawn pose (9, 0.8, yaw pi), so world x = 9 - odom_x, world y = 0.8 - odom_y, yaw = pi + odom_yaw.
It is NaN in no-SUV recordings.
Stage 2 recordings (with <run_dir>/gt_pose.csv, scripts/stage2_gt_pose_logger.py): the SUV track is the
TRUE world pose of crossing_vehicle from that file instead (the SUV is placed at a per-recording start pose,
so the spawn-based odometry conversion does not apply); NaN once the SUV has been removed (no-SUV runs).
The ego stays on /odom_combined, which matched the true pose to 0.005 mm on every Stage 2 recording.
SUV-band count: the same rule as drift_scan_band_check.py (finite returns in world y [0.5, 1.1],
x (-9.8, 9.8)), recomputed here from the bag so the check applies to exactly the data used downstream.
Usage: drift_extract.py <run_dir>
"""
import json, math, os, sys
import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, LaserScan

run = sys.argv[1]
out = os.path.join(run, 'extract')
os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
SLOP = 0.05
SUV_SPAWN = (9.0, 0.8, math.pi)


def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def reader(topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(run, 'bag'), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r


# pass 1: everything except image payloads
scans, ego, suv, img_t, cam = [], [], [], [], None
skipped_odom = 0
r = reader(['/scan', '/odom_combined', '/crossing_vehicle/odom', '/image_raw', '/camera_info'])
while r.has_next():
    topic, data, _ = r.read_next()
    if topic == '/scan':
        m = deserialize_message(data, LaserScan)
        scans.append((st(m.header), np.array(m.ranges, dtype=np.float32), m.angle_min, m.angle_increment,
                      m.range_min, m.range_max))
    elif topic == '/odom_combined':
        m = deserialize_message(data, Odometry)
        if m.header.frame_id != 'odom_combined':
            skipped_odom += 1
            continue
        p = m.pose.pose
        ego.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x))
    elif topic == '/crossing_vehicle/odom':
        m = deserialize_message(data, Odometry)
        p = m.pose.pose
        suv.append((st(m.header), SUV_SPAWN[0] - p.position.x, SUV_SPAWN[1] - p.position.y,
                    SUV_SPAWN[2] + yaw_of(p.orientation)))
    elif topic == '/image_raw':
        # header only; payload is read in pass 2
        m = deserialize_message(data, Image)
        img_t.append(st(m.header))
    elif topic == '/camera_info' and cam is None:
        m = deserialize_message(data, CameraInfo)
        cam = {'fx': m.k[0], 'cx': m.k[2], 'fy': m.k[4], 'cy': m.k[5], 'width': m.width, 'height': m.height,
               'distortion_model': m.distortion_model, 'd': list(m.d)}

GT = os.path.join(run, 'gt_pose.csv')
if os.path.exists(GT):
    suv = []
    for line in open(GT).readlines()[1:]:
        t, nm, x, y, z, qx, qy, qz, qw = line.strip().split(',')
        if nm == 'crossing_vehicle':
            qx, qy, qz, qw = map(float, (qx, qy, qz, qw))
            suv.append((float(t), float(x), float(y), math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
    print(f'SUV track from {GT} (true pose): {len(suv)} poses')
ego = np.array(ego)
img_t = np.array(img_t)
N = len(scans)
stamps = np.array([s[0] for s in scans])


def interp_pose(tab, t):
    if len(tab) == 0:
        return np.full((len(t), 3), np.nan)
    yaw = np.unwrap(tab[:, 3])
    return np.stack([np.interp(t, tab[:, 0], tab[:, 1]), np.interp(t, tab[:, 0], tab[:, 2]),
                     np.interp(t, tab[:, 0], yaw)], axis=1)


suv = np.array(suv) if suv else np.zeros((0, 4))
ego_at = interp_pose(ego, stamps)
suv_at = interp_pose(suv, stamps)
# SUV odometry only covers its own publishing span; outside it the pose is undefined
if len(suv):
    outside = (stamps < suv[0, 0]) | (stamps > suv[-1, 0])
    suv_at[outside] = np.nan

img_idx = np.full(N, -1)
img_dt = np.full(N, np.nan)
for i, t in enumerate(stamps):
    if len(img_t):
        j = int(np.argmin(np.abs(img_t - t)))
        img_dt[i] = img_t[j] - t
        if abs(img_dt[i]) <= SLOP:
            img_idx[i] = j

# pass 2: decode the paired frames only
need = {j: i for i, j in enumerate(img_idx) if j >= 0}
k = 0
r = reader(['/image_raw'])
while r.has_next():
    _, data, _ = r.read_next()
    if k in need:
        m = deserialize_message(data, Image)
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, -1)
        bgr = arr[:, :, ::-1] if m.encoding == 'rgb8' else arr
        cv2.imwrite(os.path.join(out, 'frames', f'{need[k]:05d}.png'), bgr)
        enc = m.encoding
    k += 1

# SUV-band check, same rule as drift_scan_band_check.py
M = max(len(s[1]) for s in scans)
ranges = np.full((N, M), np.inf, dtype=np.float32)
band = np.zeros(N, dtype=int)
for i, (t, rg, a0, da, rmin, rmax) in enumerate(scans):
    ranges[i, :len(rg)] = rg
    a = ego_at[i, 2] + a0 + da * np.arange(len(rg))
    ok = np.isfinite(rg) & (rg >= rmin) & (rg <= rmax)
    wx = ego_at[i, 0] + rg * np.cos(a)
    wy = ego_at[i, 1] + rg * np.sin(a)
    band[i] = int(np.sum(ok & (wy >= 0.5) & (wy <= 1.1) & (wx > -9.8) & (wx < 9.8)))

a0s = {round(s[2], 9) for s in scans}
das = {round(s[3], 12) for s in scans}
np.savez_compressed(os.path.join(out, 'scans.npz'), stamps=stamps, ranges=ranges,
                    angle_min=np.array([s[2] for s in scans]), angle_inc=np.array([s[3] for s in scans]),
                    range_min=np.array([s[4] for s in scans]), range_max=np.array([s[5] for s in scans]),
                    ego=ego_at, suv=suv_at, img_idx=img_idx, img_dt=img_dt, band=band,
                    ego_track=ego, suv_track=suv)
json.dump(cam, open(os.path.join(out, 'camera_info.json'), 'w'), indent=1)

print(f'run {run}')
print(f'/scan {N} (stamps {stamps[0]:.3f} .. {stamps[-1]:.3f}), beams per scan {M}, angle_min set {a0s}, '
      f'increment set {das}')
print(f'/odom_combined used {len(ego)} (frame odom_combined), skipped {skipped_odom} of other frame_id')
print(f'/crossing_vehicle/odom {len(suv)}' + (f', world x {suv[0,1]:.3f} -> {suv[-1,1]:.3f}, '
      f'world y {suv[:,2].min():.3f}..{suv[:,2].max():.3f}' if len(suv) else ' (none: no SUV in this run)'))
print(f'/image_raw {len(img_t)}; scans with a frame within {SLOP} s: {int(np.sum(img_idx >= 0))}, without: '
      f'{int(np.sum(img_idx < 0))}; |dt| max over paired {np.nanmax(np.abs(img_dt[img_idx >= 0])) * 1000:.1f} ms; '
      f'frames written {len(need)} (encoding {enc if need else "-"})')
print(f'camera_info: {cam}')
print(f'SUV-band returns from the bag: total {int(band.sum())}, scans with any {int(np.sum(band > 0))}')
