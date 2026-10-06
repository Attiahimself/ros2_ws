#!/usr/bin/env python3
"""Auto-label the SUV in every /image_raw frame of one recording (single class "suv", YOLO format).

ROS 2 Humble system Python (rosbag2_py). Usage: yolo_autolabel.py <run_dir with bag/> <out_root> [min_side_px] [min_vis_frac]
Writes <out_root>/<run>/images/<run>_NNNNN.png, labels/<run>_NNNNN.txt (empty file = no SUV) and meta.csv;
excluded frames go to excluded_images/ for inspection only (not part of the dataset).

Geometry (all values verified in Validations/ and docs/ unless marked):
  camera     : fx = fy = 554.3827128226441, cx = 320, cy = 240, 640 x 480, no distortion (live /camera_info,
               Validations/camera_intrinsics_check_2026-09-16.txt); camera_link = base_link + (0.570, 0, 0.070),
               identity rotation (Validations/camera_frame_tf_check_2026-09-16.txt); looks along +x_c:
               u = cx - fx * y_c / x_c (verified 2026-09-16), v = cy - fy * z_c / x_c (same pinhole, z up)
  ego pose   : /odom_combined, frame_id == "odom_combined" only (gz OdometryPublisher, world x, y, yaw)
  SUV pose   : /crossing_vehicle/odom (AckermannSteering odometry from the spawn pose 9, 0.8, yaw pi):
               world x = 9 - x_odom, y = 0.8 - y_odom, yaw = pi + yaw_odom
  heights    : both odometries are planar (z = 0 in every message); both base_links are taken at the spawn
               height z = 0.0625 on the flat ground plane (ASSUMPTION, checked against detector boxes)
  SUV box    : visual mesh suv.obj x 0.005 with visual pose (0, 0, -0.0625, yaw -pi/2), in the SUV base_link
               frame: x [-0.2036, 0.2147], y [-0.1057, 0.1113], z [-0.0632, 0.1165] (computed from all 817
               vertices); the camera and the GPU LiDAR both render this mesh
  pose time  : both poses linearly interpolated (yaw unwrapped) to the image header stamp
Box: the 12 box edges are clipped at x_c >= 0.05 m, the surviving 3D points are projected, their 2D bbox is
the full box; it is then clipped to the image. vis_frac = clipped area / full area; truncated if < 0.999.
Occlusion: rays from the camera to 27 points (3 x 3 x 3 lattice) of the SUV box are tested against the four
parked boxes (world AABBs from two_way_road_world.sdf: centres (-6,1.5), (-2,-1.5), (3,1.5), (7,-1.5), size
0.6 x 0.3 x 0.3, z 0..0.3); occ_frac = fraction of rays blocked. Walls are not tested (both vehicles are inside
the corridor, so no wall lies between them).
Filters (written to meta.csv, applied to the label files):
  status "label"      : box written; flags truncated / occluded recorded alongside
  status "too_small"  : clipped box min side < min_side_px (default 6): frame EXCLUDED (no image, no label),
                        so the dataset never shows an unlabelled SUV as background
  status "occluded"   : occ_frac == 1.0: frame EXCLUDED for the same reason
  status "sliver"     : truncated at the image edge with vis_frac < min_vis_frac (default 0.25, decided
                        2026-10-06): frame EXCLUDED for the same reason. min_vis_frac 0 keeps them (ablation)
  status "not_in_view": SUV entirely outside the image or behind the camera: negative frame (empty label)
  status "no_suv"     : recording without the SUV; frames before sim t = 0.1 s are EXCLUDED because the SUV
                        is only removed at sim ~0.003 s and may be rendered in the first frame(s)
"""
import csv, math, os, sys
import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

run_dir, out_root = sys.argv[1], sys.argv[2]
MIN_SIDE = float(sys.argv[3]) if len(sys.argv) > 3 else 6.0
MIN_VIS = float(sys.argv[4]) if len(sys.argv) > 4 else 0.25
run = os.path.basename(os.path.normpath(run_dir))
FX = FY = 554.3827128226441; CX, CY, W, H = 320.0, 240.0, 640, 480
CAM = np.array([0.570, 0.0, 0.070]); BASE_Z = 0.0625; NEAR = 0.05
BX, BY, BZ = (-0.2036, 0.2147), (-0.1057, 0.1113), (-0.0632, 0.1165)
SUV_SPAWN = (9.0, 0.8, math.pi)
PARKED = [((-6, 1.5), (0.6, 0.3, 0.3)), ((-2, -1.5), (0.6, 0.3, 0.3)), ((3, 1.5), (0.6, 0.3, 0.3)), ((7, -1.5), (0.6, 0.3, 0.3))]
AABB = [(np.array([cx_ - sx / 2, cy_ - sy / 2, 0.0]), np.array([cx_ + sx / 2, cy_ + sy / 2, sz])) for (cx_, cy_), (sx, sy, sz) in PARKED]
CORN = np.array([[x, y, z] for x in BX for y in BY for z in BZ])
EDGES = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count('1') == 1]
LAT = np.array([[x, y, z] for x in np.linspace(*BX, 3) for y in np.linspace(*BY, 3) for z in np.linspace(*BZ, 3)])


def st(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def rotz(p, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1], p[:, 2]], axis=1)


def to_world(pts_local, pose):
    x, y, yaw = pose
    return rotz(pts_local, yaw) + np.array([x, y, BASE_Z])


def world_to_cam(pw, ego):
    ex, ey, eyaw = ego
    d = pw - np.array([ex, ey, BASE_Z])
    return rotz(d, -eyaw) - CAM


def ray_blocked(o, p):
    d = p - o
    for lo, hi in AABB:
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - o) / d, (hi - o) / d
        tmin = np.nanmax(np.minimum(t1, t2)); tmax = np.nanmin(np.maximum(t1, t2))
        if tmax >= max(tmin, 0.0) and tmin < 1.0:
            return True
    return False


r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(run_dir, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/odom_combined', '/crossing_vehicle/odom']))
ego, suv = [], []
while r.has_next():
    t, d, _ = r.read_next(); m = deserialize_message(d, Odometry); p = m.pose.pose
    if t == '/odom_combined':
        if m.header.frame_id == 'odom_combined':
            ego.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
    else:
        suv.append((st(m.header), SUV_SPAWN[0] - p.position.x, SUV_SPAWN[1] - p.position.y, SUV_SPAWN[2] + yaw_of(p.orientation)))
ego, suv = np.array(ego), np.array(suv)
has_suv = len(suv) > 0
def interp(tab, t):
    return (np.interp(t, tab[:, 0], tab[:, 1]), np.interp(t, tab[:, 0], tab[:, 2]), np.interp(t, tab[:, 0], np.unwrap(tab[:, 3])))

out = os.path.join(out_root, run); os.makedirs(f'{out}/images', exist_ok=True); os.makedirs(f'{out}/labels', exist_ok=True)
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(run_dir, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/image_raw']))
rows, counts, k = [], {}, 0
while r.has_next():
    _, d, _ = r.read_next(); m = deserialize_message(d, Image); t = st(m.header)
    name = f'{run}_{k:05d}'; k += 1
    e = interp(ego, t)
    row = dict(name=name, stamp=f'{t:.3f}', ego_x=f'{e[0]:.4f}', ego_y=f'{e[1]:.4f}', ego_yaw=f'{e[2]:.5f}')
    status, box, full_area, vis, occ, rng = None, None, 0.0, 0.0, 0.0, float('nan')
    if not has_suv:
        status = 'no_suv' if t >= 0.1 else 'excluded_pre_removal'
    elif t < suv[0, 0] or t > suv[-1, 0]:
        status = 'no_suv_pose'
    else:
        s = interp(suv, t)
        row.update(suv_x=f'{s[0]:.4f}', suv_y=f'{s[1]:.4f}', suv_yaw=f'{s[2]:.5f}')
        camw = to_world(CAM[None, :], e)[0]
        rng = math.hypot(s[0] - camw[0], s[1] - camw[1])
        pc = world_to_cam(to_world(CORN, s), e)
        pts = [pc[i] for i in range(8) if pc[i, 0] >= NEAR]
        for i, j in EDGES:
            a, b = pc[i], pc[j]
            if (a[0] - NEAR) * (b[0] - NEAR) < 0:
                f = (NEAR - a[0]) / (b[0] - a[0]); pts.append(a + f * (b - a))
        if not pts:
            status = 'not_in_view'
        else:
            P = np.array(pts); u = CX - FX * P[:, 1] / P[:, 0]; v = CY - FY * P[:, 2] / P[:, 0]
            fx1, fx2, fy1, fy2 = u.min(), u.max(), v.min(), v.max()
            full_area = (fx2 - fx1) * (fy2 - fy1)
            x1, x2, y1, y2 = max(fx1, 0), min(fx2, W), max(fy1, 0), min(fy2, H)
            if x2 <= x1 or y2 <= y1:
                status = 'not_in_view'
            else:
                box = (x1, y1, x2, y2); vis = (x2 - x1) * (y2 - y1) / full_area
                o = camw; lat = to_world(LAT, s)
                occ = sum(ray_blocked(o, p) for p in lat) / len(lat)
                if min(x2 - x1, y2 - y1) < MIN_SIDE: status = 'too_small'
                elif occ >= 1.0: status = 'occluded'
                elif vis < MIN_VIS: status = 'sliver'
                else: status = 'label'
                row.update(full_u1=f'{fx1:.2f}', full_v1=f'{fy1:.2f}', full_u2=f'{fx2:.2f}', full_v2=f'{fy2:.2f}')
    counts[status] = counts.get(status, 0) + 1
    row.update(status=status, range_m='' if math.isnan(rng) else f'{rng:.3f}', vis_frac=f'{vis:.3f}', occ_frac=f'{occ:.3f}',
               truncated=int(status == 'label' and vis < 0.999), occluded=int(status == 'label' and occ > 0))
    if box: row.update(x1=f'{box[0]:.2f}', y1=f'{box[1]:.2f}', x2=f'{box[2]:.2f}', y2=f'{box[3]:.2f}', w=f'{box[2]-box[0]:.2f}', h=f'{box[3]-box[1]:.2f}')
    keep = status in ('label', 'not_in_view', 'no_suv')
    row['kept'] = int(keep)
    arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    bgr = arr[:, :, ::-1] if m.encoding == 'rgb8' else arr
    if not keep:  # kept out of the dataset, saved only for inspection
        os.makedirs(f'{out}/excluded_images', exist_ok=True); cv2.imwrite(f'{out}/excluded_images/{name}.png', bgr)
    if keep:
        cv2.imwrite(f'{out}/images/{name}.png', bgr)
        with open(f'{out}/labels/{name}.txt', 'w') as fh:
            if status == 'label':
                x1, y1, x2, y2 = box
                fh.write(f'0 {(x1 + x2) / 2 / W:.6f} {(y1 + y2) / 2 / H:.6f} {(x2 - x1) / W:.6f} {(y2 - y1) / H:.6f}\n')
    rows.append(row)
cols = ['name', 'stamp', 'status', 'kept', 'range_m', 'x1', 'y1', 'x2', 'y2', 'w', 'h', 'vis_frac', 'truncated', 'occ_frac', 'occluded',
        'full_u1', 'full_v1', 'full_u2', 'full_v2', 'ego_x', 'ego_y', 'ego_yaw', 'suv_x', 'suv_y', 'suv_yaw']
with open(f'{out}/meta.csv', 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=cols, restval=''); w.writeheader(); w.writerows(rows)
print(f'{run}: {k} frames, min_side {MIN_SIDE} px, min_vis {MIN_VIS}: ' + ', '.join(f'{a} {b}' for a, b in sorted(counts.items())) +
      f'; kept {sum(int(x["kept"]) for x in rows)}; truncated {sum(x["truncated"] for x in rows)}; occluded(partial) {sum(x["occluded"] for x in rows)}')
