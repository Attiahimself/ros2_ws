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
  poses, recordings WITH <run_dir>/gt_pose.csv (Stage 2, stage2_gt_pose_logger.py): true world poses of both
               vehicles from Gazebo (x, y, yaw, and z, which must be 0.0625 +- 1 mm or the run is refused).
               Per frame the odometry-derived poses are computed too and their difference to the truth is
               written to meta.csv (odom_dx/dy/dyaw for the SUV, from x0 - x_odom, y0 - y_odom, pi + yaw_odom
               with x0, y0 from params.json; ego_odom_dx/dy from /odom_combined; odom_box_px = largest
               change of a label box edge, in px, if the label were drawn from the odometry poses).
               Frames are excluded until the scene is set up and moving: before set_pose took effect / until
               0.1 s after the SUV left the true-pose log (status excluded_pre_place), and before either
               vehicle first moves (excluded_static_start: ~4 s of identical frames while the drivers start).
  poses, recordings WITHOUT gt_pose.csv (Stage 1, drift recordings):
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
import collections, csv, json, math, os, sys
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


Quat = collections.namedtuple('Quat', 'x y z w')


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
GT = os.path.exists(os.path.join(run_dir, 'gt_pose.csv'))
PRM = json.load(open(os.path.join(run_dir, 'params.json'))) if GT else None
spawn = (PRM['suv_x0'], PRM['suv_y0'], math.pi) if GT and PRM['mode'] == 'suv' else SUV_SPAWN
ego, suv = [], []
while r.has_next():
    t, d, _ = r.read_next(); m = deserialize_message(d, Odometry); p = m.pose.pose
    if t == '/odom_combined':
        if m.header.frame_id == 'odom_combined':
            ego.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
    else:
        suv.append((st(m.header), spawn[0] - p.position.x, spawn[1] - p.position.y, spawn[2] + yaw_of(p.orientation)))
ego, suv = np.array(ego), np.array(suv)
has_suv = len(suv) > 0
def interp(tab, t):
    return (np.interp(t, tab[:, 0], tab[:, 1]), np.interp(t, tab[:, 0], tab[:, 2]), np.interp(t, tab[:, 0], np.unwrap(tab[:, 3])))
def first_motion(tab):
    mv = np.hypot(tab[:, 1] - tab[0, 1], tab[:, 2] - tab[0, 2]) > 1e-3
    return tab[np.argmax(mv), 0] if mv.any() else float('inf')
if GT:  # true poses replace the odometry; the odometry is kept only for the comparison columns
    ego_odom, suv_odom = ego, suv
    g = {'roboworks': [], 'crossing_vehicle': []}
    for line in open(os.path.join(run_dir, 'gt_pose.csv')).readlines()[1:]:
        t, nm, x, y, z, qx, qy, qz, qw = line.strip().split(',')
        g[nm].append((float(t), float(x), float(y), yaw_of(Quat(*map(float, (qx, qy, qz, qw)))), float(z)))
    zdev = max(abs(row[4] - BASE_Z) for rows in g.values() for row in rows)
    if zdev > 1e-3:
        sys.exit(f'{run}: true base_link z deviates {zdev:.4f} m from {BASE_Z}: refusing to label')
    ego = np.array(g['roboworks'])[:, :4]
    if PRM['mode'] == 'suv':
        sg = np.array(g['crossing_vehicle'])[:, :4]
        placed = (np.abs(sg[:, 1] - spawn[0]) < 0.01) & (np.abs(sg[:, 2] - spawn[1]) < 1e-3)
        T_READY = sg[np.argmax(placed), 0]
        suv = sg[sg[:, 0] >= T_READY]
        T_MOVE = min(first_motion(ego), first_motion(suv))
    else:
        T_READY = (g['crossing_vehicle'][-1][0] + 0.1) if g['crossing_vehicle'] else 0.0
        suv = np.zeros((0, 4)); has_suv = False
        T_MOVE = first_motion(ego)
    print(f'{run}: true poses from gt_pose.csv (|z - {BASE_Z}| <= {zdev * 1e3:.3f} mm); scene ready at {T_READY:.3f} s, '
          f'first motion at {T_MOVE:.3f} s')


def full_box(s, e):
    """Unclipped image bbox (u1, v1, u2, v2) of the SUV box at pose s seen from ego pose e, or None if behind."""
    pc = world_to_cam(to_world(CORN, s), e)
    pts = [pc[i] for i in range(8) if pc[i, 0] >= NEAR]
    for i, j in EDGES:
        a, b = pc[i], pc[j]
        if (a[0] - NEAR) * (b[0] - NEAR) < 0:
            f = (NEAR - a[0]) / (b[0] - a[0]); pts.append(a + f * (b - a))
    if not pts:
        return None
    P = np.array(pts); u = CX - FX * P[:, 1] / P[:, 0]; v = CY - FY * P[:, 2] / P[:, 0]
    return u.min(), v.min(), u.max(), v.max()


def clip(b):
    return max(b[0], 0), max(b[1], 0), min(b[2], W), min(b[3], H)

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
    if GT:
        eo = interp(ego_odom, t)
        row.update(ego_odom_dx=f'{eo[0] - e[0]:.6f}', ego_odom_dy=f'{eo[1] - e[1]:.6f}')
    if GT and t < T_READY:
        status = 'excluded_pre_place'
    elif GT and t < T_MOVE:
        status = 'excluded_static_start'
    elif not has_suv:
        status = 'no_suv' if (GT or t >= 0.1) else 'excluded_pre_removal'
    elif t < suv[0, 0] or t > suv[-1, 0]:
        status = 'no_suv_pose'
    else:
        s = interp(suv, t)
        row.update(suv_x=f'{s[0]:.4f}', suv_y=f'{s[1]:.4f}', suv_yaw=f'{s[2]:.5f}')
        camw = to_world(CAM[None, :], e)[0]
        rng = math.hypot(s[0] - camw[0], s[1] - camw[1])
        fb = full_box(s, e)
        if GT:
            so = interp(suv_odom, t)
            row.update(odom_dx=f'{so[0] - s[0]:.6f}', odom_dy=f'{so[1] - s[1]:.6f}',
                       odom_dyaw=f'{math.degrees(math.remainder(so[2] - s[2], 2 * math.pi)):.5f}')
            fo = full_box(so, interp(ego_odom, t))
            if fb and fo and min(clip(fb)[2] - clip(fb)[0], clip(fb)[3] - clip(fb)[1]) > 0:
                row['odom_box_px'] = f'{max(abs(a - b) for a, b in zip(clip(fb), clip(fo))):.4f}'
        if not fb:
            status = 'not_in_view'
        else:
            fx1, fy1, fx2, fy2 = fb
            full_area = (fx2 - fx1) * (fy2 - fy1)
            x1, y1, x2, y2 = clip(fb)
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
if GT:
    cols += ['odom_dx', 'odom_dy', 'odom_dyaw', 'odom_box_px', 'ego_odom_dx', 'ego_odom_dy']
with open(f'{out}/meta.csv', 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=cols, restval=''); w.writeheader(); w.writerows(rows)
print(f'{run}: {k} frames, min_side {MIN_SIDE} px, min_vis {MIN_VIS}: ' + ', '.join(f'{a} {b}' for a, b in sorted(counts.items())) +
      f'; kept {sum(int(x["kept"]) for x in rows)}; truncated {sum(x["truncated"] for x in rows)}; occluded(partial) {sum(x["occluded"] for x in rows)}')
