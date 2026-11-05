#!/usr/bin/env python3
"""Auto-label the SUV in every saved scan-paired frame of every camera of one recording (single class "suv", YOLO
format). ROS 2 Humble system Python (rosbag2_py). Generalises yolo_autolabel.py (same geometry, filters and statuses)
from the single 640 px forward camera to a camera layout; frames come from paired_frame_saver.py (frames_<cam>/,
frames.csv), not from the bag.
Geometry:
  cameras  : layout front_rear_120 (launch cameras:=front_rear_120): camera_front base_link + (0.37, 0, 0.12) yaw 0,
             camera_rear (-0.02, 0, 0.12) yaw pi; 1280 x 960, fx = fy = 369.50416564941406, cx 640, cy 480 (live
             /camera_*/camera_info), no distortion; camera frame x forward, y left, z up:
             u = cx - fx * y_c / x_c, v = cy - fy * z_c / x_c (bearing verified: cam_bearing_check.py)
  poses    : ego from /odom_combined (frame_id odom_combined: gz OdometryPublisher, world), SUV from
             /crossing_vehicle/odom (spawn 9, 0.8, yaw pi: world x = 9 - x, y = 0.8 - y, yaw = pi + yaw), both
             interpolated (yaw unwrapped) to the IMAGE header stamp; base_links at z 0.0625.
             Recordings with <run_dir>/gt_pose.csv (stage2_record_pass.sh, SUV placed at a per-recording start pose):
             the TRUE world poses of both vehicles from that file instead (z must be 0.0625 +- 1 mm), and, as in
             yolo_autolabel.py, frames before the SUV placement took effect (excluded_pre_place; no-SUV recordings:
             until 0.1 s after the SUV left the pose log) and before either vehicle first moves
             (excluded_static_start) are EXCLUDED
  SUV box  : (since 2026-10-20, owner decision) all 817 vertices of the SUV visual mesh (suv.obj x 0.005, visual pose
             (0, 0, -0.0625, yaw -pi/2) in the SUV base_link; their extent is x [-0.2036, 0.2147], y [-0.1057, 0.1113],
             z [-0.0632, 0.1165]) at the true pose; vertices with x_c >= 0.05 m are projected; the 2D label is the
             min / max u, v of the vertices VISIBLE in the image, a side moved to the image border where vertices lie
             beyond it (the mesh is cut there); vis_frac = label area / area of the bbox of all projected vertices. The earlier label (12 edges of
             the 3D box of that extent, clipped at x_c >= 0.05 m) is still computed and written to meta.csv as old_*
             (old_status, old_x1..old_y2) for comparison; the status filters below apply to the vertex label.
  occlusion: 27 lattice points of the SUV box vs the four parked boxes, rays from the camera centre; occ_frac
Statuses (as yolo_autolabel.py): label (written; truncated / occluded flags), too_small (clipped min side < 6 px,
EXCLUDED), occluded (occ_frac 1, EXCLUDED), sliver (truncated with vis_frac < 0.25, EXCLUDED), not_in_view (negative
frame, empty label), no_suv (recording without the SUV). Excluded frames go to excluded_images/ for inspection only.
Two more exclusions (owner, 2026-10-20) for frames with NO SUV vertex visible, which would otherwise be negatives:
  border_partial: the SUV mesh's silhouette (its 1514 triangles, clipped at x_c >= 0.05 m, rasterised into the image)
                  covers >= 1 pixel: a face crosses the image border although none of its vertices is inside; EXCLUDED
  marker_only   : one of the SUV model's two steering-link markers (white cylinders r 0.01, length 0.05, axis z, at
                  (0.3187, +-0.131, 0) in the SUV base_link; 48 surface points) projects into the image; EXCLUDED
The silhouette criterion is checked against image segmentation by scripts/cam_edge_check.py.
Writes <out_root>/<run>_<cam>/{images,labels}/<run>_<cam>_<scan_index>.png/.txt and meta.csv.
Usage: cam_autolabel.py <run_dir> <out_root> [layout] [min_side_px] [min_vis_frac]
"""
import csv, math, os, shutil, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory

run_dir, out_root = sys.argv[1], sys.argv[2]
LAYOUT = sys.argv[3] if len(sys.argv) > 3 else 'front_rear_120'
MIN_SIDE = float(sys.argv[4]) if len(sys.argv) > 4 else 6.0
MIN_VIS = float(sys.argv[5]) if len(sys.argv) > 5 else 0.25
run = os.path.basename(os.path.normpath(run_dir))
LAYOUTS = {'front_rear_120': dict(W=1280, H=960, FX=369.50416564941406, CX=640.0, CY=480.0,
                                  cams={'camera_front': (0.37, 0.0, 0.12, 0.0), 'camera_rear': (-0.02, 0.0, 0.12, math.pi)})}
L = LAYOUTS[LAYOUT]
W, H, FX, CX, CY = L['W'], L['H'], L['FX'], L['CX'], L['CY']
BASE_Z, NEAR = 0.0625, 0.05
BX, BY, BZ = (-0.2036, 0.2147), (-0.1057, 0.1113), (-0.0632, 0.1165)
SUV_SPAWN = (9.0, 0.8, math.pi)
# Optional environment (2026-11-05, lead-car scenario, as drift_extract.py): SUV_SPAWN="x y yaw" for an SUV spawned elsewhere
# (launch suv_pose); world = spawn o odom. Unset: unchanged.
SPAWN_ENV = tuple(float(v) for v in os.environ['SUV_SPAWN'].split()) if os.environ.get('SUV_SPAWN') else None
PARKED = [((-6, 1.5), (0.6, 0.3, 0.3)), ((-2, -1.5), (0.6, 0.3, 0.3)), ((3, 1.5), (0.6, 0.3, 0.3)), ((7, -1.5), (0.6, 0.3, 0.3))]
AABB = [(np.array([cx_ - sx / 2, cy_ - sy / 2, 0.0]), np.array([cx_ + sx / 2, cy_ + sy / 2, sz])) for (cx_, cy_), (sx, sy, sz) in PARKED]
CORN = np.array([[x, y, z] for x in BX for y in BY for z in BZ])
EDGES = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count('1') == 1]
MESH = os.path.join(get_package_share_directory('robotverseny_description'), 'models', 'crossing_vehicle', 'meshes', 'suv.obj')
_V = 0.005 * np.array([[float(x) for x in l.split()[1:4]] for l in open(MESH) if l.startswith('v ')])
VERTS = np.stack([_V[:, 1], -_V[:, 0], _V[:, 2] - 0.0625], axis=1)  # yaw -pi/2: (x, y) -> (y, -x); z offset -0.0625
FACES = np.array([[int(t.split('/')[0]) - 1 for t in l.split()[1:4]] for l in open(MESH) if l.startswith('f ')])
MARKERS = np.array([[0.3187 + 0.01 * math.cos(a), sy + 0.01 * math.sin(a), z] for sy in (0.131, -0.131)
                    for z in (-0.025, 0.0, 0.025) for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)])
LAT = np.array([[x, y, z] for x in np.linspace(*BX, 3) for y in np.linspace(*BY, 3) for z in np.linspace(*BZ, 3)])


def st(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def rotz(p, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1], p[:, 2]], axis=1)


def to_world(pts_local, pose):
    x, y, yaw = pose
    return rotz(pts_local, yaw) + np.array([x, y, BASE_Z])


def world_to_cam(pw, ego, cam):
    ex, ey, eyaw = ego
    pb = rotz(pw - np.array([ex, ey, BASE_Z]), -eyaw) - np.array(cam[:3])
    return rotz(pb, -cam[3])


def cam_world(ego, cam):
    return to_world(np.array([cam[:3]]), ego)[0]


def ray_blocked(o, p):
    d = p - o
    for lo, hi in AABB:
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - o) / d, (hi - o) / d
        tmin = np.nanmax(np.minimum(t1, t2)); tmax = np.nanmin(np.maximum(t1, t2))
        if tmax >= max(tmin, 0.0) and tmin < 1.0:
            return True
    return False


def full_box(s, e, cam):
    pc = world_to_cam(to_world(CORN, s), e, cam)
    pts = [pc[i] for i in range(8) if pc[i, 0] >= NEAR]
    for i, j in EDGES:
        a, b = pc[i], pc[j]
        if (a[0] - NEAR) * (b[0] - NEAR) < 0:
            f = (NEAR - a[0]) / (b[0] - a[0]); pts.append(a + f * (b - a))
    if not pts:
        return None
    P = np.array(pts); u = CX - FX * P[:, 1] / P[:, 0]; v = CY - FX * P[:, 2] / P[:, 0]
    return u.min(), v.min(), u.max(), v.max()


def vertex_box(s, e, cam):
    """(full, visible): full = 2D bbox of all projected vertices (x_c >= NEAR); visible = bbox of the vertices that
    project inside the image, a side moved to the image border when vertices lie beyond it within the image's extent
    on the other axis (the mesh is cut by that border); visible is None when no vertex projects inside the image."""
    pc = world_to_cam(to_world(VERTS, s), e, cam)
    pc = pc[pc[:, 0] >= NEAR]
    if not len(pc):
        return None, None
    u = CX - FX * pc[:, 1] / pc[:, 0]; v = CY - FX * pc[:, 2] / pc[:, 0]
    full = (u.min(), v.min(), u.max(), v.max())
    inu, inv = (u >= 0) & (u <= W), (v >= 0) & (v <= H)
    vis = inu & inv
    if not vis.any():
        return full, None
    x1 = 0.0 if np.any((u < 0) & inv) else u[vis].min()
    x2 = float(W) if np.any((u > W) & inv) else u[vis].max()
    y1 = 0.0 if np.any((v < 0) & inu) else v[vis].min()
    y2 = float(H) if np.any((v > H) & inu) else v[vis].max()
    return full, (x1, y1, x2, y2)


def silhouette_px(s, e, cam):
    """Pixels of the image covered by the SUV mesh: every triangle clipped against the plane x_c = NEAR, projected
    and filled (cv2.fillPoly); returns the count of covered pixels."""
    import cv2
    pc = world_to_cam(to_world(VERTS, s), e, cam)
    front = pc[:, 0] >= NEAR
    if not front.any():
        return 0
    if front.all():  # the silhouette lies inside the hull of the projected vertices: no overlap -> no pixel
        u = CX - FX * pc[:, 1] / pc[:, 0]; v = CY - FX * pc[:, 2] / pc[:, 0]
        if u.max() < 0 or u.min() > W or v.max() < 0 or v.min() > H:
            return 0
    mask = np.zeros((H, W), np.uint8)
    for tri in FACES:
        P = pc[tri]
        if np.all(P[:, 0] < NEAR):
            continue
        poly = []
        for j in range(3):
            a, b = P[j], P[(j + 1) % 3]
            if a[0] >= NEAR:
                poly.append(a)
            if (a[0] >= NEAR) != (b[0] >= NEAR):
                f = (NEAR - a[0]) / (b[0] - a[0]); poly.append(a + f * (b - a))
        Q = np.array(poly)
        u = CX - FX * Q[:, 1] / Q[:, 0]; v = CY - FX * Q[:, 2] / Q[:, 0]
        if u.max() < 0 or u.min() > W or v.max() < 0 or v.min() > H:
            continue
        pts = np.clip(np.stack([u, v], 1), -4 * W, 4 * W)
        cv2.fillPoly(mask, [np.round(pts * 16).astype(np.int32)], 1, lineType=cv2.LINE_8, shift=4)
    return int(mask.sum())


def markers_in_view(s, e, cam):
    pc = world_to_cam(to_world(MARKERS, s), e, cam)
    pc = pc[pc[:, 0] >= NEAR]
    if not len(pc):
        return False
    u = CX - FX * pc[:, 1] / pc[:, 0]; v = CY - FX * pc[:, 2] / pc[:, 0]
    return bool(np.any((u >= 0) & (u <= W) & (v >= 0) & (v <= H)))


def clip(b):
    return max(b[0], 0), max(b[1], 0), min(b[2], W), min(b[3], H)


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
        if SPAWN_ENV:
            c, s_ = math.cos(SPAWN_ENV[2]), math.sin(SPAWN_ENV[2])
            suv.append((st(m.header), SPAWN_ENV[0] + c * p.position.x - s_ * p.position.y, SPAWN_ENV[1] + s_ * p.position.x + c * p.position.y,
                        SPAWN_ENV[2] + yaw_of(p.orientation)))
        else:
            suv.append((st(m.header), SUV_SPAWN[0] - p.position.x, SUV_SPAWN[1] - p.position.y, SUV_SPAWN[2] + yaw_of(p.orientation)))
ego, suv = np.array(ego), np.array(suv)
# a no-SUV drive has a short SUV track until the removal; label it only while the SUV exists
has_suv = len(suv) > 0 and suv[-1, 0] - suv[0, 0] > 5.0
GT = os.path.exists(os.path.join(run_dir, 'gt_pose.csv'))
T_READY = T_MOVE = -1.0
if GT:
    import json
    PRM = json.load(open(os.path.join(run_dir, 'params.json')))
    g = {'roboworks': [], 'crossing_vehicle': []}
    for line in open(os.path.join(run_dir, 'gt_pose.csv')).readlines()[1:]:
        t, nm, x, y, z, qx, qy, qz, qw = line.strip().split(',')
        qx, qy, qz, qw = map(float, (qx, qy, qz, qw))
        g[nm].append((float(t), float(x), float(y), math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)), float(z)))
    zdev = max(abs(row[4] - BASE_Z) for rows in g.values() for row in rows)
    if zdev > 1e-3:
        sys.exit(f'{run}: true base_link z deviates {zdev:.4f} m from {BASE_Z}: refusing to label')
    def first_motion(tab):
        mv = np.hypot(tab[:, 1] - tab[0, 1], tab[:, 2] - tab[0, 2]) > 1e-3
        return tab[np.argmax(mv), 0] if mv.any() else float('inf')
    ego = np.array(g['roboworks'])[:, :4]
    if PRM['mode'] == 'suv':
        sg = np.array(g['crossing_vehicle'])[:, :4]
        placed = (np.abs(sg[:, 1] - PRM['suv_x0']) < 0.01) & (np.abs(sg[:, 2] - PRM['suv_y0']) < 1e-3)
        T_READY = sg[np.argmax(placed), 0]
        suv = sg[sg[:, 0] >= T_READY]; has_suv = True
        T_MOVE = min(first_motion(ego), first_motion(suv))
    else:
        T_READY = (g['crossing_vehicle'][-1][0] + 0.1) if g['crossing_vehicle'] else 0.0
        suv = np.zeros((0, 4)); has_suv = False
        T_MOVE = first_motion(ego)
    print(f'{run}: true poses from gt_pose.csv (|z - {BASE_Z}| <= {zdev * 1e3:.3f} mm); scene ready {T_READY:.3f} s, first motion {T_MOVE:.3f} s')
def interp(tab, t):
    return (np.interp(t, tab[:, 0], tab[:, 1]), np.interp(t, tab[:, 0], tab[:, 2]), np.interp(t, tab[:, 0], np.unwrap(tab[:, 3])))


frames = [x for x in csv.DictReader(open(os.path.join(run_dir, 'frames.csv'))) if x['saved'] == '1']
summary = {}
for cam, mount in L['cams'].items():
    tag = f'{run}_{cam}'
    out = os.path.join(out_root, tag)
    if os.path.exists(out):
        sys.exit(f'{out} exists, refusing to overwrite')
    os.makedirs(f'{out}/images'); os.makedirs(f'{out}/labels')
    rows, counts = [], {}
    for fr in [x for x in frames if x['cam'] == cam]:
        k = int(fr['scan_index']); t = float(fr['img_stamp'])
        name = f'{tag}_{k:05d}'
        e = interp(ego, t)
        row = dict(name=name, scan_stamp=fr['scan_stamp'], stamp=f'{t:.3f}', ego_x=f'{e[0]:.4f}', ego_y=f'{e[1]:.4f}', ego_yaw=f'{e[2]:.5f}')
        status, box, vis, occ, rng = None, None, 0.0, 0.0, float('nan')
        if GT and t < T_READY:
            status = 'excluded_pre_place'
        elif GT and t < T_MOVE:
            status = 'excluded_static_start'
        elif GT and not has_suv:
            status = 'no_suv'
        elif not has_suv:
            status = 'no_suv' if (len(suv) == 0 or t > suv[-1, 0] + 0.1) else 'excluded_pre_removal'
        elif t < suv[0, 0] or t > suv[-1, 0]:
            status = 'no_suv_pose'
        else:
            s = interp(suv, t)
            row.update(suv_x=f'{s[0]:.4f}', suv_y=f'{s[1]:.4f}', suv_yaw=f'{s[2]:.5f}')
            cw = cam_world(e, mount)
            rng = math.hypot(s[0] - cw[0], s[1] - cw[1])
            ob = full_box(s, e, mount)  # earlier 3D-box label, for comparison only
            if ob:
                oc = clip(ob)
                if oc[2] > oc[0] and oc[3] > oc[1]:
                    ovis = (oc[2] - oc[0]) * (oc[3] - oc[1]) / ((ob[2] - ob[0]) * (ob[3] - ob[1]))
                    row.update(old_x1=f'{oc[0]:.2f}', old_y1=f'{oc[1]:.2f}', old_x2=f'{oc[2]:.2f}', old_y2=f'{oc[3]:.2f}', old_vis=f'{ovis:.3f}',
                               old_status='too_small' if min(oc[2] - oc[0], oc[3] - oc[1]) < MIN_SIDE else ('sliver' if ovis < MIN_VIS else 'label'))
                else:
                    row['old_status'] = 'not_in_view'
            else:
                row['old_status'] = 'not_in_view'
            fb, vb = vertex_box(s, e, mount)
            if not fb or not vb:
                status = 'not_in_view'
                sil = silhouette_px(s, e, mount) if fb else 0
                row['sil_px'] = sil
                if sil > 0:
                    status = 'border_partial'
                elif markers_in_view(s, e, mount):
                    status = 'marker_only'
            else:
                fx1, fy1, fx2, fy2 = fb
                full_area = (fx2 - fx1) * (fy2 - fy1)
                x1, y1, x2, y2 = vb
                if x2 <= x1 or y2 <= y1:
                    status = 'not_in_view'
                else:
                    box = (x1, y1, x2, y2); vis = (x2 - x1) * (y2 - y1) / full_area
                    occ = sum(ray_blocked(cw, p) for p in to_world(LAT, s)) / len(LAT)
                    if min(x2 - x1, y2 - y1) < MIN_SIDE: status = 'too_small'
                    elif occ >= 1.0: status = 'occluded'
                    elif vis < MIN_VIS: status = 'sliver'
                    else: status = 'label'
                    row.update(full_u1=f'{fx1:.2f}', full_v1=f'{fy1:.2f}', full_u2=f'{fx2:.2f}', full_v2=f'{fy2:.2f}')
        counts[status] = counts.get(status, 0) + 1
        row.update(status=status, range_m='' if math.isnan(rng) else f'{rng:.3f}', vis_frac=f'{vis:.3f}', occ_frac=f'{occ:.3f}',
                   truncated=int(status == 'label' and vis < 0.999), occluded=int(status == 'label' and occ > 0))
        if box:
            row.update(x1=f'{box[0]:.2f}', y1=f'{box[1]:.2f}', x2=f'{box[2]:.2f}', y2=f'{box[3]:.2f}', w=f'{box[2]-box[0]:.2f}', h=f'{box[3]-box[1]:.2f}')
        keep = status in ('label', 'not_in_view', 'no_suv')
        row['kept'] = int(keep)
        src = os.path.join(run_dir, f'frames_{cam}', f'{k:05d}.png')
        if keep:
            shutil.copyfile(src, f'{out}/images/{name}.png')
            with open(f'{out}/labels/{name}.txt', 'w') as fh:
                if status == 'label':
                    x1, y1, x2, y2 = box
                    fh.write(f'0 {(x1 + x2) / 2 / W:.6f} {(y1 + y2) / 2 / H:.6f} {(x2 - x1) / W:.6f} {(y2 - y1) / H:.6f}\n')
        else:
            os.makedirs(f'{out}/excluded_images', exist_ok=True); shutil.copyfile(src, f'{out}/excluded_images/{name}.png')
        rows.append(row)
    cols = ['name', 'scan_stamp', 'stamp', 'status', 'kept', 'range_m', 'x1', 'y1', 'x2', 'y2', 'w', 'h', 'vis_frac', 'truncated',
            'occ_frac', 'occluded', 'full_u1', 'full_v1', 'full_u2', 'full_v2', 'ego_x', 'ego_y', 'ego_yaw', 'suv_x', 'suv_y', 'suv_yaw',
            'old_status', 'old_x1', 'old_y1', 'old_x2', 'old_y2', 'old_vis', 'sil_px']
    with open(f'{out}/meta.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=cols, restval=''); w.writeheader(); w.writerows(rows)
    print(f'{tag}: {len(rows)} frames, min_side {MIN_SIDE} px, min_vis {MIN_VIS}: ' + ', '.join(f'{a} {b}' for a, b in sorted(counts.items())) +
          f'; kept {sum(x["kept"] for x in rows)}; truncated {sum(x["truncated"] for x in rows)}; occluded(partial) {sum(x["occluded"] for x in rows)}')
