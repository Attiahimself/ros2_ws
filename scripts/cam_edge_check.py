#!/usr/bin/env python3
"""Do frames labelled "SUV not in view" near a view transition show SUV pixels? Image segmentation check of the
labeller's out-of-view statuses (cam_autolabel.py) on paired recordings. ROS 2 Humble system Python (cv2, numpy).
Frames checked: per SUV drive and camera, every frame whose status is not_in_view, border_partial or marker_only and
whose stamp lies within 0.5 s of a frame in which the SUV is in view (label, sliver, too_small, occluded), i.e. the
frames just before the SUV enters and just after it leaves the camera's view.
Segmentation (as the placement test): |frame - background| > 25 in any channel, connected components >= 10 px.
Background = the frame of the SAME camera in the paired NO-SUV drive (same seed) whose true ego pose is nearest
(ego x; the pose differences are reported). A component is attributed to:
  SUV       : >= 5 of its pixels inside the SUV mesh silhouette (cam_autolabel.silhouette_px raster) dilated by 3 px
  marker    : inside a 15 px neighbourhood of a projected steering-link marker point
  other     : neither (the SUV's ground shadow, ego-pose mismatch at sharp edges)
A frame "shows SUV pixels" if it has an SUV component; it also reports components touching the left / right image
border (2 px) whatever their attribution, and dark pixels (max channel < 70, darker than ground, walls and shadow)
inside them.
Writes <out>/edge_check.csv and crops of every frame with a border-touching component.
Usage: cam_edge_check.py <labels_root> <run_root> <out_dir> <seed> [<seed> ...]
"""
import csv, math, os, sys
import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory

labels, runs, out, seeds = sys.argv[1], sys.argv[2], sys.argv[3], [int(x) for x in sys.argv[4:]]
os.makedirs(os.path.join(out, 'crops'), exist_ok=True)
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cam_autolabel.py')).read()
LAYOUT, MIN_SIDE, MIN_VIS = 'front_rear_120', 6.0, 0.25
exec(src[src.index('LAYOUTS = {'):src.index('r = rosbag2_py.SequentialReader()')])
INVIEW = {'label', 'sliver', 'too_small', 'occluded'}
NOVIEW = {'not_in_view', 'border_partial', 'marker_only'}


def sil_mask(s, e, cam):
    pc = world_to_cam(to_world(VERTS, s), e, cam)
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
        cv2.fillPoly(mask, [np.round(np.clip(np.stack([u, v], 1), -4 * W, 4 * W) * 16).astype(np.int32)], 1, shift=4)
    return mask


def marker_mask(s, e, cam):
    pc = world_to_cam(to_world(MARKERS, s), e, cam); pc = pc[pc[:, 0] >= NEAR]
    m = np.zeros((H, W), np.uint8)
    for x, y, z in pc:
        u, v = CX - FX * y / x, CY - FX * z / x
        if -15 <= u <= W + 15 and -15 <= v <= H + 15:
            cv2.circle(m, (int(round(u)), int(round(v))), 15, 1, -1)
    return m


rows = []
k3 = np.ones((7, 7), np.uint8)
for sd in seeds:
    for cam, mount in L['cams'].items():
        meta = list(csv.DictReader(open(os.path.join(labels, f's{sd}_suv_{cam}', 'meta.csv'))))
        bgm = [r for r in csv.DictReader(open(os.path.join(labels, f's{sd}_nosuv_{cam}', 'meta.csv'))) if r['status'] == 'no_suv']
        bg_x = np.array([float(r['ego_x']) for r in bgm])
        t_in = np.array([float(r['stamp']) for r in meta if r['status'] in INVIEW])
        for r in meta:
            if r['status'] not in NOVIEW or not r.get('suv_x') or not len(t_in):
                continue
            t = float(r['stamp'])
            if np.min(np.abs(t_in - t)) > 0.5:
                continue
            e = (float(r['ego_x']), float(r['ego_y']), float(r['ego_yaw'])); s = (float(r['suv_x']), float(r['suv_y']), float(r['suv_yaw']))
            j = int(np.argmin(np.abs(bg_x - e[0]))); b = bgm[j]
            k = int(r['name'].rsplit('_', 1)[1])
            sub = 'images' if r['kept'] == '1' else 'excluded_images'
            im = cv2.imread(os.path.join(labels, f's{sd}_suv_{cam}', sub, r['name'] + '.png')).astype(int)
            bg = cv2.imread(os.path.join(labels, f's{sd}_nosuv_{cam}', 'images', b['name'] + '.png')).astype(int)
            d = (np.abs(im - bg).max(axis=2) > 25).astype(np.uint8)
            n, lab, st, _ = cv2.connectedComponentsWithStats(d, connectivity=8)
            sil = cv2.dilate(sil_mask(s, e, mount), k3); mk = marker_mask(s, e, mount)
            dark = im.max(axis=2) < 70
            att = {'suv': 0, 'marker': 0, 'other': 0}; border = 0; border_dark = 0; px = {'suv': 0, 'marker': 0, 'other': 0}
            for i in range(1, n):
                if st[i, cv2.CC_STAT_AREA] < 10:
                    continue
                comp = lab == i
                if (comp & (sil > 0)).sum() >= 5:
                    a = 'suv'
                elif (comp & (mk > 0)).any():
                    a = 'marker'
                else:
                    a = 'other'
                att[a] += 1; px[a] += int(comp.sum())
                x0, w = st[i, cv2.CC_STAT_LEFT], st[i, cv2.CC_STAT_WIDTH]
                if x0 <= 2 or x0 + w >= W - 2:
                    border += 1; border_dark += int((comp & dark).sum())
            rows.append(dict(seed=sd, cam=cam, name=r['name'], stamp=f'{t:.3f}', status=r['status'], sil_px=r.get('sil_px', ''),
                             bg=b['name'], bg_dx=f'{float(b["ego_x"]) - e[0]:+.4f}', bg_dy=f'{float(b["ego_y"]) - e[1]:+.4f}',
                             bg_dyaw=f'{math.degrees(float(b["ego_yaw"]) - e[2]):+.3f}', suv_comps=att['suv'], suv_px=px['suv'],
                             marker_comps=att['marker'], other_comps=att['other'], other_px=px['other'], border_comps=border,
                             border_dark_px=border_dark, shows_suv=int(att['suv'] > 0)))
            if border:
                ov = im.astype(np.uint8).copy(); ov[d > 0] = (0, 0, 255)
                cv2.imwrite(os.path.join(out, 'crops', f'{r["name"]}.png'), ov)
with open(os.path.join(out, 'edge_check.csv'), 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
for cam in L['cams']:
    rc = [r for r in rows if r['cam'] == cam]
    st_ = {}
    for r in rc:
        st_[r['status']] = st_.get(r['status'], 0) + 1
    dx = np.abs([float(r['bg_dx']) for r in rc]); dy = np.abs([float(r['bg_dy']) for r in rc])
    print(f'{cam}: {len(rc)} frames checked ({st_}); background ego pose |dx| max {dx.max():.4f} m, |dy| max {dy.max():.4f} m')
    print(f'   frames showing SUV pixels (SUV component): {sum(r["shows_suv"] for r in rc)} '
          f'(of them status not_in_view: {sum(r["shows_suv"] for r in rc if r["status"] == "not_in_view")}, '
          f'border_partial: {sum(r["shows_suv"] for r in rc if r["status"] == "border_partial")}, '
          f'marker_only: {sum(r["shows_suv"] for r in rc if r["status"] == "marker_only")})')
    print(f'   frames with a marker component {sum(1 for r in rc if r["marker_comps"])}, with other components '
          f'{sum(1 for r in rc if r["other_comps"])} (max {max(r["other_px"] for r in rc)} px), with a component touching '
          f'the left/right border {sum(1 for r in rc if r["border_comps"])}, of them with dark pixels (< 70) '
          f'{sum(1 for r in rc if r["border_dark_px"])}')
