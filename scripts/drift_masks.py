#!/usr/bin/env python3
"""Per-scan LiDAR masks for the drift experiment: YOLO, ORACLE-A and ORACLE-B.

Runs in the isolated venv ~/venvs/yolo_eval (no ROS). Reads <run_dir>/extract (drift_extract.py) and
writes <run_dir>/extract/masks.npz plus a per-scan CSV.

Projection + depth gate, copied from cross_modal_scan_filter.py (lines 95-118 at package HEAD 6afaaec),
used unchanged for YOLO and ORACLE-A so that only the box differs:
  x_c = r*cos(angle) - 0.57, y_c = r*sin(angle) - 0.0, keep finite r with x_c > 0
  u = cx - fx*y_c/x_c; a return is inside a box when x1 <= u <= x2
  nearest = min(x_c) inside that box; mask every inside return with x_c <= nearest + 0.8
Only scans with a camera frame within 0.05 s (the node's sync slop) are masked; the rest pass unmasked.

YOLO     : YOLOv8n, imgsz 1280, conf 0.15, boxes of ANY class, horizontal extent [x1, x2] (as in
           eval_yolov8n_offline.py --masking).
ORACLE-A : the box is the SUV's true footprint projected into the image. Footprint = the visual mesh's
           extent in the SUV frame (suv.obj x 0.005, visual yaw -pi/2): x [-0.2036, 0.2147],
           y [-0.1057, 0.1113]; GPU LiDAR and camera both render the visual mesh, not the collision
           boxes. Corners -> ego frame (true ego pose at the scan stamp) -> camera frame; the polygon is
           clipped to x_c >= 0.05 m, projected with the same u formula, and the box is [min u, max u]
           clipped to the image; no box if nothing is left in [0, width). The SUV pose is taken at the
           scan stamp (YOLO sees the frame up to 50 ms away), so the oracle is the ideal box.
ORACLE-B : camera-agnostic, applied to EVERY scan: a return is masked if its world position (true ego
           pose) lies inside the SUV footprint grown by 0.15 m on every side. This is also the ground
           truth "this return is the SUV" used for the correct / wrong counts of all three masks.
           0.15 m, not 0.10 m: at 0.10 m the s1 check left 13 of 1186 SUV returns outside, all at
           SUV-frame x -0.304..-0.309 (its rear, seen by the rear LiDAR after the vehicles pass), which
           fits a ~0.1 s skew between the merged /scan stamp and the rear LiDAR at 1 m/s closing speed.
Laser mount (generalised 2026-10-14): returns are first put into base_link with the extract's `laser` pose
(drift_extract.py; (0.17, 0, 0) for the single LD19 LiDAR, (0, 0, 0) for the merged-scan rig and for extracts
written before it was saved), then x_c, y_c are taken relative to the camera at base_link + (0.57, 0) as before.
Without <weights.pt>, or for a recording without camera frames, only ORACLE-B is computed (no YOLO / ORACLE-A
keys in masks.npz); that mode needs no torch / ultralytics and runs in the ROS system Python.
Usage: drift_masks.py <run_dir> [<weights.pt>]
"""
import csv, json, os, sys, time
import numpy as np

run = sys.argv[1]
weights = sys.argv[2] if len(sys.argv) > 2 else None
ex = os.path.join(run, 'extract')
z = np.load(os.path.join(ex, 'scans.npz'))
cam = json.load(open(os.path.join(ex, 'camera_info.json')))
use_cam = weights is not None and cam is not None
if use_cam:
    import torch
    from ultralytics import YOLO
    FX, CX, W = float(cam['fx']), float(cam['cx']), int(cam['width'])
LX, LY, LW = z['laser'] if 'laser' in z.files else (0.0, 0.0, 0.0)
CAM_OFF_X, CAM_OFF_Y, DEPTH_TOL = 0.57, 0.0, 0.8
IMGSZ, CONF = 1280, 0.15
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
B_MARGIN = 0.15
CLIP_XC = 0.05

stamps, R = z['stamps'], z['ranges']
ego, suv, img_idx = z['ego'], z['suv'], z['img_idx']
N, M = R.shape


def gate(xc, u, finite, x1, x2):
    inside = finite & (xc > 0.0) & (u >= x1) & (u <= x2)
    if not inside.any():
        return np.zeros(M, bool)
    nearest = xc[inside].min()
    return inside & (xc <= nearest + DEPTH_TOL)


def oracle_a_box(i):
    if np.isnan(suv[i, 0]):
        return None
    sx, sy, syaw = suv[i]
    ex_, ey, eyaw = ego[i]
    corners = [(FOOT_X[0], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[1]), (FOOT_X[0], FOOT_Y[1])]
    poly = []
    for cx_, cy_ in corners:
        wx = sx + cx_ * np.cos(syaw) - cy_ * np.sin(syaw)
        wy = sy + cx_ * np.sin(syaw) + cy_ * np.cos(syaw)
        dx, dy = wx - ex_, wy - ey
        bx = dx * np.cos(eyaw) + dy * np.sin(eyaw)
        by = -dx * np.sin(eyaw) + dy * np.cos(eyaw)
        poly.append((bx - CAM_OFF_X, by - CAM_OFF_Y))
    # Sutherland-Hodgman clip against x_c >= CLIP_XC
    clipped = []
    for k in range(4):
        p, q = poly[k], poly[(k + 1) % 4]
        pin, qin = p[0] >= CLIP_XC, q[0] >= CLIP_XC
        if pin:
            clipped.append(p)
        if pin != qin:
            f = (CLIP_XC - p[0]) / (q[0] - p[0])
            clipped.append((CLIP_XC, p[1] + f * (q[1] - p[1])))
    if not clipped:
        return None
    us = [CX - FX * y / x for x, y in clipped]
    x1, x2 = max(min(us), 0.0), min(max(us), W - 1.0)
    return (x1, x2) if x1 <= x2 else None


if use_cam:
    model = YOLO(weights)
    dev = torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU'
masks = {'yolo': [], 'oracle_a': [], 'oracle_b': []} if use_cam else {'oracle_b': []}
rows = []
t0 = time.perf_counter()
for i in range(N):
    r = R[i]
    ang = z['angle_min'][i] + z['angle_inc'][i] * np.arange(M)
    finite = np.isfinite(r)
    rr = np.where(finite, r, 0.0)
    bx = LX + rr * np.cos(LW + ang)  # return in base_link
    by = LY + rr * np.sin(LW + ang)
    xc = bx - CAM_OFF_X
    yc = by - CAM_OFF_Y
    if use_cam:
        with np.errstate(divide='ignore', invalid='ignore'):
            u = np.where(xc > 0, CX - FX * yc / np.where(xc > 0, xc, 1.0), np.nan)
    # ground truth / ORACLE-B: world position inside the grown footprint
    truth = np.zeros(M, bool)
    if not np.isnan(suv[i, 0]):
        ew = ego[i, 2]
        wx = ego[i, 0] + bx * np.cos(ew) - by * np.sin(ew)
        wy = ego[i, 1] + bx * np.sin(ew) + by * np.cos(ew)
        dx, dy = wx - suv[i, 0], wy - suv[i, 1]
        lx = dx * np.cos(suv[i, 2]) + dy * np.sin(suv[i, 2])
        ly = -dx * np.sin(suv[i, 2]) + dy * np.cos(suv[i, 2])
        truth = finite & (lx >= FOOT_X[0] - B_MARGIN) & (lx <= FOOT_X[1] + B_MARGIN) & \
            (ly >= FOOT_Y[0] - B_MARGIN) & (ly <= FOOT_Y[1] + B_MARGIN)
    m_y = np.zeros(M, bool)
    m_a = np.zeros(M, bool)
    yboxes, abox = [], None
    if use_cam and img_idx[i] >= 0:
        res = model.predict(os.path.join(ex, 'frames', f'{i:05d}.png'), imgsz=IMGSZ, conf=CONF,
                            device=0 if torch.cuda.is_available() else 'cpu', verbose=False)[0]
        for b, c, cl in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.conf.cpu().numpy(),
                            res.boxes.cls.cpu().numpy()):
            yboxes.append((float(b[0]), float(b[2]), float(c), res.names[int(cl)]))
            m_y |= gate(xc, u, finite, b[0], b[2])
        abox = oracle_a_box(i)
        if abox:
            m_a = gate(xc, u, finite, abox[0], abox[1])
    in_view = truth & (xc > 0) & (u >= 0) & (u <= W - 1) if use_cam else np.zeros(M, bool)
    if use_cam:
        masks['yolo'].append(np.nonzero(m_y)[0])
        masks['oracle_a'].append(np.nonzero(m_a)[0])
    masks['oracle_b'].append(np.nonzero(truth)[0])
    rows.append([i, f'{stamps[i]:.3f}', int(img_idx[i] >= 0), len(yboxes),
                 ';'.join(f'{b[0]:.1f}-{b[1]:.1f}:{b[3]}:{b[2]:.2f}' for b in yboxes),
                 '' if abox is None else f'{abox[0]:.1f}-{abox[1]:.1f}',
                 int(truth.sum()), int(in_view.sum()),
                 int(m_y.sum()), int((m_y & truth).sum()), int((m_y & ~truth).sum()),
                 int(m_a.sum()), int((m_a & truth).sum()), int((m_a & ~truth).sum())])
elapsed = time.perf_counter() - t0

# boolean N x M matrices, no pickled objects: the file is read by the ROS system numpy (1.21), which
# cannot unpickle arrays written by the venv's numpy 2.x
bool_masks = {}
for k, v in masks.items():
    mat = np.zeros((N, M), dtype=bool)
    for i, idx in enumerate(v):
        mat[i, idx] = True
    bool_masks[k] = mat
np.savez_compressed(os.path.join(ex, 'masks.npz'), stamps=stamps, **bool_masks)
with open(os.path.join(ex, 'masks_per_scan.csv'), 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(['scan', 'stamp', 'paired', 'n_yolo_boxes', 'yolo_boxes(x1-x2:class:conf)', 'oracle_a_box',
                'truth', 'truth_in_camera_view', 'yolo_masked', 'yolo_correct', 'yolo_wrong',
                'oa_masked', 'oa_correct', 'oa_wrong'])
    w.writerows(rows)

A = np.array([[int(x) for x in (r[2], r[3], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13])] for r in rows])
paired, nb, tr, tv, ym, yc_, yw, am, ac, aw = A.sum(axis=0)
print(f'laser pose in base_link (x, y, yaw deg): ({LX:.4f}, {LY:.4f}, {np.degrees(LW):.3f})')
if not use_cam:
    print(f'run {run}: {N} scans, ORACLE-B only ({"no weights given" if weights is None else "no camera in this recording"}), '
          f'{elapsed:.1f} s')
    print(f'  ORACLE-B : masked {tr} returns (SUV footprint + {B_MARGIN} m, true poses) in {int(np.sum(A[:, 2] > 0))} scans')
    sys.exit(0)
print(f'run {run}: {N} scans, {paired} with a paired frame, YOLOv8n imgsz {IMGSZ} conf {CONF} on {dev}, '
      f'{elapsed:.1f} s; fx {FX} cx {CX} width {W}')
print(f'  ground truth SUV returns (ORACLE-B gate): {tr} in {int(np.sum(A[:, 2] > 0))} scans; of them inside the '
      f'camera view (x_c > 0, 0 <= u <= {W - 1}): {tv}')
print(f'  YOLO     : {nb} boxes; masked {ym}, correct {yc_}, wrong {yw}; recall of all truth '
      f'{100.0 * yc_ / tr if tr else float("nan"):.1f}%, of in-view truth {100.0 * yc_ / tv if tv else float("nan"):.1f}%')
print(f'  ORACLE-A : {int(sum(1 for r in rows if r[5]))} boxes; masked {am}, correct {ac}, wrong {aw}; recall of all '
      f'truth {100.0 * ac / tr if tr else float("nan"):.1f}%, of in-view truth {100.0 * ac / tv if tv else float("nan"):.1f}%')
print(f'  ORACLE-B : masked {tr} (= truth by definition), wrong 0 by definition')
