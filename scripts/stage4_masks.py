#!/usr/bin/env python3
"""Stage 4: per-scan LiDAR masks from every detector at every threshold, plus ORACLE-A and the ORACLE-B truth.

Runs in ~/venvs/yolo_eval. Reads <run_dir>/extract (scripts/drift_extract.py) and writes
<out_dir>/<run>/masks.npz (boolean scans x beams per key) and <out_dir>/<run>/per_scan.csv.
Projection, depth gate, ORACLE-A box and ORACLE-B truth are copied unchanged from scripts/drift_masks.py
(drift experiment, 2026-09-29), so only the detector differs:
  x_c = r cos(a) - 0.57, y_c = r sin(a); u = cx - fx y_c / x_c; a return is inside a box when x1 <= u <= x2;
  nearest = min x_c inside; mask every inside return with x_c <= nearest + 0.8. Only scans with a camera
  frame within 0.05 s are masked.
  ORACLE-A : the SUV's true footprint (visual mesh extent) projected into the image, same gate.
  ORACLE-B : truth = return inside the SUV footprint grown by 0.15 m, world position from the true ego pose,
             every scan. This is the ground truth for "correct" / "wrong" of every mask. (The Stage 2 lane
             band y 0.30..1.10 is a presence check only and is NOT used here.)
Detectors, all FP32 (half=False), imgsz 1280, predicted once at conf 0.001 then filtered per threshold
(ultralytics NMS keeps a box only against higher-scoring boxes, so filtering after NMS at 0.001 equals
predicting at the threshold; checked bit-exact against the drift experiment's YOLO mask on s1-s5):
  pretrained          yolov8n.pt (COCO), boxes of ANY class  thresholds 0.15 0.25 0.50
  main_seedA          fine-tuned, single class               thresholds 0.15 0.25 0.50 + chosen 0.462
  main_seedB                                                  thresholds 0.15 0.25 0.50 + chosen 0.463
  slivers_kept_seedA                                          thresholds 0.15 0.25 0.50 + chosen 0.362
Also writes <run_dir>/extract/masks_yolo_ft.npz (key yolo_ft = main_seedA at 0.462) when --drift is given,
for the drift retest (scripts/drift_make_bags.py --masks).
Usage: stage4_masks.py <out_dir> [--drift] <run_dir> [<run_dir> ...]
"""
import csv, json, os, sys, time
import numpy as np
import torch
from ultralytics import YOLO

R_ = os.path.expanduser('~/thesis_data/yolo_train/runs')
DETS = {'pretrained': (os.path.expanduser('~/thesis_data/yolo_offline/yolov8n.pt'), (0.15, 0.25, 0.5)),
        'main_seedA': (f'{R_}/main_seedA/weights/best.pt', (0.15, 0.25, 0.5, 0.462)),
        'main_seedB': (f'{R_}/main_seedB/weights/best.pt', (0.15, 0.25, 0.5, 0.463)),
        'slivers_kept_seedA': (f'{R_}/slivers_kept_seedA/weights/best.pt', (0.15, 0.25, 0.5, 0.362))}
CAM_OFF_X, CAM_OFF_Y, DEPTH_TOL = 0.57, 0.0, 0.8
IMGSZ = 1280
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
B_MARGIN = 0.15
CLIP_XC = 0.05


def key(det, t):
    return f'{det}@{t:g}'


def run_one(run, out_root, models, drift):
    name = os.path.basename(run.rstrip('/'))
    ex = os.path.join(run, 'extract')
    z = np.load(os.path.join(ex, 'scans.npz'))
    cam = json.load(open(os.path.join(ex, 'camera_info.json')))
    FX, CX, W = float(cam['fx']), float(cam['cx']), int(cam['width'])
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

    # detector boxes per paired scan, predicted once at conf 0.001, FP32
    boxes = {d: [[] for _ in range(N)] for d in models}
    paired = [i for i in range(N) if img_idx[i] >= 0]
    for d, m in models.items():
        for s in range(0, len(paired), 16):
            ch = paired[s:s + 16]
            res = m.predict([os.path.join(ex, 'frames', f'{i:05d}.png') for i in ch], imgsz=IMGSZ, conf=0.001,
                            half=False, device=0, verbose=False)
            for i, rr in zip(ch, res):
                boxes[d][i] = [(float(b[0]), float(b[2]), float(c)) for b, c in
                               zip(rr.boxes.xyxy.cpu().numpy(), rr.boxes.conf.cpu().numpy())]
    keys = [key(d, t) for d in models for t in DETS[d][1]] + ['oracle_a', 'oracle_b']
    mats = {k: np.zeros((N, M), bool) for k in keys}
    rows = []
    y0 = json.load(open(os.path.join(run, 'params.json'))).get('suv_y0') if os.path.exists(os.path.join(run, 'params.json')) else (0.8 if name.startswith('s') else None)
    for i in range(N):
        r = R[i]
        ang = z['angle_min'][i] + z['angle_inc'][i] * np.arange(M)
        finite = np.isfinite(r)
        rr = np.where(finite, r, 0.0)
        xc = rr * np.cos(ang) - CAM_OFF_X
        yc = rr * np.sin(ang) - CAM_OFF_Y
        with np.errstate(divide='ignore', invalid='ignore'):
            u = np.where(xc > 0, CX - FX * yc / np.where(xc > 0, xc, 1.0), np.nan)
        truth = np.zeros(M, bool)
        rng = float('nan')
        if not np.isnan(suv[i, 0]):
            a = ego[i, 2] + ang
            wx, wy = ego[i, 0] + rr * np.cos(a), ego[i, 1] + rr * np.sin(a)
            dx, dy = wx - suv[i, 0], wy - suv[i, 1]
            lx = dx * np.cos(suv[i, 2]) + dy * np.sin(suv[i, 2])
            ly = -dx * np.sin(suv[i, 2]) + dy * np.cos(suv[i, 2])
            truth = finite & (lx >= FOOT_X[0] - B_MARGIN) & (lx <= FOOT_X[1] + B_MARGIN) & \
                (ly >= FOOT_Y[0] - B_MARGIN) & (ly <= FOOT_Y[1] + B_MARGIN)
            camx = ego[i, 0] + CAM_OFF_X * np.cos(ego[i, 2]); camy = ego[i, 1] + CAM_OFF_X * np.sin(ego[i, 2])
            rng = float(np.hypot(suv[i, 0] - camx, suv[i, 1] - camy))
        mats['oracle_b'][i] = truth
        if img_idx[i] >= 0:
            ab = oracle_a_box(i)
            if ab:
                mats['oracle_a'][i] = gate(xc, u, finite, ab[0], ab[1])
            for d in models:
                for t in DETS[d][1]:
                    m_ = np.zeros(M, bool)
                    for x1, x2, c in boxes[d][i]:
                        if c >= t:
                            m_ |= gate(xc, u, finite, x1, x2)
                    mats[key(d, t)][i] = m_
        in_view = truth & (xc > 0) & (u >= 0) & (u <= W - 1)
        row = dict(scan=i, stamp=f'{stamps[i]:.3f}', paired=int(img_idx[i] >= 0), suv_range=f'{rng:.3f}',
                   suv_y0='' if y0 is None else y0, truth=int(truth.sum()), truth_in_view=int(in_view.sum()))
        for k in keys[:-1]:
            mk = mats[k][i]
            row[f'{k}:masked'] = int(mk.sum()); row[f'{k}:correct'] = int((mk & truth).sum())
            row[f'{k}:wrong'] = int((mk & ~truth).sum())
        for d in models:
            row[f'{d}:boxes'] = ';'.join(f'{x1:.1f}-{x2:.1f}:{c:.3f}' for x1, x2, c in boxes[d][i] if c >= 0.15)
        rows.append(row)
    od = os.path.join(out_root, name)
    os.makedirs(od, exist_ok=True)
    np.savez_compressed(os.path.join(od, 'masks.npz'), stamps=stamps, **mats)
    with open(os.path.join(od, 'per_scan.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    if drift:
        p = os.path.join(ex, 'masks_yolo_ft.npz')
        if os.path.exists(p):
            sys.exit(f'{p} exists, refusing to overwrite')
        np.savez_compressed(p, stamps=stamps, yolo_ft=mats['main_seedA@0.462'])
    tr = int(mats['oracle_b'].sum())
    print(f'{name}: {N} scans, {len(paired)} paired, truth returns {tr}; ' + ', '.join(
        f'{k} {int(mats[k].sum())}/{int((mats[k] & mats["oracle_b"]).sum())}' for k in keys[:-1]) + ' (masked/correct)')


def main():
    out = sys.argv[1]
    args = sys.argv[2:]
    drift = '--drift' in args
    args = [a for a in args if a != '--drift']
    models = {d: YOLO(w) for d, (w, _) in DETS.items()}
    print(f'device {torch.cuda.get_device_name(0)}, FP32 (half=False), imgsz {IMGSZ}')
    for run in args:
        t0 = time.time()
        run_one(run, out, models, drift)
        print(f'   ({time.time() - t0:.0f} s)')


if __name__ == '__main__':
    main()
