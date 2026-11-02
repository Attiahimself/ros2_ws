#!/usr/bin/env python3
"""LiDAR masks of a camera layout from real detections (YOLO) and from perfect boxes (ORACLE), per scan.
Runs in ~/venvs/yolo_eval (ultralytics, no ROS). Inputs per SUV recording <run_dir>: extract/scans.npz
(drift_extract.py: ranges, angles, laser pose in base_link), frames.csv + frames_<cam>/ (paired_frame_saver.py: the
frame of each camera nearest each scan stamp, |dt| <= 0.05 s), and the labeller's meta.csv per camera (cam_autolabel.py).
Scan <-> frame: by scan stamp (|difference| < 1 ms); a scan without a saved frame of a camera gets no box from it.
Boxes (horizontal extent [x1, x2] is all the masking uses):
  YOLO   : the detector's boxes on the scan-paired frame, conf >= <thr>, imgsz 1280, FP32 (ultralytics predict defaults)
  ORACLE : the perfect box of the visible SUV mesh at the IMAGE stamp (cam_autolabel.py vertex label, meta.csv x1..x2),
           for every frame with any SUV vertex visible - statuses label, too_small, sliver, occluded; i.e. what a
           perfect detector would return on that image, also for SUVs too small or too truncated for the dataset
Masking (the cross-modal rule, depth gate <gate> m): every finite return is put into base_link with the laser pose and
into the camera frame (mount x, y, yaw; x_c forward, y_c left); u = cx - fx y_c / x_c for x_c > 0; inside a box if
x1 <= u <= x2; nearest = min x_c inside that box; masked if x_c <= nearest + gate. Union over the boxes of all
cameras.
Writes <run_dir>/extract/masks_<name>.npz (key <name>, boolean scans x beams, stamps) for drift_make_bags.py --masks,
extract/dets_<name>.csv for YOLO (one row per detection at or above the threshold: cam, frame, scan_stamp, conf, x1..y2),
and prints masked / correct / wrong vs the ORACLE-B truth (extract/masks.npz oracle_b: SUV footprint + 0.15 m from the
true poses; a grazing-wall beam can only count as wrong, never as an SUV point).
Usage: cam_yolo_masks.py <run_dir> <label_root> <name> yolo <weights.pt> <thr> [gate]
       cam_yolo_masks.py <run_dir> <label_root> <name> oracle [gate]
"""
import csv, math, os, sys, time
import numpy as np

run, lroot, name, kind = sys.argv[1:5]
if kind == 'yolo':
    weights, THR = sys.argv[5], float(sys.argv[6]); GATE = float(sys.argv[7]) if len(sys.argv) > 7 else 0.6
else:
    GATE = float(sys.argv[5]) if len(sys.argv) > 5 else 0.6
W, H, FX, CX = 1280, 960, 369.50416564941406, 640.0
CAMS = {'camera_front': (0.37, 0.0, 0.0), 'camera_rear': (-0.02, 0.0, math.pi)}
rec = os.path.basename(os.path.normpath(run))
z = np.load(os.path.join(run, 'extract', 'scans.npz'))
stamps, R = z['stamps'], z['ranges']
N, M = R.shape
LX, LY, LW = z['laser']
truth = np.load(os.path.join(run, 'extract', 'masks.npz'))['oracle_b']
frames = {}
for r in csv.DictReader(open(os.path.join(run, 'frames.csv'))):
    if r['saved'] == '1':
        frames[(r['cam'], round(float(r['scan_stamp']), 3))] = int(r['scan_index'])
meta = {c: {r['name']: r for r in csv.DictReader(open(os.path.join(lroot, f'{rec}_{c}', 'meta.csv')))} for c in CAMS}
if kind == 'yolo':
    from ultralytics import YOLO
    model = YOLO(weights)
mask = np.zeros((N, M), bool)
n_boxes = {c: 0 for c in CAMS}; n_frames = {c: 0 for c in CAMS}
dets = []
t0 = time.perf_counter()
for i in range(N):
    ang = z['angle_min'][i] + z['angle_inc'][i] * np.arange(M)
    finite = np.isfinite(R[i]); rr = np.where(finite, R[i], 0.0)
    bx, by = LX + rr * np.cos(LW + ang), LY + rr * np.sin(LW + ang)
    for cam, (mx, my, myaw) in CAMS.items():
        k = frames.get((cam, round(float(stamps[i]), 3)))
        if k is None:
            continue
        n_frames[cam] += 1
        fname = f'{rec}_{cam}_{k:05d}'
        if kind == 'yolo':
            res = model.predict(os.path.join(run, f'frames_{cam}', f'{k:05d}.png'), imgsz=1280, conf=THR, device=0, verbose=False)[0]
            boxes = [(b[0], b[2]) for b in res.boxes.xyxy.cpu().numpy()]
            dets += [(cam, k, f'{stamps[i]:.3f}', f'{c:.4f}', *(f'{v:.2f}' for v in b)) for c, b in zip(res.boxes.conf.cpu().tolist(), res.boxes.xyxy.cpu().tolist())]
        else:
            m = meta[cam].get(fname)
            boxes = [(float(m['x1']), float(m['x2']))] if m and m.get('x1') else []
        if not boxes:
            continue
        n_boxes[cam] += len(boxes)
        xc = (bx - mx) * math.cos(myaw) + (by - my) * math.sin(myaw)
        yc = -(bx - mx) * math.sin(myaw) + (by - my) * math.cos(myaw)
        with np.errstate(divide='ignore', invalid='ignore'):
            u = np.where(xc > 0, CX - FX * yc / np.where(xc > 0, xc, 1.0), np.nan)
        for x1, x2 in boxes:
            inside = finite & (xc > 0) & (u >= x1) & (u <= x2)
            if inside.any():
                mask[i] |= inside & (xc <= xc[inside].min() + GATE)
dt = time.perf_counter() - t0
out = os.path.join(run, 'extract', f'masks_{name}.npz')
if os.path.exists(out):
    sys.exit(f'{out} exists, refusing to overwrite')
np.savez_compressed(out, stamps=stamps, **{name: mask})
if kind == 'yolo':
    with open(os.path.join(run, 'extract', f'dets_{name}.csv'), 'w', newline='') as f:
        csv.writer(f).writerows([('cam', 'frame', 'scan_stamp', 'conf', 'x1', 'y1', 'x2', 'y2')] + dets)
tr, mk = int(truth.sum()), int(mask.sum()); cor = int((mask & truth).sum())
print(f'{rec} {name} ({kind}{", thr " + str(THR) if kind == "yolo" else ""}, gate {GATE}): scans {N}, frames used {n_frames}, boxes {n_boxes}; '
      f'truth {tr}, masked {mk}, correct {cor}, wrong {mk - cor}; share of SUV returns masked {100 * cor / tr:.2f} %, precision '
      f'{100 * cor / mk if mk else float("nan"):.2f} %; {dt:.1f} s')
