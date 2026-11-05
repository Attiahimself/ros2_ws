#!/usr/bin/env python3
"""Detector results of the speed scenarios, per SUV drive, from the masking run itself (extract/dets_yolo_2x120.csv: seed A,
threshold 0.458, FP32, imgsz 1280) and the vertex labels (cam_autolabel.py meta.csv). No ROS, no GPU.
Frames: the scan-paired frames the masking used (scan stamp matched as in cam_yolo_masks.py).
  positive frame : status label. HIT if a detection has IoU >= 0.5 with the label (highest confidence such detection is the
                   match, as cam_test_eval.py); every other detection on it is a false positive (FP).
  negative frame : status not_in_view; every detection is a FP.
  excluded frames: too_small, sliver, occluded, border_partial, marker_only, no_suv_pose: neither hit, miss nor FP; detections
                   there are counted apart (too_small: the SUV is real but under 6 px).
  range bins     : meta.csv range_m (SUV from the camera), the bins of cam_test_eval.py.
Wrong masked returns (masks & ~ORACLE-B truth) by what they hit, in world coordinates from the true pose (laser mount
applied): side walls, end walls, parked boxes (within 0.10 m of the surface), near the SUV (within 0.6 m of its centre, outside
the truth footprint + 0.15 m), other.
Writes <out>/detector_frames.csv (one row per frame) and <out>/detector_wrong.csv (one row per drive).
Usage: speed_detector_eval.py <root> <label_root> <out_dir> <seed> [<seed> ...]
"""
import csv, os, sys
import numpy as np

root, lroot, out = sys.argv[1:4]
seeds = [int(s) for s in sys.argv[4:]]
os.makedirs(out, exist_ok=True)
WALLS = [(-10.05, 10.05, 1.65, 1.75), (-10.05, 10.05, -1.75, -1.65)]
ENDS = [(-10.1, -10.0, -1.75, 1.75), (10.0, 10.1, -1.75, 1.75)]
BOXES = [(cx - 0.3, cx + 0.3, cy - 0.15, cy + 0.15) for cx, cy in [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]]


def rect_dist(x, y, rects):
    return np.min([np.hypot(np.maximum(np.maximum(r[0] - x, x - r[1]), 0), np.maximum(np.maximum(r[2] - y, y - r[3]), 0)) for r in rects], axis=0)


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


fr = csv.writer(open(os.path.join(out, 'detector_frames.csv'), 'w', newline=''))
fr.writerow(['scenario', 'seed', 'cam', 'frame', 'status', 'range_m', 'hit', 'iou', 'match_conf', 'top_conf', 'n_fp', 'n_det'])
wr = csv.writer(open(os.path.join(out, 'detector_wrong.csv'), 'w', newline=''))
wr.writerow(['scenario', 'seed', 'wrong', 'side_walls', 'end_walls', 'parked_boxes', 'near_suv', 'other'])
# SCENARIOS (environment, 2026-11-05): the sub-directories of <root> and <label_root> to evaluate (default S1 S2 S3 S4; the lead car: run)
for sc in os.environ.get('SCENARIOS', 'S1 S2 S3 S4').split():
    for s in seeds:
        run = os.path.join(root, sc, f's{s}_suv'); rec = f's{s}_suv'; ex = os.path.join(run, 'extract')
        z = np.load(os.path.join(ex, 'scans.npz'))
        st = {round(float(t), 3) for t in z['stamps']}
        dets = {}
        for r in csv.DictReader(open(os.path.join(ex, 'dets_yolo_2x120.csv'))):
            dets.setdefault((r['cam'], int(r['frame'])), []).append((float(r['conf']), tuple(float(r[k]) for k in ('x1', 'y1', 'x2', 'y2'))))
        used = {}
        for r in csv.DictReader(open(os.path.join(run, 'frames.csv'))):
            if r['saved'] == '1' and round(float(r['scan_stamp']), 3) in st:
                used[(r['cam'], int(r['scan_index']))] = 1
        for cam in ('camera_front', 'camera_rear'):
            meta = {m['name']: m for m in csv.DictReader(open(os.path.join(lroot, sc, f'{rec}_{cam}', 'meta.csv')))}
            for (c, k) in sorted(u for u in used if u[0] == cam):
                m = meta[f'{rec}_{cam}_{k:05d}']
                dd = sorted(dets.get((cam, k), []), key=lambda d: -d[0])
                hit, biou, mc = 0, '', ''
                if m['status'] == 'label':
                    gt = tuple(float(m[v]) for v in ('x1', 'y1', 'x2', 'y2'))
                    ious = [iou(b, gt) for _, b in dd]
                    biou = max(ious, default=0.0)
                    good = [d[0] for d, i in zip(dd, ious) if i >= 0.5]
                    if good:
                        hit, mc = 1, max(good)
                nfp = len(dd) - hit if m['status'] in ('label', 'not_in_view') else 0
                fr.writerow([sc, s, cam[7:], k, m['status'], m['range_m'], hit, biou, mc, dd[0][0] if dd else '', nfp, len(dd)])
        tr = np.load(os.path.join(ex, 'masks.npz'))['oracle_b']; mk = np.load(os.path.join(ex, 'masks_yolo_2x120.npz'))['yolo_2x120']
        i, j = np.nonzero(mk & ~tr)
        if len(i):
            LX, LY, LW = z['laser']; e = z['ego'][i]; su = z['suv'][i]
            ang = z['angle_min'][i] + z['angle_inc'][i] * j; r_ = z['ranges'][i, j]
            bx, by = LX + r_ * np.cos(LW + ang), LY + r_ * np.sin(LW + ang)
            wx, wy = e[:, 0] + np.cos(e[:, 2]) * bx - np.sin(e[:, 2]) * by, e[:, 1] + np.sin(e[:, 2]) * bx + np.cos(e[:, 2]) * by
            cl = np.full(len(i), 4)
            cl[np.hypot(wx - su[:, 0], wy - su[:, 1]) <= 0.6] = 3
            cl[rect_dist(wx, wy, BOXES) <= 0.10] = 2
            cl[rect_dist(wx, wy, ENDS) <= 0.10] = 1
            cl[rect_dist(wx, wy, WALLS) <= 0.10] = 0
            n = [int((cl == k).sum()) for k in range(5)]
        else:
            n = [0] * 5
        wr.writerow([sc, s, len(i)] + n)
print('done')
