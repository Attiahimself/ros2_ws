#!/usr/bin/env python3
"""Held-out TEST evaluation of camera-layout detectors (cam_build_dataset.py test split). Runs in ~/venvs/yolo_eval.
Per model (run dir; its threshold = the one chosen on VAL by yolo_val_select.py, read from <select_dir>/summary.json):
  every test image predicted at imgsz 1280, conf 0.001; detections at or above the threshold kept.
  positive frame: HIT if a kept detection has IoU >= 0.5 with the label (the highest-confidence such detection is the
  match; at most one SUV per frame); every other kept detection is a false positive (FP). Negative frame: every kept
  detection is a FP.
  hit rate by range of the SUV from the camera (meta.csv range_m), by camera, and for truncated labels (cut by the
  image border) vs untruncated, and for "near-edge" labels (box within 40 px of the left / right border)
  FP per frame on negative frames (by camera, and by recording kind: SUV recordings' out-of-view frames / no-SUV
  recordings), extra FPs per positive frame
  also hit rate at IoU >= 0.3 (a looser match, to separate missed SUVs from loosely placed boxes)
Inference time for the 2 images of one scan (front + rear, same scan index), on 200 test scans after 20 warm-up
scans, RTX 4060: (a) one predict call with both images (batch 2), (b) two sequential calls; FP32 and FP16 (half);
median and 90th percentile of wall time incl. pre- and post-processing, ultralytics predict defaults.
Usage: cam_test_eval.py <dataset_dir> <label_root> <select_dir> <out_json> <run_dir> [<run_dir> ...]
"""
import collections, csv, glob, json, os, statistics as S, sys, time
import numpy as np
import torch
from PIL import Image
from ultralytics import YOLO

ds, lroot, sel, out = sys.argv[1:5]
runs = sys.argv[5:]
summ = json.load(open(os.path.join(sel, 'summary.json')))
meta = {}
for f in glob.glob(os.path.join(lroot, '*', 'meta.csv')):
    for r in csv.DictReader(open(f)):
        meta[r['name']] = r
RB = [(0, 2.5), (2.5, 4), (4, 6), (6, 8), (8, 10), (10, 99)]


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


d = os.path.join(ds, 'images', 'test')
items = []
for f in sorted(os.listdir(d)):
    name = f[:-4]
    lab = open(os.path.join(ds, 'labels', 'test', name + '.txt')).read().split()
    gt = None
    if lab:
        iw, ih = Image.open(os.path.join(d, f)).size
        _, xc, yc, w, h = map(float, lab)
        gt = ((xc - w / 2) * iw, (yc - h / 2) * ih, (xc + w / 2) * iw, (yc + h / 2) * ih)
    items.append((name, os.path.join(d, f), gt))
res_all = {}
for run in runs:
    rn = os.path.basename(run.rstrip('/'))
    thr = summ[rn]['chosen']['conf']
    model = YOLO(os.path.join(run, 'weights', 'best.pt'))
    per = []
    for i in range(0, len(items), 16):
        ch = items[i:i + 16]
        for (name, p, gt), r in zip(ch, model.predict([c[1] for c in ch], imgsz=1280, conf=0.001, device=0, verbose=False)):
            dets = sorted([(c, b) for c, b in zip(r.boxes.conf.cpu().tolist(), r.boxes.xyxy.cpu().tolist()) if c >= thr], key=lambda x: -x[0])
            best = max((iou(b, gt) for _, b in dets), default=0.0) if gt else 0.0
            hit = gt is not None and best >= 0.5
            n_fp = len(dets) - (1 if hit else 0)
            m = meta[name]
            cam = 'front' if '_camera_front_' in name else 'rear'
            per.append(dict(name=name, cam=cam, pos=gt is not None, hit=hit, hit30=gt is not None and best >= 0.3, n_fp=n_fp,
                            range=float(m['range_m']) if m['range_m'] else None, trunc=m['truncated'] == '1',
                            edge=gt is not None and (gt[0] < 40 or gt[2] > 1280 - 40), kind='nosuv' if m['status'] == 'no_suv' else 'suv',
                            rec=name.split('_camera')[0], top_conf=dets[0][0] if dets else 0.0))
    P = [x for x in per if x['pos']]; N = [x for x in per if not x['pos']]
    rate = lambda xs, k='hit': (sum(x[k] for x in xs), len(xs), round(sum(x[k] for x in xs) / len(xs), 4) if xs else None)
    R = dict(threshold=thr, threshold_rule=summ[rn]['chosen']['rule'], n_images=len(per), n_pos=len(P), n_neg=len(N),
             hit=rate(P), hit_iou30=rate(P, 'hit30'),
             hit_by_camera={c: rate([x for x in P if x['cam'] == c]) for c in ('front', 'rear')},
             hit_by_range={f'{a}-{b}': rate([x for x in P if a <= x['range'] < b]) for a, b in RB},
             hit_by_range_camera={c: {f'{a}-{b}': rate([x for x in P if a <= x['range'] < b and x['cam'] == c]) for a, b in RB} for c in ('front', 'rear')},
             hit_truncated=rate([x for x in P if x['trunc']]), hit_untruncated=rate([x for x in P if not x['trunc']]),
             hit_near_edge=rate([x for x in P if x['edge']]),
             fp_per_neg_frame=round(sum(x['n_fp'] for x in N) / len(N), 5), neg_frames_with_fp=sum(x['n_fp'] > 0 for x in N),
             fp_per_neg_frame_by_camera={c: round(sum(x['n_fp'] for x in N if x['cam'] == c) / max(1, sum(1 for x in N if x['cam'] == c)), 5) for c in ('front', 'rear')},
             fp_per_neg_frame_by_kind={k: (sum(x['n_fp'] for x in N if x['kind'] == k), sum(1 for x in N if x['kind'] == k)) for k in ('suv', 'nosuv')},
             extra_fp_per_pos_frame=round(sum(x['n_fp'] for x in P) / len(P), 5),
             missed=[(x['name'], x['range'], x['cam'], round(x['top_conf'], 3)) for x in P if not x['hit']][:60],
             fp_frames=[(x['name'], x['n_fp'], round(x['top_conf'], 3)) for x in N if x['n_fp']][:60])
    # timing: 2 images per scan
    scans = collections.defaultdict(dict)
    for name, p, _ in items:
        rec, rest = name.split('_camera_')
        cam, idx = rest.rsplit('_', 1)
        scans[(rec, idx)][cam] = p
    pairs = [(v['front'], v['rear']) for k, v in sorted(scans.items()) if 'front' in v and 'rear' in v][:220]
    tm = {}
    for half in (False, True):
        mdl = YOLO(os.path.join(run, 'weights', 'best.pt'))
        for mode in ('batch2', 'sequential'):
            w = []
            for k, (a, b) in enumerate(pairs):
                torch.cuda.synchronize(); t = time.perf_counter()
                if mode == 'batch2':
                    mdl.predict([a, b], imgsz=1280, device=0, half=half, verbose=False)
                else:
                    mdl.predict(a, imgsz=1280, device=0, half=half, verbose=False); mdl.predict(b, imgsz=1280, device=0, half=half, verbose=False)
                torch.cuda.synchronize()
                if k >= 20:
                    w.append((time.perf_counter() - t) * 1e3)
            tm[f'{"fp16" if half else "fp32"}_{mode}'] = dict(n_scans=len(w), median_ms=round(S.median(w), 2), p90_ms=round(sorted(w)[int(0.9 * len(w))], 2))
    R['time_2_images_per_scan'] = tm
    R['gpu'] = torch.cuda.get_device_name(0)
    res_all[rn] = R
    print(rn, json.dumps({k: v for k, v in R.items() if k not in ('missed', 'fp_frames')}, indent=1))
json.dump(res_all, open(out, 'w'), indent=1)
