#!/usr/bin/env python3
"""Check the auto-labels from yolo_autolabel.py against pretrained YOLOv8n and render review overlays.

Runs in ~/venvs/yolo_eval. Usage: yolo_label_check.py <stage_root> <weights.pt> <out_dir> <run> [<run> ...]
For every frame with status "label" or "too_small": YOLOv8n imgsz 1280 conf 0.15, boxes of ANY class (the
masking pipeline's setting). Each label is matched to the pretrained box with the highest IoU.
Reports, by camera-to-SUV range bin: label count and size, truncated count, pretrained overlap rate (IoU > 0),
IoU >= 0.5 rate, median IoU, and the median offset label - pretrained of the box centre (du, dv) and of the
width / height (dw, dh), which exposes a timing, extrinsic or height error in the labels.
Writes per_frame.csv and 20 overlay PNGs (2x upscaled): green = auto-label (dashed = full projected box
before image clipping), red = would-be label of an excluded too-small frame, yellow = pretrained boxes.
"""
import csv, os, sys, statistics as S
import cv2, numpy as np, torch
from ultralytics import YOLO

root, weights, out = sys.argv[1], sys.argv[2], sys.argv[3]
runs = sys.argv[4:]
os.makedirs(f'{out}/overlays', exist_ok=True)
BINS = ((18, 14), (14, 12), (12, 10), (10, 8), (8, 6), (6, 4), (4, 3), (3, 0))
model = YOLO(weights)
dev = 0 if torch.cuda.is_available() else 'cpu'


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


rows = []
for run in runs:
    for m in csv.DictReader(open(f'{root}/{run}/meta.csv')):
        if m['status'] not in ('label', 'too_small'):
            continue
        img = f'{root}/{run}/images/{m["name"]}.png' if m['status'] == 'label' else f'{root}/{run}/excluded_images/{m["name"]}.png'
        res = model.predict(img, imgsz=1280, conf=0.15, device=dev, verbose=False)[0]
        dets = [(*map(float, b), float(c), res.names[int(k)]) for b, c, k in
                zip(res.boxes.xyxy.cpu().numpy(), res.boxes.conf.cpu().numpy(), res.boxes.cls.cpu().numpy())]
        L = tuple(float(m[k]) for k in ('x1', 'y1', 'x2', 'y2'))
        best = max(dets, key=lambda d: iou(L, d[:4]), default=None)
        bi = iou(L, best[:4]) if best else 0.0
        r = dict(run=run, name=m['name'], img=img, status=m['status'], range=float(m['range_m']), x1=L[0], y1=L[1], x2=L[2], y2=L[3],
                 w=L[2] - L[0], h=L[3] - L[1], vis=float(m['vis_frac']), trunc=int(m['truncated']), n_det=len(dets), iou=bi,
                 full=tuple(float(m[k]) for k in ('full_u1', 'full_v1', 'full_u2', 'full_v2')), dets=dets)
        if best and bi > 0:
            r.update(du=(L[0] + L[2]) / 2 - (best[0] + best[2]) / 2, dv=(L[1] + L[3]) / 2 - (best[1] + best[3]) / 2,
                     dw=(L[2] - L[0]) - (best[2] - best[0]), dh=(L[3] - L[1]) - (best[3] - best[1]), cls=best[5], conf=best[4])
        rows.append(r)

med = lambda v: f'{S.median(v):+6.2f}' if v else '   n/a'
print(f'runs {runs}; YOLOv8n imgsz 1280 conf 0.15 any class on {torch.cuda.get_device_name(0) if dev == 0 else "CPU"}')
for status in ('label', 'too_small'):
    print(f'\n=== status "{status}" ({sum(1 for r in rows if r["status"] == status)} frames) ===')
    print(f'{"range m":>9} {"n":>5} {"trunc":>5} {"w px med [min-max]":>22} {"h px med [min-max]":>22} | {"overlap":>8} {"IoU>=.5":>8} {"IoU med":>7} | '
          f'{"du":>6} {"dv":>6} {"dw":>6} {"dh":>6}  (label - pretrained, px, overlapping frames)')
    for hi, lo in BINS:
        sel = [r for r in rows if r['status'] == status and lo <= r['range'] < hi]
        if not sel: continue
        ov = [r for r in sel if r['iou'] > 0]
        ws, hs = [r['w'] for r in sel], [r['h'] for r in sel]
        print(f'{lo:>3}-{hi:<3}   {len(sel):5d} {sum(r["trunc"] for r in sel):5d} {S.median(ws):7.1f} [{min(ws):5.1f}-{max(ws):5.1f}]   '
              f'{S.median(hs):7.1f} [{min(hs):5.1f}-{max(hs):5.1f}]   | {100 * len(ov) / len(sel):7.1f}% {100 * sum(r["iou"] >= 0.5 for r in sel) / len(sel):7.1f}% '
              f'{S.median([r["iou"] for r in ov]) if ov else 0:7.3f} | {med([r["du"] for r in ov])} {med([r["dv"] for r in ov])} {med([r["dw"] for r in ov])} {med([r["dh"] for r in ov])}')
lab = [r for r in rows if r['status'] == 'label']
for t in (6, 8, 10, 12):
    print(f'labels with min side >= {t:2d} px: {sum(min(r["w"], r["h"]) >= t for r in lab)} of {len(lab)}')
ov = [r for r in lab if r['iou'] > 0]
print(f'overall label vs pretrained: overlap {len(ov)}/{len(lab)}, IoU median {S.median([r["iou"] for r in ov]):.3f}, '
      f'IoU>=0.5 {sum(r["iou"] >= 0.5 for r in lab)}, du med {S.median([r["du"] for r in ov]):+.2f} dv med {S.median([r["dv"] for r in ov]):+.2f} '
      f'dw med {S.median([r["dw"] for r in ov]):+.2f} dh med {S.median([r["dh"] for r in ov]):+.2f} px')
cls = {}
for r in ov: cls[r['cls']] = cls.get(r['cls'], 0) + 1
print('class of the matched pretrained box:', dict(sorted(cls.items(), key=lambda x: -x[1])))
with open(f'{out}/per_frame.csv', 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['run', 'name', 'status', 'range_m', 'x1', 'y1', 'x2', 'y2', 'w', 'h', 'vis_frac', 'truncated', 'n_pretrained', 'best_iou', 'du', 'dv', 'dw', 'dh', 'cls', 'conf'])
    for r in rows:
        w.writerow([r['run'], r['name'], r['status'], f'{r["range"]:.3f}'] + [f'{r[k]:.2f}' for k in ('x1', 'y1', 'x2', 'y2', 'w', 'h')] +
                   [f'{r["vis"]:.3f}', r['trunc'], r['n_det'], f'{r["iou"]:.3f}'] + [f'{r[k]:.2f}' if k in r else '' for k in ('du', 'dv', 'dw', 'dh')] + [r.get('cls', ''), f'{r["conf"]:.2f}' if 'conf' in r else ''])

# ---- 20 overlays: mixed ranges across runs + edge cases ----
picks = []
def add(r, why):
    if r and all(p[0]['name'] != r['name'] for p in picks): picks.append((r, why))
for i, target in enumerate((14.5, 12.5, 11.0, 9.5, 8.0, 7.0, 6.0, 5.0, 4.2, 3.6, 3.2)):
    run = runs[i % len(runs)]
    c = [r for r in lab if r['run'] == run and not r['trunc']] or lab
    add(min(c, key=lambda r: abs(r['range'] - target)), f'range ~{target} m')
small = [r for r in lab if not r['trunc']]
add(min(small, key=lambda r: min(r['w'], r['h'])), 'smallest kept label')
ts = [r for r in rows if r['status'] == 'too_small']
add(min(ts, key=lambda r: r['range']), 'excluded too_small, nearest range')
add(max(ts, key=lambda r: min(r['w'], r['h'])), 'excluded too_small, largest box')
tr = sorted([r for r in lab if r['trunc']], key=lambda r: r['vis'])
add(tr[len(tr) // 2] if tr else None, 'truncated, median visible fraction')
add(tr[0] if tr else None, 'truncated, lowest visible fraction')
add(min([r for r in lab if not r['trunc']], key=lambda r: r['range']), 'nearest untruncated label')
add(min(ov, key=lambda r: r['iou']) if ov else None, 'lowest IoU vs pretrained (overlapping)')
nov = [r for r in lab if r['iou'] == 0 and r['n_det'] > 0]
add(max(nov, key=lambda r: min(r['w'], r['h'])) if nov else None, 'pretrained boxes present but none overlaps the label')
miss = [r for r in lab if r['n_det'] == 0]
add(max(miss, key=lambda r: min(r['w'], r['h'])) if miss else None, 'largest label with no pretrained box at all')
# edge case: first frame after the SUV has left the view (empty label right after the last positive)
meta0 = list(csv.DictReader(open(f'{root}/{runs[0]}/meta.csv')))
last = max(i for i, m in enumerate(meta0) if m['status'] == 'label')
nxt = next((m for m in meta0[last + 1:] if m['status'] == 'not_in_view'), None)
if nxt:
    img = f'{root}/{runs[0]}/images/{nxt["name"]}.png'
    res = model.predict(img, imgsz=1280, conf=0.15, device=dev, verbose=False)[0]
    dets = [(*map(float, b), float(c), res.names[int(k)]) for b, c, k in
            zip(res.boxes.xyxy.cpu().numpy(), res.boxes.conf.cpu().numpy(), res.boxes.cls.cpu().numpy())]
    add(dict(name=nxt['name'], img=img, status='not_in_view', range=float(nxt['range_m']), x1=0, y1=0, x2=0, y2=0, w=0, h=0,
             vis=0.0, trunc=0, n_det=len(dets), iou=0.0, full=(0, 0, 0, 0), dets=dets), 'first frame after the SUV left the view (empty label)')
for k, (r, why) in enumerate(picks[:20]):
    im = cv2.resize(cv2.imread(r['img']), None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    col = (0, 200, 0) if r['status'] == 'label' else (0, 0, 230)
    f = [int(round(2 * v)) for v in r['full']]
    if r['trunc']:
        for x in range(f[0], f[2], 12): cv2.line(im, (x, f[1]), (min(x + 6, f[2]), f[1]), col, 1); cv2.line(im, (x, f[3]), (min(x + 6, f[2]), f[3]), col, 1)
        for y in range(f[1], f[3], 12): cv2.line(im, (f[0], y), (f[0], min(y + 6, f[3])), col, 1); cv2.line(im, (f[2], y), (f[2], min(y + 6, f[3])), col, 1)
    if r['w'] > 0: cv2.rectangle(im, (int(2 * r['x1']), int(2 * r['y1'])), (int(2 * r['x2']), int(2 * r['y2'])), col, 2)
    for d in r['dets']:
        cv2.rectangle(im, (int(2 * d[0]), int(2 * d[1])), (int(2 * d[2]), int(2 * d[3])), (0, 215, 255), 1)
        cv2.putText(im, f'{d[5]} {d[4]:.2f}', (int(2 * d[0]), int(2 * d[3]) + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 215, 255), 1, cv2.LINE_AA)
    txt = [f'{r["name"]}  {why}', f'status {r["status"]}  range {r["range"]:.2f} m  box {r["w"]:.1f} x {r["h"]:.1f} px  vis {r["vis"]:.2f}  IoU vs pretrained {r["iou"]:.2f}',
           'green = auto-label (dashed = full box before clipping), red = excluded too_small, yellow = pretrained YOLOv8n']
    cv2.rectangle(im, (0, 0), (1280, 78), (0, 0, 0), -1)
    for j, s_ in enumerate(txt): cv2.putText(im, s_, (8, 22 + 24 * j), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    fn = f'{out}/overlays/{k + 1:02d}_{r["name"]}_{r["range"]:.1f}m.png'; cv2.imwrite(fn, im)
    print(f'overlay {k + 1:02d}: {os.path.basename(fn)}  ({why})')
