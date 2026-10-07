#!/usr/bin/env python3
"""Stage 4: frame-level detection evaluation on the TEST recordings only. Runs in ~/venvs/yolo_eval.

Usage: stage4_detect.py predict <dataset_dir> <out_dir>     (cache every model's boxes, FP32, conf 0.001)
       stage4_detect.py report  <dataset_dir> <out_dir>     (tables, listings, hard cases from the cache)
Frames: <dataset_dir>/images/{test,test_baseline} = every frame the labeller kept in x1-x3, xn1 (test) and
s1-s5, n1-n5 (test_baseline): SUV frames with a label (min side >= 6 px, visible >= 25 %, not fully occluded)
and SUV-free frames. Excluded frames (too small, slivers, pre-placement, static start) are not scored.
Labels are the MAIN labels for every model (same ground truth for main and ablation).
Models (all FP32, imgsz 1280; predicted once at conf 0.001, then filtered per threshold):
  pretrained (yolov8n.pt, COCO, a box of ANY class counts), main_seedA, main_seedB, slivers_kept_seedA.
Thresholds: 0.15 0.25 0.50 for every model (the common ones, used for comparisons) and each fine-tuned
model's val-chosen threshold (0.462 / 0.463 / 0.362), reported separately.
Matching per frame at threshold t (boxes with conf >= t):
  SUV frame : HIT if a box has IoU >= 0.5 with the label (the highest-confidence such box is the TP);
              every other box is a FP. MISS otherwise. Also reported: OVERLAP hit (IoU > 0), the
              masking-relevant weaker criterion.
  free frame: every box is a FP.
Range = camera to SUV centre (labeller meta.csv); lateral position = the recording's SUV y0 (s-runs 0.80).
"""
import csv, json, math, os, sys
from collections import defaultdict

W, H = 640, 480
R_ = os.path.expanduser('~/thesis_data/yolo_train/runs')
MODELS = {'pretrained': os.path.expanduser('~/thesis_data/yolo_offline/yolov8n.pt'),
          'main_seedA': f'{R_}/main_seedA/weights/best.pt', 'main_seedB': f'{R_}/main_seedB/weights/best.pt',
          'slivers_kept_seedA': f'{R_}/slivers_kept_seedA/weights/best.pt'}
CHOSEN = {'main_seedA': 0.462, 'main_seedB': 0.463, 'slivers_kept_seedA': 0.362}
COMMON = (0.15, 0.25, 0.5)
SPLITS = ('test', 'test_baseline')
LABEL_ROOT = {'test': os.path.expanduser('~/thesis_data/yolo_train/stage2_labels'),
              'test_baseline': os.path.expanduser('~/thesis_data/yolo_train/stage1')}
RUNS_DIR = os.path.expanduser('~/thesis_data/yolo_train/stage2/runs')
BINS = ((14, 17.5), (12, 14), (10, 12), (8, 10), (6, 8), (4, 6), (3, 4), (2, 3))


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def frames(ds):
    meta = {}
    out = []
    for sp in SPLITS:
        for f in sorted(os.listdir(os.path.join(ds, 'images', sp))):
            name = f[:-4]; run = name.rsplit('_', 1)[0]
            if (sp, run) not in meta:
                meta[(sp, run)] = {m['name']: m for m in csv.DictReader(open(f'{LABEL_ROOT[sp]}/{run}/meta.csv'))}
                pj = os.path.join(RUNS_DIR, run, 'params.json')
                meta[(sp, run, 'y0')] = json.load(open(pj)).get('suv_y0') if os.path.exists(pj) else (0.8 if run.startswith('s') else None)
            m = meta[(sp, run)][name]
            lab = open(os.path.join(ds, 'labels', sp, name + '.txt')).read().split()
            gt = None
            if lab:
                _, xc, yc, w, h = map(float, lab)
                gt = ((xc - w / 2) * W, (yc - h / 2) * H, (xc + w / 2) * W, (yc + h / 2) * H)
            out.append(dict(split=sp, run=run, name=name, img=os.path.join(ds, 'images', sp, f), gt=gt,
                            range=float(m['range_m']) if m['range_m'] else float('nan'),
                            vis=float(m['vis_frac']), trunc=m['truncated'] == '1', y0=meta[(sp, run, 'y0')]))
    return out


def predict(ds, out):
    import torch
    from ultralytics import YOLO
    fr = frames(ds)
    os.makedirs(out, exist_ok=True)
    for mname, w in MODELS.items():
        p = os.path.join(out, f'boxes_{mname}.csv')
        if os.path.exists(p):
            print(f'{p} exists, skipped'); continue
        m = YOLO(w)
        with open(p + '.part', 'w', newline='') as fh:
            wr = csv.writer(fh); wr.writerow(['name', 'x1', 'y1', 'x2', 'y2', 'conf', 'cls'])
            for s in range(0, len(fr), 32):
                ch = fr[s:s + 32]
                for f, r in zip(ch, m.predict([c['img'] for c in ch], imgsz=1280, conf=0.001, half=False, device=0, verbose=False)):
                    for b, c, k in zip(r.boxes.xyxy.cpu().tolist(), r.boxes.conf.cpu().tolist(), r.boxes.cls.cpu().tolist()):
                        wr.writerow([f['name']] + [f'{v:.2f}' for v in b] + [f'{c:.5f}', r.names[int(k)]])
        os.rename(p + '.part', p)
        print(f'{mname}: {len(fr)} frames predicted (FP32, {torch.cuda.get_device_name(0)})')


def evaluate(fr, boxes, t):
    """Per frame: (hit, overlap_hit, tp_conf, best_iou, best_iou_conf, [fp boxes])."""
    res = {}
    for f in fr:
        bs = [b for b in boxes.get(f['name'], []) if b[4] >= t]
        tp = None
        if f['gt']:
            cand = [b for b in bs if iou(b, f['gt']) >= 0.5]
            tp = max(cand, key=lambda b: b[4]) if cand else None
        fps = [b for b in bs if b is not tp]
        best = max(bs, key=lambda b: iou(b, f['gt'])) if (f['gt'] and bs) else None
        res[f['name']] = dict(hit=tp is not None, ovl=bool(f['gt'] and any(iou(b, f['gt']) > 0 for b in bs)),
                              tp_conf=tp[4] if tp else None, best_iou=iou(best, f['gt']) if best else 0.0,
                              best_conf=best[4] if best else None, fps=fps)
    return res


def report(ds, out):
    fr = frames(ds)
    boxes = {}
    for mname in MODELS:
        d = defaultdict(list)
        for r in csv.DictReader(open(os.path.join(out, f'boxes_{mname}.csv'))):
            d[r['name']].append((float(r['x1']), float(r['y1']), float(r['x2']), float(r['y2']), float(r['conf']), r['cls']))
        boxes[mname] = d
    thr = {m: list(COMMON) + ([CHOSEN[m]] if m in CHOSEN else []) for m in MODELS}
    E = {(m, t): evaluate(fr, boxes[m], t) for m in MODELS for t in thr[m]}
    pct = lambda a, b: f'{100 * a / b:6.2f}%' if b else '    n/a'

    def rate(sel, ev, k='hit'):
        return sum(ev[f['name']][k] for f in sel), len(sel)

    for sp in SPLITS:
        F = [f for f in fr if f['split'] == sp]
        P = [f for f in F if f['gt']]; N = [f for f in F if not f['gt']]
        print(f'\n{"=" * 120}\n{sp.upper()}: {len(F)} frames = {len(P)} SUV frames + {len(N)} SUV-free frames '
              f'({", ".join(sorted({f["run"] for f in F}))})')
        print(f'{"model":19s} {"conf":>5s} | {"hit IoU>=.5":>11s} {"2-10 m":>8s} {"10-17 m":>8s} | {"overlap":>8s} | '
              f'{"misses":>6s} | {"FP total":>8s} {"FP/frame":>8s} {"FP on free":>10s} {"FP/free fr":>10s} {"FP on SUV fr":>12s}')
        for m in MODELS:
            for t in thr[m]:
                ev = E[(m, t)]
                h, n = rate(P, ev); hn, nn = rate([f for f in P if f['range'] < 10], ev); hf, nf = rate([f for f in P if f['range'] >= 10], ev)
                o, _ = rate(P, ev, 'ovl')
                fpt = sum(len(ev[f['name']]['fps']) for f in F); fpn = sum(len(ev[f['name']]['fps']) for f in N)
                tag = ' (chosen)' if m in CHOSEN and t == CHOSEN[m] else ''
                print(f'{m:19s} {t:5.3f} | {pct(h, n):>11s} {pct(hn, nn):>8s} {pct(hf, nf):>8s} | {pct(o, n):>8s} | {n - h:6d} | '
                      f'{fpt:8d} {fpt / len(F):8.4f} {fpn:10d} {fpn / len(N) if N else float("nan"):10.4f} {fpt - fpn:12d}{tag}')
        print(f'\n{sp}: hit rate (IoU >= 0.5) by range bin, at the common thresholds and the chosen ones')
        hdr = ''.join(f'{f"{lo}-{hi:g} m":>13s}' for lo, hi in BINS)
        print(f'{"model":19s} {"conf":>5s} |{hdr}')
        print(f'{"(SUV frames)":25s} |' + ''.join(f'{len([f for f in P if lo <= f["range"] < hi]):13d}' for lo, hi in BINS))
        for m in MODELS:
            for t in thr[m]:
                ev = E[(m, t)]
                print(f'{m:19s} {t:5.3f} |' + ''.join(f'{pct(*rate([f for f in P if lo <= f["range"] < hi], ev)):>13s}' for lo, hi in BINS))
        if sp == 'test':
            print(f'\ntest: hit rate (IoU >= 0.5) by SUV lateral position y0 (one recording each: x3 0.55, x1 0.80, x2 1.05)')
            for m in MODELS:
                for t in thr[m]:
                    ev = E[(m, t)]
                    print(f'{m:19s} {t:5.3f} | ' + ' '.join(f'y0 {y:.2f}: {pct(*rate([f for f in P if f["y0"] == y], ev))} '
                                                           f'({len([f for f in P if f["y0"] == y])})' for y in (0.55, 0.8, 1.05)))
        # hard cases
        print(f'\n{sp}: HARD CASES, hit rate (IoU >= 0.5) and misses')
        groups = [('truncated SUV at 3-4 m', lambda f: f['trunc'] and 3 <= f['range'] < 4),
                  ('range 14-17.5 m (labels < 10 px tall)', lambda f: 14 <= f['range'] < 17.5),
                  ('label min side < 10 px (any range)', lambda f: min(f['gt'][2] - f['gt'][0], f['gt'][3] - f['gt'][1]) < 10)]
        if sp == 'test':
            groups.append(('SUV at y0 = 1.05 (x2)', lambda f: f['y0'] == 1.05))
        for gname, g in groups:
            sel = [f for f in P if g(f)]
            print(f'  {gname}: {len(sel)} frames')
            for m in MODELS:
                print(f'     {m:19s} ' + '  '.join(f'{t:.3f}: {pct(*rate(sel, E[(m, t)]))} ({len(sel) - rate(sel, E[(m, t)])[0]} miss)' for t in thr[m]))
    # listings
    for m in MODELS:
        for t in thr[m]:
            ev = E[(m, t)]
            p = os.path.join(out, f'list_{m}_{t:g}.csv')
            with open(p, 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['kind', 'split', 'run', 'frame', 'range_m', 'y0', 'label_w_px', 'label_h_px', 'vis_frac', 'truncated',
                            'conf', 'box_x1', 'box_y1', 'box_x2', 'box_w_px', 'box_h_px', 'iou_with_label', 'class'])
                for f in fr:
                    e = ev[f['name']]
                    lw = f'{f["gt"][2] - f["gt"][0]:.1f}' if f['gt'] else ''; lh = f'{f["gt"][3] - f["gt"][1]:.1f}' if f['gt'] else ''
                    base = [f['split'], f['run'], f['name'], f'{f["range"]:.2f}' if f['gt'] else '', f['y0'] if f['y0'] is not None else '',
                            lw, lh, f'{f["vis"]:.3f}' if f['gt'] else '', int(f['trunc'])]
                    if f['gt'] and not e['hit']:
                        w.writerow(['MISS'] + base + [f'{e["best_conf"]:.4f}' if e['best_conf'] is not None else 'no box',
                                                      '', '', '', '', '', f'{e["best_iou"]:.3f}', ''])
                    for b in e['fps']:
                        w.writerow(['FP'] + base + [f'{b[4]:.4f}', f'{b[0]:.1f}', f'{b[1]:.1f}', f'{b[2]:.1f}', f'{b[2] - b[0]:.1f}',
                                                    f'{b[3] - b[1]:.1f}', f'{iou(b, f["gt"]):.3f}' if f['gt'] else '', b[5]])
    print('\nlistings written: ' + ', '.join(sorted(x for x in os.listdir(out) if x.startswith('list_'))))


if __name__ == '__main__':
    {'predict': predict, 'report': report}[sys.argv[1]](sys.argv[2], sys.argv[3])
