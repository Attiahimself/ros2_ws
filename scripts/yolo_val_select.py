#!/usr/bin/env python3
"""Stage 3: checkpoint and confidence threshold selection on the VAL split only, plus speed and curves.
Runs in ~/venvs/yolo_eval. Never reads test or test_baseline (the image list is built from images/val only).

Usage: yolo_val_select.py <out_dir> <run_dir>:<dataset_dir> [<run_dir>:<dataset_dir> ...]
Per run:
  checkpoint : best.pt = the epoch with the highest val fitness (0.1 mAP50 + 0.9 mAP50-95, ultralytics), read
               back from results.csv; epochs actually trained = rows of results.csv
  mAP        : ultralytics val on the val split with best.pt (imgsz 1280, conf 0.001, NMS IoU 0.7 defaults)
  threshold  : best.pt predicts every val image (imgsz 1280, conf 0.001); a detection is a TP if it is the
               highest-confidence detection with IoU >= 0.5 to the frame's label (one SUV per frame at most),
               every other detection is a FP. Swept over conf 0.01..0.95 in 0.01 steps.
               Chosen threshold: if every val FP scores below every val TP (an error-free range exists), the
               midpoint of that range (lowest TP conf + highest FP conf) / 2, i.e. the largest margin to an error
               on either side; otherwise the max-F1 grid threshold. (Max F1 alone is degenerate here: on val it
               is 1.0 across almost the whole grid.) P, R, F1, FP per frame on val negatives reported at the
               chosen threshold and at the Stage 4 thresholds 0.15 / 0.25 / 0.50.
  speed      : 300 val images, batch 1, imgsz 1280, after 30 warm-up frames, ultralytics predict defaults
               (FP32): median preprocess / inference / postprocess ms and median wall ms per frame; the
               pretrained yolov8n.pt is timed the same way for reference.
Writes <out_dir>/curves.png (all runs), <out_dir>/<run>_threshold_sweep.csv, <out_dir>/summary.json.
"""
import csv, json, os, statistics as S, sys, time
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import torch
from ultralytics import YOLO
from PIL import Image

PRETRAINED = os.path.expanduser('~/thesis_data/yolo_offline/yolov8n.pt')
W, H = 640, 480  # default; val_items reads each image's own size (2026-10-20: 1280 x 960 camera layouts)
THRS = [round(0.01 * i, 2) for i in range(1, 96)]


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy; u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def val_items(ds):
    d = os.path.join(ds, 'images', 'val')
    assert os.path.basename(os.path.dirname(d + '/')) == 'val'
    items = []
    for f in sorted(os.listdir(d)):
        lab = open(os.path.join(ds, 'labels', 'val', f[:-4] + '.txt')).read().split()
        gt = None
        if lab:
            iw, ih = Image.open(os.path.join(d, f)).size
            _, xc, yc, w, h = map(float, lab)
            gt = ((xc - w / 2) * iw, (yc - h / 2) * ih, (xc + w / 2) * iw, (yc + h / 2) * ih)
        items.append((os.path.join(d, f), gt))
    return items


def results_csv(run):
    rows = list(csv.DictReader(open(os.path.join(run, 'results.csv'))))
    return [{k.strip(): float(v) for k, v in r.items()} for r in rows]


def at_threshold(per, t, n_pos, n_neg):
    tp = sum(1 for _, m in per for c, h in m if c >= t and h)
    fp = sum(1 for _, m in per for c, h in m if c >= t and not h)
    fpn = sum(1 for g, m in per if not g for c, h in m if c >= t)
    p = tp / (tp + fp) if tp + fp else 1.0
    r = tp / n_pos
    f1 = 2 * p * r / (p + r) if p + r else 0.0
    return dict(conf=t, tp=tp, fp=fp, fn=n_pos - tp, precision=p, recall=r, f1=f1, fp_per_neg_frame=fpn / n_neg)


def sweep(model, items):
    per = []  # (gt present, [(conf, matched)])
    for i in range(0, len(items), 16):
        chunk = items[i:i + 16]
        for (img, gt), res in zip(chunk, model.predict([c[0] for c in chunk], imgsz=1280, conf=0.001, device=0, verbose=False)):
            dets = sorted(zip(res.boxes.conf.cpu().tolist(), res.boxes.xyxy.cpu().tolist()), key=lambda x: -x[0])
            m, used = [], False
            for c, b in dets:
                hit = gt is not None and not used and iou(b, gt) >= 0.5
                used |= hit
                m.append((c, hit))
            per.append((gt is not None, m))
    n_pos = sum(g for g, _ in per); n_neg = len(per) - n_pos
    rows = [at_threshold(per, t, n_pos, n_neg) for t in THRS]
    tps = [c for _, m in per for c, h in m if h]
    fps = [c for _, m in per for c, h in m if not h]
    gap = dict(lowest_tp_conf=min(tps), highest_fp_conf=max(fps, default=0.0), n_tp_detections=len(tps), n_fp_detections_at_0001=len(fps))
    if gap['lowest_tp_conf'] > gap['highest_fp_conf']:
        t = round((gap['lowest_tp_conf'] + gap['highest_fp_conf']) / 2, 3)
        chosen = dict(at_threshold(per, t, n_pos, n_neg), rule='midpoint of the val error-free range')
    else:
        chosen = dict(max(rows, key=lambda r: (round(r['f1'], 6), -r['conf'])), rule='max F1 (no error-free range on val)')
    return rows, n_pos, n_neg, gap, chosen


def speed(weights, items):
    m = YOLO(weights)
    imgs = [i[0] for i in items]
    for f in imgs[:30]:
        m.predict(f, imgsz=1280, device=0, verbose=False)
    pre, inf, post, wall = [], [], [], []
    for f in imgs[30:330]:
        torch.cuda.synchronize(); t = time.perf_counter()
        r = m.predict(f, imgsz=1280, device=0, verbose=False)[0]
        torch.cuda.synchronize(); wall.append((time.perf_counter() - t) * 1e3)
        pre.append(r.speed['preprocess']); inf.append(r.speed['inference']); post.append(r.speed['postprocess'])
    return dict(n=len(wall), preprocess_ms=S.median(pre), inference_ms=S.median(inf), postprocess_ms=S.median(post),
                wall_ms=S.median(wall), wall_ms_p90=sorted(wall)[int(0.9 * len(wall))])


def main():
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    runs = [a.split(':') for a in sys.argv[2:]]
    summary = {}
    for run, ds in runs:
        name = os.path.basename(run.rstrip('/'))
        rc = results_csv(run)
        fit = [0.1 * r['metrics/mAP50(B)'] + 0.9 * r['metrics/mAP50-95(B)'] for r in rc]
        best = max(range(len(rc)), key=lambda i: fit[i])
        info = json.load(open(os.path.join(run, 'train_info.json')))
        model = YOLO(os.path.join(run, 'weights', 'best.pt'))
        v = model.val(data=os.path.join(ds, 'data.yaml'), split='val', imgsz=1280, batch=8, device=0, plots=False,
                      verbose=False, project=out, name=f'{name}_val', exist_ok=True)
        items = val_items(ds)
        rows, n_pos, n_neg, gap, ch = sweep(model, items)
        with open(os.path.join(out, f'{name}_threshold_sweep.csv'), 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        at = {str(t): next(r for r in rows if r['conf'] == t) for t in (0.15, 0.25, 0.5)}
        summary[name] = dict(
            epochs_trained=len(rc), best_epoch=int(rc[best]['epoch']), best_fitness_csv=fit[best],
            train_wall_s=info['wall_s'], effective_batch=info['effective_batch'], seed=info['seed'],
            peak_mem_reserved_gib=info['peak_mem_reserved_gib'],
            val_images=len(items), val_positives=n_pos, val_negatives=n_neg,
            val_mAP50=float(v.box.map50), val_mAP50_95=float(v.box.map),
            ultralytics_val_P=float(v.box.mp), ultralytics_val_R=float(v.box.mr),
            error_free_range=gap, chosen=ch, at=at, speed=speed(os.path.join(run, 'weights', 'best.pt'), items))
        print(name, json.dumps(summary[name], indent=1))
    summary['pretrained_yolov8n_speed'] = speed(PRETRAINED, val_items(runs[0][1]))
    json.dump(summary, open(os.path.join(out, 'summary.json'), 'w'), indent=1)
    # curves
    keys = [('train/box_loss', 'val/box_loss'), ('train/cls_loss', 'val/cls_loss'), ('train/dfl_loss', 'val/dfl_loss'),
            ('metrics/precision(B)',), ('metrics/recall(B)',), ('metrics/mAP50(B)',), ('metrics/mAP50-95(B)',)]
    fig, axs = plt.subplots(2, 4, figsize=(18, 8)); axs = axs.ravel()
    for (run, _), col in zip(runs, ('tab:blue', 'tab:orange', 'tab:green', 'tab:red')):
        name = os.path.basename(run.rstrip('/')); rc = results_csv(run); ep = [r['epoch'] for r in rc]
        for ax, ks in zip(axs, keys):
            for k, ls in zip(ks, ('-', '--')):
                ax.plot(ep, [r[k] for r in rc], ls, color=col, lw=1.2, label=f'{name} {k.split("/")[0]}' if len(ks) > 1 else name)
            ax.set_title(ks[0].replace('train/', '').replace('metrics/', 'val ')); ax.set_xlabel('epoch')
        axs[6].axvline(summary[name]['best_epoch'], color=col, ls=':', lw=1)
    axs[0].legend(fontsize=7); axs[6].legend(fontsize=7)
    axs[7].axis('off')
    axs[7].text(0, 1, 'solid = train, dashed = val (losses)\nmetrics on VAL split\ndotted = best.pt epoch', va='top')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'curves.png'), dpi=110)
    print('pretrained speed', summary['pretrained_yolov8n_speed'])


if __name__ == '__main__':
    main()
