#!/usr/bin/env python3
"""Detector results of the lead-car study (2026-11-05) from speed_detector_eval.py's detector_frames.csv (SCENARIOS=run:
seed A, threshold 0.458, FP32, imgsz 1280, every scan-paired frame the masking used; hit = IoU >= 0.5 with the vertex label;
excluded statuses count neither way). No ROS.
Per camera and pooled: hits / labelled frames, FP on negative frames, extra FP on positive frames, lowest correct confidence,
excluded frames and detections on them; hits by range bin (meta.csv range_m: SUV from the camera), finer below 2.5 m;
per seed. View of the SUV (true poses, extract/scans.npz ego_track / suv_track at the frame's scan stamp): aspect = angle
between the SUV's heading and the direction from the SUV to the camera, 180 deg = seen exactly from behind, 0 = from the
front; listed per camera for the labelled frames (the training set, A4, had the SUV head-on and passing, not from behind).
Usage: leadcar_detector_check.py <detector_dir> <root> <seed> [<seed> ...]
"""
import collections, csv, math, os, sys
import numpy as np

an, root = sys.argv[1:3]
seeds = [int(s) for s in sys.argv[3:]]
FR = [f for f in csv.DictReader(open(os.path.join(an, 'detector_frames.csv'))) if int(f['seed']) in seeds]
WR = [w for w in csv.DictReader(open(os.path.join(an, 'detector_wrong.csv'))) if int(w['seed']) in seeds]
MOUNT = {'front': (0.37, 0.0, 0.0), 'rear': (-0.02, 0.0, math.pi)}
RB = [(0, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 2.5), (2.5, 4), (4, 6), (6, 8), (8, 10), (10, 99)]

# aspect per labelled frame
asp = {}
for s in seeds:
    run = os.path.join(root, f's{s}_suv')
    z = np.load(os.path.join(run, 'extract', 'scans.npz'))
    et, st = z['ego_track'], z['suv_track']
    stamp = {(r['cam'][7:], int(r['scan_index'])): float(r['scan_stamp']) for r in csv.DictReader(open(os.path.join(run, 'frames.csv')))}
    for f in FR:
        if int(f['seed']) != s or f['status'] != 'label':
            continue
        t = stamp[(f['cam'], int(f['frame']))]
        ex, ey = np.interp(t, et[:, 0], et[:, 1]), np.interp(t, et[:, 0], et[:, 2])
        ew = np.interp(t, et[:, 0], np.unwrap(et[:, 3]))
        sx, sy = np.interp(t, st[:, 0], st[:, 1]), np.interp(t, st[:, 0], st[:, 2])
        sw = np.interp(t, st[:, 0], np.unwrap(st[:, 3]))
        mx, my, mw = MOUNT[f['cam']]
        cx, cy = ex + math.cos(ew) * mx - math.sin(ew) * my, ey + math.sin(ew) * mx + math.cos(ew) * my
        a = math.degrees(abs((math.atan2(cy - sy, cx - sx) - sw + math.pi) % (2 * math.pi) - math.pi))
        asp[(s, f['cam'], f['frame'])] = a

num = lambda v: float('nan') if v in ('', None) else float(v)
print(f'seeds {seeds}: {len(FR)} frames')
print('\n| camera | hits | hit rate % | FP on negatives | negative frames | extra FP on positives | lowest correct conf | excluded frames (statuses) | detections on excluded |\n|---|---|---|---|---|---|---|---|---|')
for cam in ('front', 'rear', 'both'):
    c = [f for f in FR if cam == 'both' or f['cam'] == cam]
    pos = [f for f in c if f['status'] == 'label']; neg = [f for f in c if f['status'] == 'not_in_view']
    exc = [f for f in c if f['status'] not in ('label', 'not_in_view')]
    h = sum(int(f['hit']) for f in pos)
    low = min((num(f['match_conf']) for f in pos if f['hit'] == '1'), default=float('nan'))
    print(f"| {cam} | {h}/{len(pos)} | {100 * h / len(pos):.2f} |" if pos else f'| {cam} | 0/0 | n/a |', end='')
    print(f" {sum(int(f['n_fp']) for f in neg)} | {len(neg)} | {sum(int(f['n_fp']) for f in pos)} | {low:.3f} | {len(exc)} "
          f"({dict(collections.Counter(f['status'] for f in exc))}) | {sum(int(f['n_det']) for f in exc)} |")
print('\nhits by range bin (m from camera), hits/labelled')
print('| camera | ' + ' | '.join(f'{a}-{b if b < 99 else "..."}' for a, b in RB) + ' |\n|---|' + '---|' * len(RB))
for cam in ('front', 'rear'):
    pos = [f for f in FR if f['cam'] == cam and f['status'] == 'label']
    print(f'| {cam} | ' + ' | '.join(f"{sum(int(f['hit']) for f in pos if a <= num(f['range_m']) < b)}/{sum(1 for f in pos if a <= num(f['range_m']) < b)}" for a, b in RB) + ' |')
print('\nper seed: front hits/labelled, front FP, rear labelled, rear FP on negatives, IoU of front hits min / median, range_m front min..max')
for s in seeds:
    fp_ = [f for f in FR if int(f['seed']) == s and f['cam'] == 'front' and f['status'] == 'label']
    rr = [f for f in FR if int(f['seed']) == s and f['cam'] == 'rear']
    ious = [num(f['iou']) for f in fp_ if f['hit'] == '1']
    rng = [num(f['range_m']) for f in fp_]
    print(f"  seed {s}: front {sum(int(f['hit']) for f in fp_)}/{len(fp_)}, FP {sum(int(f['n_fp']) for f in FR if int(f['seed']) == s and f['cam'] == 'front')}; "
          f"rear labelled {sum(1 for f in rr if f['status'] == 'label')}, FP {sum(int(f['n_fp']) for f in rr)}; "
          f"IoU min {min(ious, default=float('nan')):.3f} median {np.median(ious) if ious else float('nan'):.3f}; range {min(rng, default=float('nan')):.2f}..{max(rng, default=float('nan')):.2f} m")
print('\nview of the SUV in labelled frames: aspect (180 = from behind), per camera: n, min, 5 %, median, max')
for cam in ('front', 'rear'):
    v = np.array([a for (s, c, k), a in asp.items() if c == cam])
    if len(v):
        print(f'  {cam}: {len(v)} frames, {v.min():.1f} / {np.percentile(v, 5):.1f} / {np.median(v):.1f} / {v.max():.1f} deg; '
              f'within 150-180 deg (rear view): {int((v >= 150).sum())}')
    else:
        print(f'  {cam}: no labelled frames')
miss = [f for f in FR if f['status'] == 'label' and f['hit'] != '1']
print(f'\nmissed labelled frames: {len(miss)}')
for f in miss[:30]:
    print(f"  seed {f['seed']} {f['cam']} frame {f['frame']}: range {f['range_m']} m, best IoU {f['iou']}, top conf {f['top_conf']}, n_det {f['n_det']}, aspect {asp.get((int(f['seed']), f['cam'], f['frame']), float('nan')):.1f}")
print('\nwrong masked returns per seed (masks & ~ORACLE-B truth): ' + '; '.join(f"seed {w['seed']}: {w['wrong']} (side walls {w['side_walls']}, end walls {w['end_walls']}, parked {w['parked_boxes']}, near SUV {w['near_suv']}, other {w['other']})" for w in WR))
