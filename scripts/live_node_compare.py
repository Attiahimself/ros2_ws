#!/usr/bin/env python3
"""Compares the live node's /scan_filtered (live_node_feeder.py output) with the offline YOLO-2x120 masks, return by return
(docs/thesis_live_node_2026-11-07.md step 2). No ROS needed (numpy only).
  offline : <run_dir>/extract/masks_yolo_2x120.npz (cam_yolo_masks.py), its detections extract/dets_yolo_2x120.csv, the frame
            pairing frames.csv
  live    : <out_dir>/filtered.npz (stamps, ranges of /scan_filtered); live mask = ranges inf where the recorded range is finite
            (mask_value inf); <out_dir>/node_stats.csv (paired frame stamp, stale flag and boxes per camera)
Per scan of the recording (joined by stamp, 1 us): identical or not; returns differing. Cause class of every differing scan,
first match wins:
  not published  : no /scan_filtered with that stamp
  stale frame    : a camera has a paired frame offline (saved = 1) but none live, or the reverse
  frame pairing  : both have a frame, with different image stamps
  (without extract/dets_yolo_2x120.csv, as in the A5 drives, these two are one class)
  YOLO           : same frames, different boxes (x1, x2 at 0.01 px, or a different number of boxes): detector nondeterminism
  projection/gate: same frames and boxes, different mask (a logic difference)
SLAM-processed: the stamps of /pose in the offline YOLO-2x120 replay (replay_yolo_2x120_mu1/replay.npz, key pose).
Prints one summary line and writes <out_dir>/compare.csv (one row per differing scan).
Usage: live_node_compare.py <run_dir> <out_dir>
"""
import collections, csv, os, sys
import numpy as np

run, out = sys.argv[1:3]
z = np.load(os.path.join(run, 'extract', 'scans.npz'))
stamps, R = z['stamps'], z['ranges']
off = np.load(os.path.join(run, 'extract', 'masks_yolo_2x120.npz'))['yolo_2x120']
L = np.load(os.path.join(out, 'filtered.npz'))
live = {round(float(t), 6): r for t, r in zip(L['stamps'], L['ranges'])}
pair = {}
for r in csv.DictReader(open(os.path.join(run, 'frames.csv'))):
    pair[(r['cam'], round(float(r['scan_stamp']), 3))] = (r['saved'] == '1', round(float(r['img_stamp']), 6) if r['saved'] == '1' else None)
odets = collections.defaultdict(list)
have_dets = os.path.exists(os.path.join(run, 'extract', 'dets_yolo_2x120.csv'))   # A5 masks predate the detections file
if have_dets:
    for r in csv.DictReader(open(os.path.join(run, 'extract', 'dets_yolo_2x120.csv'))):
        odets[(r['cam'], round(float(r['scan_stamp']), 3))].append((r['x1'], r['x2']))
node = {}
for r in csv.DictReader(open(os.path.join(out, 'node_stats.csv'))):
    ld = collections.defaultdict(list)
    for d in filter(None, r['dets'].split(';')):
        c, v = d.split(':')
        x1, x2, _ = v.split(',')
        ld[c].append((x1, x2))
    node[round(float(r['scan_stamp']), 6)] = dict(r, boxes=ld)
pose = np.round(np.load(os.path.join(run, 'replay_yolo_2x120_mu1', 'replay.npz'))['pose'], 6)
pose = set(pose.tolist())
CAMS = ['camera_front', 'camera_rear']
rows, causes = [], collections.Counter()
n = ident = ndiff_ret = proc_diff = 0
for i, t in enumerate(stamps):
    k6, k3 = round(float(t), 6), round(float(t), 3)
    n += 1
    if k6 not in live:
        cause = 'not published'; nd = int(off[i].sum())
    else:
        lm = np.isinf(live[k6]) & np.isfinite(R[i][:len(live[k6])])
        nd = int((lm != off[i][:len(lm)]).sum())
        if nd == 0:
            ident += 1
            continue
        nr = node.get(k6)
        cause = 'projection/gate'
        for c in CAMS:
            saved, ost = pair.get((c, k3), (False, None))
            lstale = nr is None or nr[f'{c}_stale'] == '1'
            if saved == lstale:
                cause = 'stale frame'; break
            if saved and round(float(nr[f'{c}_img_stamp']), 6) != ost:
                cause = 'frame pairing'; break
        if cause == 'projection/gate' and not have_dets:
            cause = 'YOLO or projection/gate (no offline boxes)'
        if cause == 'projection/gate':
            for c in CAMS:
                if sorted(odets.get((c, k3), [])) != sorted(nr['boxes'].get(c, [])):
                    cause = 'YOLO'; break
    causes[cause] += 1
    ndiff_ret += nd
    p = k6 in pose
    proc_diff += int(p)
    rows.append((f'{t:.6f}', cause, nd, int(p)))
with open(os.path.join(out, 'compare.csv'), 'w', newline='') as f:
    csv.writer(f).writerows([('scan_stamp', 'cause', 'returns_differing', 'slam_processed')] + rows)
print(f'{os.path.basename(os.path.normpath(run))}: scans {n}, published {len(live)}, identical {ident} ({100 * ident / n:.2f} %), '
      f'differing {n - ident} (returns {ndiff_ret}); causes {dict(causes)}; differing scans SLAM processed {proc_diff} '
      f'(of {len(pose)} processed); offline masked {int(off.sum())}')
