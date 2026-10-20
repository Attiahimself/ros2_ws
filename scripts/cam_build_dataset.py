#!/usr/bin/env python3
"""Builds the single-class ("suv") YOLO dataset of a camera layout from cam_autolabel.py output, split BY RECORDING.
Both cameras of every recording go into the same split (one model for both cameras). System Python.
Splits: from the plan (cam_train_plan.py CSV): train / val / test recordings; a recording's frames of every camera
belong to its split, never divided by frame.
Frames: only frames the labeller kept (status label / not_in_view / no_suv); excluded frames (too_small, sliver,
occluded, marker_only, border_partial, pre-place, static start) never enter. The frames are already scan-paired at
10 Hz (paired_frame_saver.py), so no further subsampling.
  train, val : positives = every "label" frame
               negatives = 12.5 % of the split (N_neg = round(P * 0.125 / 0.875)), quota spread evenly over the
               split's (recording, camera) pairs that have negative frames, unused quota passed on; within a pair half
               the quota from "edge-box" frames (a parked box projects into the outer 80 px of the image: the old
               40 px of 640 scaled to 1280 px) and half from the rest, each half evenly spaced in time; a shortfall in
               one half is filled from the other
  test       : every kept frame (no negative cap), for the evaluation
Writes <out_dir>/images/<split>/*.png (symlinks), labels/<split>/*.txt (copies), data.yaml, negatives.txt,
counts.txt (printed too).
Usage: cam_build_dataset.py <plan.csv> <label_root> <out_dir> [layout]
"""
import csv, math, os, shutil, sys

plan, root, out = sys.argv[1], sys.argv[2], sys.argv[3]
LAYOUT = sys.argv[4] if len(sys.argv) > 4 else 'front_rear_120'
LAYOUTS = {'front_rear_120': dict(W=1280, H=960, FX=369.50416564941406, CX=640.0, CY=480.0,
                                  cams={'camera_front': (0.37, 0.0, 0.12, 0.0), 'camera_rear': (-0.02, 0.0, 0.12, math.pi)})}
L = LAYOUTS[LAYOUT]
W, H, FX, CX, CY = L['W'], L['H'], L['FX'], L['CX'], L['CY']
BASE_Z, NEAR, EDGE_PX, NEG_FRAC = 0.0625, 0.05, 80, 0.125
PARKED = [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]  # 0.6 x 0.3 x 0.3, z 0..0.3


def edge_box(m, mount):
    """True if a parked box is in view and its image bbox reaches into the outer EDGE_PX columns."""
    ex, ey, ew = float(m['ego_x']), float(m['ego_y']), float(m['ego_yaw'])
    mx, my, mz, myaw = mount
    for bx, by in PARKED:
        pts = []
        for dx in (-0.3, 0.3):
            for dy in (-0.15, 0.15):
                for z in (0.0, 0.3):
                    wx, wy = bx + dx - ex, by + dy - ey
                    px, py = math.cos(ew) * wx + math.sin(ew) * wy - mx, -math.sin(ew) * wx + math.cos(ew) * wy - my
                    xc, yc = math.cos(myaw) * px + math.sin(myaw) * py, -math.sin(myaw) * px + math.cos(myaw) * py
                    zc = z - BASE_Z - mz
                    if xc >= NEAR:
                        pts.append((CX - FX * yc / xc, CY - FX * zc / xc))
        if not pts:
            continue
        u1, u2 = max(min(p[0] for p in pts), 0), min(max(p[0] for p in pts), W)
        v1, v2 = max(min(p[1] for p in pts), 0), min(max(p[1] for p in pts), H)
        if u2 > u1 and v2 > v1 and (u1 < EDGE_PX or u2 > W - EDGE_PX):
            return True
    return False


def spaced(cands, n):
    if n >= len(cands):
        return list(cands)
    return [cands[int((i + 0.5) * len(cands) / n)] for i in range(n)]


if os.path.exists(out):
    sys.exit(f'{out} exists, refusing to overwrite')
splits = {}
for r in csv.DictReader(open(plan)):
    splits.setdefault(r['split'], []).append(r['name'])
chosen, counts = {}, []
for split in ('train', 'val', 'test'):
    units = [(rec, cam) for rec in splits[split] for cam in L['cams']]
    metas = {u: list(csv.DictReader(open(f'{root}/{u[0]}_{u[1]}/meta.csv'))) for u in units}
    pos = [(u, m) for u in units for m in metas[u] if m['status'] == 'label']
    cand = {u: [m for m in metas[u] if m['status'] in ('not_in_view', 'no_suv')] for u in units}
    neg = []
    if split == 'test':
        neg = [(u, m) for u in units for m in cand[u]]
    else:
        target = round(len(pos) * NEG_FRAC / (1 - NEG_FRAC))
        quota = {u: 0 for u in units if cand[u]}
        left = target
        while left > 0 and any(quota[u] < len(cand[u]) for u in quota):
            open_u = [u for u in quota if quota[u] < len(cand[u])]
            share = max(1, left // len(open_u))
            for u in open_u:
                add = min(share, len(cand[u]) - quota[u], left)
                quota[u] += add; left -= add
                if left == 0:
                    break
        for u, q in quota.items():
            mount = L['cams'][u[1]]
            e = [m for m in cand[u] if edge_box(m, mount)]
            o = [m for m in cand[u] if not edge_box(m, mount)]
            ne = min(len(e), q // 2 + q % 2); no = min(len(o), q - ne); ne = min(len(e), q - no)
            neg += [(u, m) for m in sorted(spaced(e, ne) + spaced(o, no), key=lambda m: float(m['stamp']))]
    n_edge = sum(edge_box(m, L['cams'][u[1]]) for u, m in neg)
    os.makedirs(f'{out}/images/{split}'); os.makedirs(f'{out}/labels/{split}')
    for u, m in pos + neg:
        d = f'{root}/{u[0]}_{u[1]}'
        os.symlink(f'{d}/images/{m["name"]}.png', f'{out}/images/{split}/{m["name"]}.png')
        shutil.copy(f'{d}/labels/{m["name"]}.txt', f'{out}/labels/{split}/{m["name"]}.txt')
    chosen[split] = [m['name'] for _, m in neg]
    tot = len(pos) + len(neg)
    rng = [float(m['range_m']) for _, m in pos]
    bycam = {c: (sum(1 for u, _ in pos if u[1] == c), sum(1 for u, _ in neg if u[1] == c)) for c in L['cams']}
    counts.append(f'{split:5s} recordings {len(splits[split]):2d}  positives {len(pos):5d} (< 4 m {sum(x < 4 for x in rng)}, 4-8 m '
                  f'{sum(4 <= x < 8 for x in rng)}, >= 8 m {sum(x >= 8 for x in rng)}; truncated {sum(m["truncated"] == "1" for _, m in pos)})'
                  f'  negatives {len(neg):5d} ({100 * len(neg) / tot:4.1f} %, edge-box {n_edge})  total {tot:5d}  | per camera (pos/neg) '
                  + ', '.join(f'{c} {p}/{n}' for c, (p, n) in bycam.items()))
    counts.append('    per recording (pos/neg, both cameras): ' + ', '.join(
        f'{rec} {sum(1 for u, _ in pos if u[0] == rec)}/{sum(1 for u, _ in neg if u[0] == rec)}' for rec in splits[split]))
with open(f'{out}/negatives.txt', 'w') as fh:
    for split in ('train', 'val'):
        fh.write('\n'.join(chosen[split]) + '\n')
with open(f'{out}/data.yaml', 'w') as fh:
    fh.write(f'path: {out}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n  0: suv\n')
hdr = f'dataset {out}\n  plan {plan}\n  labels {root}\n  negatives {NEG_FRAC:.3f} of train / val, edge band {EDGE_PX} px\n'
open(f'{out}/counts.txt', 'w').write(hdr + '\n'.join(counts) + '\n')
print(hdr + '\n'.join(counts))
