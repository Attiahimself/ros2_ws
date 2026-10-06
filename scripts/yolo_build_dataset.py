#!/usr/bin/env python3
"""Builds the YOLO single-class ("suv") dataset from yolo_autolabel.py output, split BY RECORDING.

Usage: yolo_build_dataset.py <trainval_label_root> <test_label_root> <stage1_label_root> <out_dir> [--neg-list <negatives.txt>]
train/val come from <trainval_label_root>, test from <test_label_root> (Stage 2) and test_baseline from <stage1_label_root>,
so the slivers-kept ablation can change only the training data while every dataset keeps identical test labels.
Splits (Stage 2 design, docs/thesis_yolo_training_2026-10-06.txt): train = t01-t14 + tn1-tn4, val = v1-v3 + vn1,
test = x1-x3 + xn1; test_baseline = the Stage 1 recordings s1-s5 + n1-n5 (held out, never trained on).
Frames: only frames the labeller kept (status label / not_in_view / no_suv); excluded frames never enter.
  train, val     : subsampled to 10 Hz per recording (the first frame of every 0.1 s bin of sim time, chosen
                   from ALL frames before the status filter, so two label roots pick the same frames)
                   positives = every subsampled "label" frame
                   negatives = 12.5 % of the split (N_neg = round(P * 0.125 / 0.875)), quota spread evenly over
                   the split's recordings that have negative frames (SUV-out-of-view frames of SUV recordings,
                   all frames of no-SUV recordings), unused quota passed on to recordings with spare frames.
                   Within a recording half the quota comes from "edge-box" frames, in which a parked box
                   projects into the outer 40 px of the image (u < 40 or u > 600), and half from the rest;
                   each half is taken evenly spaced in time. Shortfall in one half is filled from the other.
  test, test_baseline : every kept frame (no subsampling, no negative cap), for the Stage 4 evaluation.
--neg-list reuses the negative frames of an earlier build (for the slivers-kept ablation, so the two
training sets differ only in their positives).
Writes <out_dir>/images/<split>/*.png (symlinks), labels/<split>/*.txt (copies), data.yaml, negatives.txt,
counts.txt (printed too).
"""
import csv, math, os, shutil, sys
from collections import defaultdict

FX = FY = 554.3827128226441; CX, CY, W, H = 320.0, 240.0, 640, 480
CAM = (0.570, 0.0, 0.070); BASE_Z = 0.0625; NEAR = 0.05; EDGE_PX = 40
PARKED = [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]  # 0.6 x 0.3 x 0.3, z 0..0.3
NEG_FRAC = 0.125
SPLITS = {'train': [f't{i:02d}' for i in range(1, 15)] + ['tn1', 'tn2', 'tn3', 'tn4'],
          'val': ['v1', 'v2', 'v3', 'vn1'], 'test': ['x1', 'x2', 'x3', 'xn1']}
BASELINE = ['s1', 's2', 's3', 's4', 's5', 'n1', 'n2', 'n3', 'n4', 'n5']


def edge_box(m):
    """True if any parked box is in view and its image bbox reaches into the outer EDGE_PX columns."""
    ex, ey, ew = float(m['ego_x']), float(m['ego_y']), float(m['ego_yaw'])
    c, s = math.cos(ew), math.sin(ew)
    for bx, by in PARKED:
        pts = []
        for dx in (-0.3, 0.3):
            for dy in (-0.15, 0.15):
                for z in (0.0, 0.3):
                    wx, wy = bx + dx - ex, by + dy - ey
                    xc = c * wx + s * wy - CAM[0]; yc = -s * wx + c * wy - CAM[1]; zc = z - BASE_Z - CAM[2]
                    if xc >= NEAR:
                        pts.append((CX - FX * yc / xc, CY - FY * zc / xc))
        if not pts:
            continue  # (a box straddling the near plane is ignored: none comes that close to the camera)
        u1, u2 = max(min(p[0] for p in pts), 0), min(max(p[0] for p in pts), W)
        v1, v2 = max(min(p[1] for p in pts), 0), min(max(p[1] for p in pts), H)
        if u2 > u1 and v2 > v1 and (u1 < EDGE_PX or u2 > W - EDGE_PX):
            return True
    return False


def subsample(meta):
    seen, out = set(), []
    for m in meta:
        b = math.floor(float(m['stamp']) * 10 + 1e-9)
        if b not in seen:
            seen.add(b); out.append(m)
    return out


def spaced(cands, n):
    if n >= len(cands):
        return list(cands)
    return [cands[int((i + 0.5) * len(cands) / n)] for i in range(n)]


def main():
    s2, s2_test, s1, out = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
    neg_list = None
    if '--neg-list' in sys.argv:
        neg_list = set(open(sys.argv[sys.argv.index('--neg-list') + 1]).read().split())
    if os.path.exists(out):
        sys.exit(f'{out} exists, refusing to overwrite')
    chosen, counts = {}, []
    for split, runs in list(SPLITS.items()) + [('test_baseline', BASELINE)]:
        root = {'test_baseline': s1, 'test': s2_test}.get(split, s2)
        metas = {r: list(csv.DictReader(open(f'{root}/{r}/meta.csv'))) for r in runs}
        pos, neg = [], []
        if split in ('test', 'test_baseline'):
            for r in runs:
                pos += [(r, m) for m in metas[r] if m['status'] == 'label']
                neg += [(r, m) for m in metas[r] if m['status'] in ('not_in_view', 'no_suv')]
            per_rec = {r: (sum(1 for x in pos if x[0] == r), sum(1 for x in neg if x[0] == r)) for r in runs}
        else:
            sub = {r: subsample(metas[r]) for r in runs}
            for r in runs:
                pos += [(r, m) for m in sub[r] if m['status'] == 'label']
            cand = {r: [m for m in sub[r] if m['status'] in ('not_in_view', 'no_suv')] for r in runs}
            if neg_list is not None:
                for r in runs:
                    neg += [(r, m) for m in cand[r] if m['name'] in neg_list]
            else:
                target = round(len(pos) * NEG_FRAC / (1 - NEG_FRAC))
                quota = {r: 0 for r in runs if cand[r]}
                left = target
                while left > 0 and any(quota[r] < len(cand[r]) for r in quota):  # even spread, spill-over
                    open_r = [r for r in quota if quota[r] < len(cand[r])]
                    share = max(1, left // len(open_r))
                    for r in open_r:
                        add = min(share, len(cand[r]) - quota[r], left)
                        quota[r] += add; left -= add
                        if left == 0:
                            break
                for r, q in quota.items():
                    e = [m for m in cand[r] if edge_box(m)]
                    o = [m for m in cand[r] if not edge_box(m)]
                    ne = min(len(e), q // 2 + q % 2); no = min(len(o), q - ne); ne = min(len(e), q - no)
                    neg += [(r, m) for m in sorted(spaced(e, ne) + spaced(o, no), key=lambda m: float(m['stamp']))]
            per_rec = {r: (sum(1 for x in pos if x[0] == r), sum(1 for x in neg if x[0] == r)) for r in runs}
        n_edge = sum(edge_box(m) for _, m in neg)
        os.makedirs(f'{out}/images/{split}'); os.makedirs(f'{out}/labels/{split}')
        for r, m in pos + neg:
            os.symlink(f'{root}/{r}/images/{m["name"]}.png', f'{out}/images/{split}/{m["name"]}.png')
            shutil.copy(f'{root}/{r}/labels/{m["name"]}.txt', f'{out}/labels/{split}/{m["name"]}.txt')
        chosen[split] = [m['name'] for _, m in neg]
        tot = len(pos) + len(neg)
        rng = [float(m['range_m']) for _, m in pos]
        counts.append(f'{split:13s} recordings {len(runs):2d}  positives {len(pos):5d} (2-10 m {sum(2 <= x < 10 for x in rng):5d},'
                      f' 10-17 m {sum(10 <= x < 17 for x in rng):5d}, truncated {sum(m["truncated"] == "1" for _, m in pos):4d})'
                      f'  negatives {len(neg):5d} ({100 * len(neg) / tot:4.1f} %, edge-box {n_edge})  total {tot:5d}')
        counts.append('    per recording (pos/neg): ' + ', '.join(f'{r} {p}/{n}' for r, (p, n) in per_rec.items()))
    with open(f'{out}/negatives.txt', 'w') as fh:
        for split in ('train', 'val'):
            fh.write('\n'.join(chosen[split]) + '\n')
    with open(f'{out}/data.yaml', 'w') as fh:
        fh.write(f'path: {out}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n  0: suv\n')
    hdr = (f'dataset {out}\n  train/val labels {s2}\n  test labels {s2_test}\n  test_baseline labels {s1}\n  negatives '
           + (f'reused from {sys.argv[sys.argv.index("--neg-list") + 1]}' if neg_list is not None else f'{NEG_FRAC:.3f} of train/val') + '\n')
    open(f'{out}/counts.txt', 'w').write(hdr + '\n'.join(counts) + '\n')
    print(hdr + '\n'.join(counts))


if __name__ == '__main__':
    main()
