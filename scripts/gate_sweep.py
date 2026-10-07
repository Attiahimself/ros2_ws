#!/usr/bin/env python3
"""Depth-gate tolerance sweep, masks only (offline). Runs in ~/venvs/yolo_eval.

Usage: gate_sweep.py masks  <out_dir> <run_dir> [<run_dir> ...]   per tolerance, masks for YOLO-FT and ORACLE-A
       gate_sweep.py report <out_dir> <label> <run> [<run> ...]   precision / recall tables for those runs
       gate_sweep.py select <out_dir> <run> [<run> ...]           apply the selection rule (val runs only)
Masks: scripts/stage4_masks.run_one, unchanged, with its module constant DEPTH_TOL set per tolerance and only two
masks: YOLO-FT = main_seedA at conf 0.462 (FP32), and ORACLE-A. Tolerances 0.3, 0.45, 0.6, 0.8 m (0.8 = the
node's committed depth_tolerance). Truth: ORACLE-B (SUV footprint + 0.15 m, true poses), as in Stage 4.
Selection rule (fixed before any val number was computed, 2026-10-07): the tolerance with the highest
masking F1 of YOLO-FT on the val recordings v1-v3 pooled, F1 = 2PR / (P + R), P = correct / masked,
R = correct / SUV returns in the camera view; ties to the larger tolerance (closer to the committed 0.8).
Report: per mask and tolerance, precision, recall in view and of all SUV returns, by range bin (0-4, 4-7,
7-10 m) and by recording (lateral position y0); for returns masked at 0.8 but not at the smaller tolerance,
which face of the SUV they lie on (nearest footprint edge in the SUV frame: front +x, rear -x, left +y,
right -y); every wrongly masked return with its world position.
"""
import json, os, sys
import numpy as np

TOLS = (0.3, 0.45, 0.6, 0.8)
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
MASKS = ('main_seedA@0.462', 'oracle_a')
BOX = [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]


def run_dir_of(run):
    s2 = os.path.expanduser(f'~/thesis_data/yolo_train/stage2/runs/{run}')
    return s2 if os.path.exists(s2) else os.path.expanduser(f'~/thesis_data/drift/{run}')


def masks(out, runs):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import stage4_masks as S
    from ultralytics import YOLO
    S.DETS = {'main_seedA': (S.DETS['main_seedA'][0], (0.462,))}
    models = {'main_seedA': YOLO(S.DETS['main_seedA'][0])}
    for t in TOLS:
        S.DEPTH_TOL = t
        for r in runs:
            S.run_one(r, os.path.join(out, f'tol_{t:g}'), models, False)


def load(out, run, t):
    return np.load(os.path.join(out, f'tol_{t:g}', run, 'masks.npz'))


def geometry(run):
    z = np.load(os.path.join(run_dir_of(run), 'extract', 'scans.npz'))
    cam = json.load(open(os.path.join(run_dir_of(run), 'extract', 'camera_info.json')))
    N, M = z['ranges'].shape
    ang = z['angle_min'][:, None] + z['angle_inc'][:, None] * np.arange(M)[None, :]
    r = np.where(np.isfinite(z['ranges']), z['ranges'], 0.0)
    xc = r * np.cos(ang) - 0.57; yc = r * np.sin(ang)
    with np.errstate(divide='ignore', invalid='ignore'):
        u = np.where(xc > 0, cam['cx'] - cam['fx'] * yc / np.where(xc > 0, xc, 1.0), np.nan)
    inview = (xc > 0) & (u >= 0) & (u <= cam['width'] - 1)
    a = z['ego'][:, 2:3] + ang
    wx = z['ego'][:, 0:1] + r * np.cos(a); wy = z['ego'][:, 1:2] + r * np.sin(a)
    sx, sy, sw = z['suv'][:, 0:1], z['suv'][:, 1:2], z['suv'][:, 2:3]
    lx = (wx - sx) * np.cos(sw) + (wy - sy) * np.sin(sw); ly = -(wx - sx) * np.sin(sw) + (wy - sy) * np.cos(sw)
    camx = z['ego'][:, 0] + 0.57 * np.cos(z['ego'][:, 2]); camy = z['ego'][:, 1] + 0.57 * np.sin(z['ego'][:, 2])
    rng = np.hypot(z['suv'][:, 0] - camx, z['suv'][:, 1] - camy)
    return dict(inview=inview, wx=wx, wy=wy, lx=lx, ly=ly, rng=rng)


def stats(m, truth, inview, sel=None):
    if sel is not None:
        m, truth, inview = m[sel], truth[sel], inview[sel]
    masked = int(m.sum()); corr = int((m & truth).sum()); tv = int((truth & inview).sum()); ta = int(truth.sum())
    p = corr / masked if masked else float('nan'); r = corr / tv if tv else float('nan')
    f1 = 2 * p * r / (p + r) if masked and tv and p + r else float('nan')
    return dict(masked=masked, correct=corr, wrong=masked - corr, truth_view=tv, truth_all=ta, P=p, R=r,
                R_all=corr / ta if ta else float('nan'), F1=f1)


def line(s):
    return (f'{s["masked"]:5d} {s["correct"]:5d} {s["wrong"]:4d}  P {100 * s["P"]:7.2f}%  R view {100 * s["R"]:6.2f}%  '
            f'R all {100 * s["R_all"]:6.2f}%  F1 {s["F1"]:.4f}')


def pooled(out, runs, k, t):
    ms, ts, vs = [], [], []
    for run in runs:
        z = load(out, run, t); g = geometry(run)
        ms.append(z[k]); ts.append(z['oracle_b']); vs.append(g['inview'])
    return stats(np.concatenate(ms), np.concatenate(ts), np.concatenate(vs))


def select(out, runs):
    print(f'SELECTION on {", ".join(runs)} (rule: max F1 of YOLO-FT main_seedA@0.462, ties to the larger tolerance)')
    res = {t: pooled(out, runs, MASKS[0], t) for t in TOLS}
    for t in TOLS:
        print(f'  tol {t:4.2f}: {line(res[t])}')
    best = max(TOLS, key=lambda t: (round(res[t]['F1'], 9), t))
    print(f'CHOSEN depth tolerance: {best:g} m')
    return best


def report(out, label, runs):
    G = {run: geometry(run) for run in runs}
    print(f'\n{"=" * 110}\n{label}: {", ".join(runs)}')
    for k in MASKS:
        print(f'\n-- {k}: pooled')
        for t in TOLS:
            print(f'  tol {t:4.2f}: {line(pooled(out, runs, k, t))}')
        print(f'-- {k}: by recording (lateral position y0)')
        for run in runs:
            pj = os.path.join(run_dir_of(run), 'params.json')
            y0 = json.load(open(pj))['suv_y0'] if os.path.exists(pj) else 0.8
            for t in TOLS:
                z = load(out, run, t)
                print(f'  {run:3s} y0 {y0:.2f} tol {t:4.2f}: {line(stats(z[k], z["oracle_b"], G[run]["inview"]))}')
        print(f'-- {k}: by SUV range bin (pooled)')
        for lo, hi in ((0, 4), (4, 7), (7, 10)):
            for t in TOLS:
                ms, ts, vs = [], [], []
                for run in runs:
                    z = load(out, run, t); sel = (G[run]['rng'] >= lo) & (G[run]['rng'] < hi)
                    ms.append(z[k][sel]); ts.append(z['oracle_b'][sel]); vs.append(G[run]['inview'][sel])
                print(f'  {lo}-{hi} m tol {t:4.2f}: {line(stats(np.concatenate(ms), np.concatenate(ts), np.concatenate(vs)))}')
        print(f'-- {k}: SUV returns masked at 0.8 but NOT at the smaller tolerance, by SUV face (nearest footprint edge)')
        for t in TOLS[:-1]:
            faces = dict(front=0, rear=0, left=0, right=0)
            for run in runs:
                a, b = load(out, run, 0.8), load(out, run, t)
                lost = a[k] & ~b[k] & a['oracle_b']
                lx, ly = G[run]['lx'][lost], G[run]['ly'][lost]
                d = np.stack([FOOT_X[1] - lx, lx - FOOT_X[0], FOOT_Y[1] - ly, ly - FOOT_Y[0]])
                d = np.abs(d)
                for i, f in enumerate(('front', 'rear', 'left', 'right')):
                    faces[f] += int(np.sum(np.argmin(d, axis=0) == i))
            print(f'  tol {t:4.2f}: lost {sum(faces.values())} SUV returns: ' + ', '.join(f'{f} {n}' for f, n in faces.items()))
        print(f'-- {k}: every wrongly masked return')
        for t in TOLS:
            items = []
            for run in runs:
                z = load(out, run, t)
                for i, j in zip(*np.nonzero(z[k] & ~z['oracle_b'])):
                    wx, wy = G[run]['wx'][i, j], G[run]['wy'][i, j]
                    nb = int(np.argmin([max(abs(wx - bx) - 0.3, abs(wy - by) - 0.15) for bx, by in BOX]))
                    items.append(f'{run} scan {i} beam {j} world ({wx:.3f}, {wy:.3f}) SUV range {G[run]["rng"][i]:.2f} m, '
                                 f'nearest parked_box_{nb + 1}')
            print(f'  tol {t:4.2f}: {len(items)} wrong' + ''.join(f'\n     {s}' for s in items))


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'masks':
        masks(sys.argv[2], sys.argv[3:])
    elif cmd == 'select':
        select(sys.argv[2], sys.argv[3:])
    else:
        report(sys.argv[2], sys.argv[3], sys.argv[4:])
