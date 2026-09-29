#!/usr/bin/env python3
"""Drift and ghost-cell analysis for the 2026-09-29 drift experiment. Prints one raw report.

ROS 2 Humble system Python (numpy, scipy). Reads <root>/sK/replay_<cond>/replay.npz (K = 1..5,
cond = raw, yolo, oracle_a, oracle_b, raw_rep) and <root>/nK/replay_raw/replay.npz, plus each recording's
extract/scans.npz (scan count, SUV track).

DRIFT (definition confirmed by the project owner 2026-09-29):
  G(t)  = true ego pose, /odom_combined messages with frame_id odom_combined (as replayed from the bag)
  C(t)  = slam_map -> odom_combined published by SLAM Toolbox, linearly interpolated in x, y, unwrapped
          yaw between header stamps (tf2 semantics); after the last stamp, the last value is held
  E(t)  = C(t) o G(t), SLAM's estimate of base_link in slam_map
  start-pose alignment: A = G(t0) o E(t0)^-1, E'(t) = A o E(t), t0 = first G stamp at or after the first C
  error(t) = |xy(E'(t)) - xy(G(t))|; heading error = wrap(yaw(E') - yaw(G))
  window = t0 .. t_stop + 5 s, t_stop = first G stamp with x > 7 and |vx| < 1 mm/s (ego stopped)
  final = value at the last G sample in the window; max = max over the window
GHOST CELLS (unchanged definition): cells of the final /map with value >= 65 whose centre lies in
  y in [0.5, 1.1], x > -9.8; reported whole and split at x = -6.03 (x > -6.03 | x <= -6.03). With a
  moving ego the split no longer separates camera-visible from camera-blind; it is kept for continuity.
  (i)  whole run as-is
  (ii) cells inside the parked SUV's footprint grown by 0.15 m excluded. The parked pose is the SUV's
       last odometry pose in that recording; for no-SUV runs, the mean parked pose of the 5 SUV runs.
  (iii) DIAGNOSTIC, not the confirmed definition: (i) restricted to x < 9.8 as well. The definition only
       excludes the west wall because the parked ego never saw the east wall; the moving ego drives to
       x ~ 8.9 and maps the east wall (face x = 10.0) inside the y band, in every condition including
       no-SUV. (iii) excludes it the same way the west wall is excluded.
Metric values are rounded to 1e-6 before the statistics: the heading errors are 0 to ~1e-14 and the
tests would otherwise report p-values computed from floating-point noise.
Usage: drift_analyze.py <root>
"""
import math, os, sys
import numpy as np
from scipy import stats

root = sys.argv[1]
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
PARK_MARGIN = 0.15
SPLIT = -6.03


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    ax, ay, ayaw = a
    bx, by, byaw = b
    return (ax + np.cos(ayaw) * bx - np.sin(ayaw) * by, ay + np.sin(ayaw) * bx + np.cos(ayaw) * by, ayaw + byaw)


def inverse(a):
    x, y, yaw = a
    return (-np.cos(yaw) * x - np.sin(yaw) * y, np.sin(yaw) * x - np.cos(yaw) * y, -yaw)


def drift(z):
    gt = z['gt']
    gt = gt[np.argsort(gt[:, 0], kind='stable')]
    _, keep = np.unique(gt[:, 0], return_index=True)
    gt = gt[keep]
    sl = z['slam']
    sl = sl[np.argsort(sl[:, 0], kind='stable')]
    # keep the LAST value published for a repeated stamp
    rev = sl[::-1]
    _, keep = np.unique(rev[:, 0], return_index=True)
    sl = rev[keep]
    t = gt[:, 0]
    moving = (gt[:, 1] > 7.0) & (np.abs(gt[:, 4]) < 1e-3)
    t_stop = t[np.argmax(moving)] if moving.any() else float('nan')
    t_end = t_stop + 5.0
    sel = (t >= sl[0, 0]) & (t <= t_end)
    g = gt[sel]
    tt = g[:, 0]
    held = int(np.sum(tt > sl[-1, 0]))
    cyaw = np.unwrap(sl[:, 4])
    C = (np.interp(tt, sl[:, 0], sl[:, 2]), np.interp(tt, sl[:, 0], sl[:, 3]), np.interp(tt, sl[:, 0], cyaw))
    G = (g[:, 1], g[:, 2], g[:, 3])
    E = compose(C, G)
    E0 = tuple(e[0] for e in E)
    G0 = tuple(x[0] for x in G)
    A = compose(G0, inverse(E0))
    Ea = compose(A, E)
    err = np.hypot(Ea[0] - G[0], Ea[1] - G[1])
    herr = np.degrees(wrap(Ea[2] - G[2]))
    return dict(t0=tt[0], t_stop=t_stop, t_end=tt[-1], t_end_req=t_end, n=len(tt), held=held,
                final=err[-1], max=err.max(), t_max=tt[np.argmax(err)], hfinal=herr[-1],
                hmax=np.abs(herr).max(), off0=(E0[0] - G0[0], E0[1] - G0[1], math.degrees(wrap(E0[2] - G0[2]))),
                c_last=(sl[-1, 2], sl[-1, 3], math.degrees(sl[-1, 4])), n_slam=len(sl),
                gt_x=(g[0, 1], g[-1, 1]))


def ghosts(z, park):
    g = z['map_data'].astype(int)
    res = float(z['map_res'])
    ox, oy = z['map_origin']
    ys, xs = np.nonzero(g >= 65)
    wx, wy = ox + (xs + 0.5) * res, oy + (ys + 0.5) * res
    band = (wy >= 0.5) & (wy <= 1.1) & (wx > -9.8)
    px, py, pyaw = park
    dx, dy = wx - px, wy - py
    lx = dx * np.cos(pyaw) + dy * np.sin(pyaw)
    ly = -dx * np.sin(pyaw) + dy * np.cos(pyaw)
    inpark = (lx >= FOOT_X[0] - PARK_MARGIN) & (lx <= FOOT_X[1] + PARK_MARGIN) & \
        (ly >= FOOT_Y[0] - PARK_MARGIN) & (ly <= FOOT_Y[1] + PARK_MARGIN)
    b2 = band & ~inpark
    b3 = band & (wx < 9.8)
    return dict(i=int(band.sum()), i_hi=int((band & (wx > SPLIT)).sum()), i_lo=int((band & (wx <= SPLIT)).sum()),
                ii=int(b2.sum()), ii_hi=int((b2 & (wx > SPLIT)).sum()), ii_lo=int((b2 & (wx <= SPLIT)).sum()),
                park=int((band & inpark).sum()), iii=int(b3.sum()), occ=int(np.sum(g >= 65)), free=int(np.sum((g >= 0) & (g < 25))),
                unknown=int(np.sum(g < 0)))


# parked SUV poses
park = {}
for k in range(1, 6):
    e = np.load(os.path.join(root, f's{k}', 'extract', 'scans.npz'))
    tr = e['suv_track']
    park[f's{k}'] = (tr[-1, 1], tr[-1, 2], tr[-1, 3])
mean_park = tuple(np.mean([park[f's{k}'][j] for k in range(1, 6)]) for j in range(3))

runs = [(f's{k}', c) for k in range(1, 6) for c in ('raw', 'yolo', 'oracle_a', 'oracle_b', 'raw_rep')] + \
       [(f'n{k}', 'raw') for k in range(1, 6)]
R = {}
print('=' * 110)
print('PER-RUN RAW NUMBERS')
print(f'parked SUV pose (world x, y, yaw deg): ' + ', '.join(
    f'{k} ({p[0]:.3f}, {p[1]:.3f}, {math.degrees(p[2]):.2f})' for k, p in park.items()) +
    f'; mean used for no-SUV (ii): ({mean_park[0]:.3f}, {mean_park[1]:.3f}, {math.degrees(mean_park[2]):.2f})')
hdr = (f'{"rec":>3} {"cond":>9} | {"final m":>8} {"max m":>7} {"t_max":>6} {"hdg fin":>8} {"hdg max":>8} | '
       f'{"t0":>5} {"t_stop":>6} {"t_end":>6} {"held":>4} | {"start off (x,y,deg)":>24} | '
       f'{"(i)":>4} {"x>-6":>5} {"x<=-6":>5} | {"(ii)":>4} {"x>-6":>5} {"x<=-6":>5} {"park":>4} | {"(iii)":>5} | '
       f'{"occ":>4} {"free":>5} {"unk":>5} | scans rx/bag  maps(after end)')
print(hdr)
for rec, cond in runs:
    p = os.path.join(root, rec, f'replay_{cond}', 'replay.npz')
    if not os.path.exists(p):
        print(f'{rec:>3} {cond:>9} | MISSING {p}')
        continue
    z = np.load(p)
    d = drift(z)
    gh = ghosts(z, park[rec] if rec.startswith('s') else mean_park)
    n_bag = len(np.load(os.path.join(root, rec, 'extract', 'scans.npz'))['stamps'])
    mr = z['map_rx']
    after = int(np.sum(mr[:, 0] >= np.nanmax(mr[:, 0]) - 1e-9)) if len(mr) else 0
    R[(rec, cond)] = {**d, **gh, 'scans_rx': len(z['scan']), 'scans_bag': n_bag}
    print(f'{rec:>3} {cond:>9} | {d["final"]:8.4f} {d["max"]:7.4f} {d["t_max"]:6.1f} {d["hfinal"]:+8.3f} '
          f'{d["hmax"]:8.3f} | {d["t0"]:5.2f} {d["t_stop"]:6.2f} {d["t_end"]:6.2f} {d["held"]:4d} | '
          f'{d["off0"][0]:+.4f},{d["off0"][1]:+.4f},{d["off0"][2]:+.3f} | '
          f'{gh["i"]:4d} {gh["i_hi"]:5d} {gh["i_lo"]:5d} | {gh["ii"]:4d} {gh["ii_hi"]:5d} {gh["ii_lo"]:5d} '
          f'{gh["park"]:4d} | {gh["iii"]:5d} | {gh["occ"]:4d} {gh["free"]:5d} {gh["unknown"]:5d} | {len(z["scan"])}/{n_bag}  '
          f'{len(mr)}({after})')

COND = {'RAW': [(f's{k}', 'raw') for k in range(1, 6)], 'YOLO': [(f's{k}', 'yolo') for k in range(1, 6)],
        'ORACLE-A': [(f's{k}', 'oracle_a') for k in range(1, 6)],
        'ORACLE-B (ref)': [(f's{k}', 'oracle_b') for k in range(1, 6)],
        'NO-SUV': [(f'n{k}', 'raw') for k in range(1, 6)],
        'RAW replay 2': [(f's{k}', 'raw_rep') for k in range(1, 6)]}
METRICS = [('final', 'final drift m', 4), ('max', 'max drift m', 4), ('hfinal', 'final heading err deg', 3),
           ('hmax', 'max |heading err| deg', 3), ('i', 'ghost (i) whole', 1), ('i_hi', 'ghost (i) x>-6.03', 1),
           ('ii', 'ghost (ii) excl. parked', 1), ('ii_hi', 'ghost (ii) x>-6.03', 1),
           ('iii', 'ghost (iii) DIAG x<9.8', 1)]


def vals(cond, m):
    return np.round(np.array([R[r][m] for r in COND[cond] if r in R], dtype=float), 6)


print()
print('=' * 110)
print('PER CONDITION: mean +- sd (sample sd, ddof 1) [min .. max], n')
for m, label, dp in METRICS:
    print(f'{label}:')
    for c in COND:
        v = vals(c, m)
        if len(v):
            print(f'   {c:>15}: {v.mean():.{dp}f} +- {v.std(ddof=1) if len(v) > 1 else float("nan"):.{dp}f} '
                  f'[{v.min():.{dp}f} .. {v.max():.{dp}f}] n={len(v)}   values {", ".join(f"{x:.{dp}f}" for x in v)}')


def overlap(a, b):
    return 'OVERLAP' if max(a.min(), b.min()) <= min(a.max(), b.max()) else 'NO overlap'


def paired(ca, cb):
    print(f'\n--- {ca} vs {cb} (PAIRED: same 5 recordings) ---')
    for m, label, dp in METRICS:
        a, b = vals(ca, m), vals(cb, m)
        d = b - a
        line = (f'{label:>24}: {ca} {", ".join(f"{x:.{dp}f}" for x in a)} | {cb} '
                f'{", ".join(f"{x:.{dp}f}" for x in b)} | diff ({cb}-{ca}) {", ".join(f"{x:+.{dp}f}" for x in d)} '
                f'mean {d.mean():+.{dp}f} sd {d.std(ddof=1):.{dp}f} | ranges {overlap(a, b)}')
        if np.any(d != 0):
            t = stats.ttest_rel(b, a)
            w = stats.wilcoxon(b, a, zero_method='wilcox', mode='exact') if np.count_nonzero(d) == len(d) else None
            line += f' | paired t p={t.pvalue:.4f}' + (f', Wilcoxon exact p={w.pvalue:.4f}' if w else ', Wilcoxon n/a (zero diffs)')
        else:
            line += ' | all differences zero'
        print(line)


def unpaired(ca, cb):
    print(f'\n--- {ca} vs {cb} (UNPAIRED: different recordings) ---')
    for m, label, dp in METRICS:
        a, b = vals(ca, m), vals(cb, m)
        line = (f'{label:>24}: {ca} {", ".join(f"{x:.{dp}f}" for x in a)} | {cb} {", ".join(f"{x:.{dp}f}" for x in b)}'
                f' | mean diff ({cb}-{ca}) {b.mean() - a.mean():+.{dp}f} | ranges {overlap(a, b)}')
        if np.ptp(np.concatenate([a, b])) > 0:
            t = stats.ttest_ind(b, a, equal_var=False)
            u = stats.mannwhitneyu(b, a, alternative='two-sided', method='exact')
            line += f' | Welch t p={t.pvalue:.4f}, Mann-Whitney exact p={u.pvalue:.4f}'
        else:
            line += ' | all values identical'
        print(line)


print()
print('=' * 110)
print('PAIRWISE COMPARISONS (n=5; Wilcoxon exact cannot go below p=0.0625 at n=5 paired;'
      ' Mann-Whitney exact minimum is p=0.0079 at 5 vs 5)')
paired('RAW', 'YOLO')
paired('YOLO', 'ORACLE-A')
unpaired('NO-SUV', 'YOLO')
unpaired('NO-SUV', 'RAW')
paired('RAW', 'ORACLE-B (ref)')
paired('RAW', 'RAW replay 2')

print()
print('=' * 110)
print('WHERE YOLO SITS: (RAW - YOLO) / (RAW - ORACLE-A) per recording and from the means (0 = at RAW, 1 = at ORACLE-A)')
for m, label, dp in METRICS:
    r_, y_, o_ = vals('RAW', m), vals('YOLO', m), vals('ORACLE-A', m)
    per = [f'{(a - b) / (a - c):+.2f}' if a != c else 'n/a (RAW=ORACLE-A)' for a, b, c in zip(r_, y_, o_)]
    dm = r_.mean() - o_.mean()
    print(f'{label:>24}: per recording {", ".join(per)} | from means '
          f'{(r_.mean() - y_.mean()) / dm:+.2f}' if dm != 0 else f'{label:>24}: per recording {", ".join(per)} | from means n/a')
