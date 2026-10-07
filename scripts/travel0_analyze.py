#!/usr/bin/env python3
"""Part 1 analysis: SLAM Toolbox travel thresholds 0 vs committed (0.1), replays from travel0_replays.sh.
ROS 2 Humble system Python. drift() is executed from scripts/drift_analyze.py's own source (identical drift
definition). Per replay:
  ghost cells, corrected definition: occupied (>= 65) cells with centre -9.8 < x < 9.8 and y in the SUV lane
    0.5..1.1 ("lane") and in the wider lane 0.4..1.2 ("wide"); also every occupied cell in the wide lane listed
  final / max drift (m), heading error
  processed scans = /pose messages SLAM published (= graph vertices); bound = scans SLAM could take under
    minimum_time_interval 0.2 s (greedy: next scan >= 0.2 s after the last taken one)
  SLAM log: lines with warn / error / drop / queue / full / fail / timeout, other than the startup range clip
Regression: each committed-threshold rerun (_c) against the original replay of 2026-09-29 / Stage 4 (replay_<cond>):
  same final / max drift and identical map.
Pairs: for s1-s5, RAW vs YOLO-FT and RAW vs ORACLE-A per recording, in the format of the parked-ego 5-pair
result (Validations/slam_repeated_trials_2026-09-20.txt): values, mean, sd, range, per-pair reduction.
Usage: travel0_analyze.py <drift_root>
"""
import math, os, re, sys
import numpy as np
from scipy import stats

root = sys.argv[1]
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'drift_analyze.py')).read()
exec(src.split('root = sys.argv[1]')[0] + src.split('root = sys.argv[1]')[1].split('# parked SUV poses')[0])


def ghost(z, lo, hi):
    g = z['map_data'].astype(int)
    res = float(z['map_res']); ox, oy = z['map_origin']
    ys, xs = np.nonzero(g >= 65)
    wx, wy = ox + (xs + 0.5) * res, oy + (ys + 0.5) * res
    b = (wy >= lo) & (wy <= hi) & (wx > -9.8) & (wx < 9.8)
    return int(b.sum()), list(zip(np.round(wx[b], 3), np.round(wy[b], 3)))


def bound(stamps, dt=0.2):
    n, last = 0, -1e9
    for t in np.sort(stamps):
        if t - last >= dt - 1e-9:
            n += 1; last = t
    return n


def slam_warn(d):
    p = os.path.join(d, 'slam.log')
    return [l.strip() for l in open(p) if re.search(r'warn|error|drop|queue|full|fail|timeout', l, re.I)
            and 'minimum laser range setting' not in l]


R = {}
JOBS = [(f's{k}', c) for k in range(1, 6) for c in ('raw', 'yolo_ft', 'oracle_a')] + [(f'n{k}', 'raw') for k in range(1, 6)]
print(f'{"rec":>3} {"cond":>8} {"thr":>3} | {"lane":>4} {"wide":>4} | {"final m":>7} {"max m":>6} {"hdg":>6} | '
      f'{"processed":>9} {"bound":>5} {"scans":>5} | {"warn":>4} | regression vs original replay')
for suffix in ('t0', 'c'):
    for rec, cond in JOBS:
        d = os.path.join(root, rec, f'replay_{cond}_{suffix}')
        z = np.load(os.path.join(d, 'replay.npz'))
        dr = drift(z)
        lane, _ = ghost(z, 0.5, 1.1); wide, cells = ghost(z, 0.4, 1.2)
        w = slam_warn(d)
        reg = ''
        if suffix == 'c':
            o = np.load(os.path.join(root, rec, f'replay_{cond}', 'replay.npz')); do = drift(o)
            same = round(do['final'], 6) == round(dr['final'], 6) and round(do['max'], 6) == round(dr['max'], 6)
            reg = f'drift {"SAME" if same else "DIFFERENT"} ({do["final"]:.4f}/{do["max"]:.4f}), map ' + \
                  ('IDENTICAL' if np.array_equal(o['map_data'], z['map_data']) else 'DIFFERS')
        R[(rec, cond, suffix)] = dict(lane=lane, wide=wide, cells=cells, final=dr['final'], max=dr['max'], hfinal=dr['hfinal'],
                                      proc=len(z['pose']), bound=bound(z['scan']), scans=len(z['scan']), warn=len(w))
        r = R[(rec, cond, suffix)]
        print(f'{rec:>3} {cond:>8} {suffix:>3} | {lane:4d} {wide:4d} | {r["final"]:7.4f} {r["max"]:6.4f} {r["hfinal"]:+6.3f} | '
              f'{r["proc"]:9d} {r["bound"]:5d} {r["scans"]:5d} | {r["warn"]:4d} | {reg}')
        for l in w:
            print(f'      SLAM LOG: {l}')
        if cells:
            print(f'      occupied cells in the wide lane: {cells}')


def vals(cond, m, suffix, recs=None):
    recs = recs or ([f'n{k}' for k in range(1, 6)] if cond == 'nosuv' else [f's{k}' for k in range(1, 6)])
    c = 'raw' if cond == 'nosuv' else cond
    return np.round(np.array([R[(r, c, suffix)][m] for r in recs], dtype=float), 6)


print('\nPER CONDITION (n = 5): values s1..s5 (NO-SUV n1..n5) | mean +- sd [min .. max]')
for suffix, lab in (('t0', 'TRAVEL THRESHOLD 0'), ('c', 'COMMITTED THRESHOLD 0.1')):
    print(f'== {lab}')
    for m in ('lane', 'wide', 'final', 'max', 'proc'):
        for name, c in (('RAW', 'raw'), ('YOLO-FT', 'yolo_ft'), ('ORACLE-A', 'oracle_a'), ('NO-SUV', 'nosuv')):
            v = vals(c, m, suffix)
            print(f'  {m:5s} {name:8s}: {", ".join(f"{x:g}" for x in v):40s} | {v.mean():.4f} +- {v.std(ddof=1):.4f} [{v.min():g} .. {v.max():g}]')

print('\nPAIRS, threshold 0 (parked-ego 5-pair format): ghost cells per recording')
for other, name in (('yolo_ft', 'YOLO-FT'), ('oracle_a', 'ORACLE-A')):
    for m in ('lane', 'wide'):
        a, b = vals('raw', m, 't0'), vals(other, m, 't0')
        red = [f'{100 * (x - y) / x:.1f}%' if x else 'n/a (RAW 0)' for x, y in zip(a, b)]
        print(f'  {m}: RAW {", ".join(f"{x:g}" for x in a)} | {name} {", ".join(f"{x:g}" for x in b)} | per-pair reduction {", ".join(red)}'
              + (f' | reduction of means {100 * (a.mean() - b.mean()) / a.mean():.1f}%' if a.mean() else ' | RAW mean 0: no reduction defined'))
print('\nDRIFT, threshold 0 vs committed, paired per recording (t0 minus c)')
for c in ('raw', 'yolo_ft', 'oracle_a', 'nosuv'):
    for m in ('final', 'max'):
        a, b = vals(c, m, 'c'), vals(c, m, 't0')
        d = b - a
        line = f'  {c:8s} {m:5s}: c {", ".join(f"{x:.3f}" for x in a)} | t0 {", ".join(f"{x:.3f}" for x in b)} | diff mean {d.mean():+.4f}'
        if np.any(d != 0):
            line += f' | paired t p={stats.ttest_rel(b, a).pvalue:.4f}'
        print(line)
print('\nDRIFT at threshold 0, conditions vs RAW (paired, s1-s5)')
for c in ('yolo_ft', 'oracle_a'):
    for m in ('final', 'max'):
        a, b = vals('raw', m, 't0'), vals(c, m, 't0'); d = b - a
        line = f'  {c:8s} {m:5s}: diffs {", ".join(f"{x:+.3f}" for x in d)} mean {d.mean():+.4f}'
        if np.any(d != 0):
            line += f' | paired t p={stats.ttest_rel(b, a).pvalue:.4f}'
        print(line)
