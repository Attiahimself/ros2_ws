#!/usr/bin/env python3
"""Stage 4 drift retest: adds the YOLO-FT condition (fine-tuned main_seedA, conf 0.462, same projection and
depth gate) to the 2026-09-29 drift experiment and compares it with the existing replays.
ROS 2 Humble system Python (numpy, scipy). drift() and ghosts() are taken unchanged from
scripts/drift_analyze.py (executed from its source, up to its first top-level analysis line), so the drift
definition is identical. Ghost cells: the CORRECTED metric only (docs/thesis_drift_experiment_2026-09-29.txt,
correction C1): occupied >= 65, y 0.5..1.1, -9.8 < x < 9.8 (= ghosts()['iii']).
Values rounded to 1e-6 before statistics, as in the drift report (drift comes in 0.005 m steps plus float noise).
Usage: stage4_drift_analyze.py <drift_root>
"""
import math, os, sys
import numpy as np
from scipy import stats

root = sys.argv[1]
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'drift_analyze.py')).read()
exec(src.split('# parked SUV poses')[0].split('root = sys.argv[1]')[0] + src.split('root = sys.argv[1]')[1].split('# parked SUV poses')[0])

park = {}
for k in range(1, 6):
    tr = np.load(os.path.join(root, f's{k}', 'extract', 'scans.npz'))['suv_track']
    park[f's{k}'] = (tr[-1, 1], tr[-1, 2], tr[-1, 3])
mean_park = tuple(np.mean([park[f's{k}'][j] for k in range(1, 6)]) for j in range(3))
COND = {'RAW': 'raw', 'YOLO (pretrained)': 'yolo', 'YOLO-FT': 'yolo_ft', 'ORACLE-A': 'oracle_a', 'ORACLE-B (ref)': 'oracle_b',
        'RAW replay 2': 'raw_rep'}
R = {}
print(f'{"rec":>3} {"cond":>9} | {"final m":>8} {"max m":>7} {"hdg fin":>8} {"hdg max":>8} | {"ghost corr":>10} | {"scans rx/bag":>12} | start offset')
for rec in [f's{k}' for k in range(1, 6)] + [f'n{k}' for k in range(1, 6)]:
    for c in (COND.values() if rec.startswith('s') else ['raw']):
        p = os.path.join(root, rec, f'replay_{c}', 'replay.npz')
        if not os.path.exists(p):
            print(f'{rec:>3} {c:>9} | MISSING'); continue
        z = np.load(p)
        d = drift(z); g = ghosts(z, park[rec] if rec.startswith('s') else mean_park)
        n_bag = len(np.load(os.path.join(root, rec, 'extract', 'scans.npz'))['stamps'])
        R[(rec, c)] = dict(final=d['final'], max=d['max'], hfinal=d['hfinal'], hmax=d['hmax'], ghost=g['iii'],
                           rx=len(z['scan']), bag=n_bag, held=d['held'], off0=d['off0'])
        print(f'{rec:>3} {c:>9} | {d["final"]:8.4f} {d["max"]:7.4f} {d["hfinal"]:+8.3f} {d["hmax"]:8.3f} | {g["iii"]:10d} | '
              f'{len(z["scan"]):5d}/{n_bag:<5d}  | ({d["off0"][0]:+.4f}, {d["off0"][1]:+.4f}, {d["off0"][2]:+.3f}) held {d["held"]}')


def vals(c, m, recs=None):
    recs = recs or ([f'n{k}' for k in range(1, 6)] if c == 'nosuv' else [f's{k}' for k in range(1, 6)])
    cc = 'raw' if c == 'nosuv' else c
    return np.round(np.array([R[(r, cc)][m] for r in recs]), 6)


print('\nPER CONDITION (n = 5): mean +- sd [min .. max]; values s1..s5 (NO-SUV n1..n5)')
for m, lab in (('final', 'final drift m'), ('max', 'max drift m'), ('hfinal', 'final heading deg'), ('ghost', 'ghost cells (corrected)')):
    print(f'{lab}:')
    for name, c in list(COND.items()) + [('NO-SUV', 'nosuv')]:
        v = vals(c, m)
        print(f'   {name:>18}: {v.mean():.4f} +- {v.std(ddof=1):.4f} [{v.min():.4f} .. {v.max():.4f}]   {", ".join(f"{x:.4f}" for x in v)}')

print('\nPAIRED (same 5 recordings): diff = YOLO-FT minus other')
for other in ('raw', 'yolo', 'oracle_a', 'oracle_b'):
    for m in ('final', 'max'):
        a, b = vals(other, m), vals('yolo_ft', m)
        d = b - a
        ov = 'OVERLAP' if max(a.min(), b.min()) <= min(a.max(), b.max()) else 'NO overlap'
        line = f'  YOLO-FT vs {other:9s} {m:5s}: diffs {", ".join(f"{x:+.3f}" for x in d)} mean {d.mean():+.4f} sd {d.std(ddof=1):.4f} | ranges {ov}'
        if np.any(d != 0):
            t = stats.ttest_rel(b, a)
            line += f' | paired t p={t.pvalue:.4f}'
            if np.count_nonzero(d) == len(d):
                line += f', Wilcoxon exact p={stats.wilcoxon(b, a, mode="exact").pvalue:.4f}'
            else:
                line += f', Wilcoxon n/a ({len(d) - np.count_nonzero(d)} zero diffs)'
        else:
            line += ' | all differences zero'
        print(line)
print('\nUNPAIRED: YOLO-FT vs NO-SUV')
for m in ('final', 'max'):
    a, b = vals('nosuv', m), vals('yolo_ft', m)
    ov = 'OVERLAP' if max(a.min(), b.min()) <= min(a.max(), b.max()) else 'NO overlap'
    w = stats.ttest_ind(b, a, equal_var=False); u = stats.mannwhitneyu(b, a, method='exact')
    print(f'  {m:5s}: YOLO-FT mean {b.mean():.4f}, NO-SUV mean {a.mean():.4f}, diff {b.mean() - a.mean():+.4f} | ranges {ov} | '
          f'Welch p={w.pvalue:.4f}, Mann-Whitney exact p={u.pvalue:.4f}')
print('\nwhere YOLO-FT sits: (RAW - YOLO-FT) / (RAW - ORACLE-A), final drift, per recording')
for k in range(1, 6):
    r, f, o = (round(R[(f's{k}', c)]['final'], 6) for c in ('raw', 'yolo_ft', 'oracle_a'))
    print(f'  s{k}: RAW {r:.3f} YOLO-FT {f:.3f} ORACLE-A {o:.3f} -> ' + (f'{(r - f) / (r - o):.2f}' if r != o else 'n/a (RAW == ORACLE-A)'))
