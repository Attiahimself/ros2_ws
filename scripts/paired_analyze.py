#!/usr/bin/env python3
"""Paired experiment analysis (realistic stack, seeds paired SUV / NO-SUV). ROS 2 Humble system Python.
Per seed S (paired_record.sh + paired_offline.sh under <root>):
  RAW      = s<S>_suv/replay_raw_mu1       offline SLAM on the SUV drive, /scan unchanged
  ORACLE-B = s<S>_suv/replay_oracle_b_mu1  same drive, every SUV return removed (footprint + 0.15 m, true poses)
  NO-SUV   = s<S>_nosuv/replay_raw_mu1     the drive without the SUV, same seed (same per-run odometry errors)
All three are replays with the same params (committed slam_params + map_update_interval 1.0). Scoring: loc_score.py
(SLAM error vs the true pose: RMS = main metric, final, max, heading; EKF error; /pose = scans processed; ghost cells
in the SUV lane in every 1 s map, ghost-seconds, lane-clear duration).
Checks per seed: live SLAM of each drive vs its RAW replay; SUV-band returns in the extracts (NO-SUV must be 0);
ORACLE-B masked count; drawn wheel errors (launch.log) equal for the pair; IMU leading identical samples (s<S>_seed_imu.txt).
Statistics: paired by seed. Per-pair differences, mean / sd, range overlap, paired t-test, exact two-sided Wilcoxon
signed-rank (zero differences dropped; the minimum achievable p with m nonzero pairs is 2 / 2^m, 0.00195 at m = 10).
Values rounded to 1e-6 before statistics.
Camera layouts (--layouts c1f,c2fr,c4; rs_layout_masks.py + paired_layout_offline.sh): extra conditions replayed
from the SUV drive with the oracle layout masks; compared with RAW and with ORACLE-B (paired), plus the share of
ORACLE-B's recovery each layout keeps, (RAW - layout) / (RAW - ORACLE-B), per seed and from the means, and the share
of SUV returns (ORACLE-B truth) each layout masks.
Usage: paired_analyze.py <root> [--layouts <l1>,<l2>,...] [--pairs <condA>:<condB>,...] <seed> [<seed> ...]
"""
import math, os, re, sys
import numpy as np
from scipy import stats

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root, args = sys.argv[1], sys.argv[2:]
LAYOUT_NAMES = {'c1f': '1x90 F', 'c2fr': '2x90 F+R', 'c4': '4x90 at F', 'yolo_2x120': 'YOLO-2x120',
                'yolo_2x120_seedB': 'YOLO-2x120-B', 'oracle_2x120': 'ORACLE-2x120'}
layouts, extra_pairs = [], []
while args[:1] in (['--layouts'], ['--pairs']):
    if args[0] == '--layouts':
        layouts = args[1].split(',')
    else:  # --pairs A:B,C:D  (condition names; difference B - A)
        extra_pairs = [tuple(x.split(':')) for x in args[1].split(',')]
    args = args[2:]
seeds = [int(s) for s in args]
COND = {'RAW': ('suv', 'raw'), 'ORACLE-B': ('suv', 'oracle_b'), 'NO-SUV': ('nosuv', 'raw')}
COND.update({LAYOUT_NAMES.get(l, l): ('suv', l) for l in layouts})
R = {}
print('=' * 120)
print('PER-SEED CHECKS')
for s in seeds:
    drawn = {}
    for m in ('suv', 'nosuv'):
        d = os.path.join(root, f's{s}_{m}')
        g = re.search(r'scale error ([-+\d.]+) %, steering bias ([-+\d.]+) deg', open(os.path.join(d, 'launch.log')).read())
        drawn[m] = (float(g.group(1)), float(g.group(2)))
        e = np.load(os.path.join(d, 'extract', 'scans.npz'))
        R[(s, m, 'band')] = int(e['band'].sum())
        R[(s, m, 'live')] = L.score(L.load(d))
    mk = np.load(os.path.join(root, f's{s}_suv', 'extract', 'masks.npz'))['oracle_b']
    for c, (m, rc) in COND.items():
        R[(s, c)] = L.score(L.load(os.path.join(root, f's{s}_{m}', f'replay_{rc}_mu1', 'replay.npz')))
    imu = open(os.path.join(root, f's{s}_seed_imu.txt')).read()
    lead = re.search(r'leading bit-identical samples (\d+)', imu)
    lr, ls = R[(s, 'RAW')]['slam'], R[(s, 'suv', 'live')]['slam']
    ln = R[(s, 'nosuv', 'live')]['slam']; rn = R[(s, 'NO-SUV')]['slam']
    print(f'seed {s:2d}: drawn suv {drawn["suv"]} nosuv {drawn["nosuv"]} {"SAME" if drawn["suv"] == drawn["nosuv"] else "DIFFERENT"}'
          f' | IMU leading identical samples {lead.group(1) if lead else "?"} | SUV-band returns suv {R[(s, "suv", "band")]}, '
          f'nosuv {R[(s, "nosuv", "band")]} | ORACLE-B masked {int(mk.sum())}')
    print(f'         live vs RAW replay (suv drive): RMS {ls["rms"]:.6f} / {lr["rms"]:.6f}, /pose {R[(s, "suv", "live")]["poses"]} / '
          f'{R[(s, "RAW")]["poses"]} | nosuv drive: RMS {ln["rms"]:.6f} / {rn["rms"]:.6f}, /pose {R[(s, "nosuv", "live")]["poses"]} / '
          f'{R[(s, "NO-SUV")]["poses"]} | scans rx {R[(s, "RAW")]["scans_rx"]}, {R[(s, "ORACLE-B")]["scans_rx"]}, {R[(s, "NO-SUV")]["scans_rx"]}')

METRICS = [('rms', 'SLAM RMS error m (MAIN)', 4), ('final', 'SLAM final error m', 4), ('max', 'SLAM max error m', 4),
           ('ahfinal', 'SLAM |final heading err| deg', 3), ('hmax', 'SLAM max |heading err| deg', 3),
           ('ekf_rms', 'EKF RMS error m', 4), ('ekf_final', 'EKF final error m', 4), ('poses', 'scans processed (/pose)', 0),
           ('peak', 'ghost cells peak', 0), ('gs', 'ghost-seconds', 1), ('dur', 'ghost lane-clear duration s', 2)]


def val(s, c, m):
    o = R[(s, c)]
    if m in ('rms', 'final', 'max', 'hmax'):
        return o['slam'][m]
    if m == 'ahfinal':
        return abs(o['slam']['hfinal'])
    if m.startswith('ekf_'):
        return o['ekf'][m[4:]]
    if m == 'poses':
        return o['poses']
    g = o['ghost']
    if m == 'dur':
        return 0.0 if math.isnan(g['t_first']) else g['t_clear'] - g['t_first']
    return g[m]


def vals(c, m):
    return np.round(np.array([val(s, c, m) for s in seeds], dtype=float), 6)


print()
print('=' * 120)
print('PER SEED AND CONDITION')
print(f'{"seed":>4} {"cond":>9} | {"RMS":>7} {"final":>7} {"max":>7} {"hdg fin":>8} {"hdg max":>7} | {"EKF RMS":>7} {"EKF fin":>7} | '
      f'{"/pose":>5} | {"peak":>4} {"gh-s":>6} {"first":>6} {"clear":>6} | {"maps":>4}')
for s in seeds:
    for c in COND:
        o = R[(s, c)]; sl, ek, g = o['slam'], o['ekf'], o['ghost']
        print(f'{s:4d} {c:>9} | {sl["rms"]:7.4f} {sl["final"]:7.4f} {sl["max"]:7.4f} {sl["hfinal"]:+8.3f} {sl["hmax"]:7.3f} | '
              f'{ek["rms"]:7.4f} {ek["final"]:7.4f} | {o["poses"]:5d} | {g["peak"]:4d} {g["gs"]:6.1f} {g["t_first"]:6.2f} '
              f'{g["t_clear"]:6.2f} | {g["nmaps"]:4d}')
    print('     RAW ghost series: ' + (' '.join(f'{a:.1f}:{b}' for a, b in R[(s, 'RAW')]['ghost']['series'] if b) or 'none'))

print()
print('=' * 120)
print(f'PER CONDITION (n = {len(seeds)}): mean +- sd (ddof 1) [min .. max], median')
for m, lab, dp in METRICS:
    print(f'{lab}:')
    for c in COND:
        v = vals(c, m)
        print(f'   {c:>9}: {v.mean():.{dp}f} +- {v.std(ddof=1):.{dp}f} [{v.min():.{dp}f} .. {v.max():.{dp}f}] median {np.median(v):.{dp}f}'
              f'   values {", ".join(f"{x:.{dp}f}" for x in v)}')


def paired(ca, cb):
    print(f'\n--- {cb} vs {ca} (paired by seed; differences {cb} - {ca}) ---')
    for m, lab, dp in METRICS:
        a, b = vals(ca, m), vals(cb, m)
        d = np.round(b - a, 6)
        ov = 'NO overlap' if a.max() < b.min() or b.max() < a.min() else 'OVERLAP'
        nz = int(np.count_nonzero(d))
        line = (f'{lab:>30}: diffs {", ".join(f"{x:+.{dp}f}" for x in d)} | mean {d.mean():+.{dp}f} sd {d.std(ddof=1):.{dp}f} | '
                f'{cb} lower in {int(np.sum(d < 0))}/{len(d)}, higher in {int(np.sum(d > 0))}/{len(d)} | ranges {ov}')
        if nz >= 2:
            t = stats.ttest_rel(b, a)
            w = stats.wilcoxon(d[d != 0], mode='exact')
            line += f' | paired t p={t.pvalue:.4f}, Wilcoxon exact p={w.pvalue:.4f} (m={nz}, min p {2 / 2 ** nz:.3g})'
        else:
            line += f' | {nz} nonzero differences: no test'
        print(line)


print()
print('=' * 120)
print(f'PAIRED COMPARISONS (n = {len(seeds)} seeds: {seeds})')
paired('NO-SUV', 'RAW')
paired('RAW', 'ORACLE-B')
paired('NO-SUV', 'ORACLE-B')
for l in layouts:
    nm = LAYOUT_NAMES.get(l, l)
    paired('RAW', nm)
    paired('ORACLE-B', nm)
for a, b in extra_pairs:
    paired(a, b)
if layouts:
    print()
    print('=' * 120)
    print('SHARE OF ORACLE-B\'S RECOVERY KEPT: (RAW - layout) / (RAW - ORACLE-B); 1 = all of it, 0 = none, per seed and from the means;'
          ' 95 % range = 2.5 / 97.5 percentiles of the from-means ratio over 10000 bootstrap resamples of the seeds (numpy rng 0;'
          ' resamples with RAW - ORACLE-B <= 0 dropped, their number reported)')
    rng = np.random.default_rng(0)
    idx = rng.integers(0, len(seeds), (10000, len(seeds)))
    for m, lab, dp in METRICS[:3] + [x for x in METRICS if x[0] == 'gs']:
        r_, b_ = vals('RAW', m), vals('ORACLE-B', m)
        for l in layouts:
            v = vals(LAYOUT_NAMES.get(l, l), m)
            per = [f'{(a - c) / (a - b):+.2f}' if a != b else 'n/a' for a, b, c in zip(r_, b_, v)]
            dm = r_.mean() - b_.mean()
            d_b = r_[idx].mean(1) - b_[idx].mean(1); ok = d_b > 0
            bs = (r_[idx].mean(1) - v[idx].mean(1))[ok] / d_b[ok]
            lo, hi = np.percentile(bs, [2.5, 97.5])
            print(f'{lab:>26} {LAYOUT_NAMES.get(l, l):>12}: from means {(r_.mean() - v.mean()) / dm:+.3f} [95 % {lo:+.3f} .. {hi:+.3f}; '
                  f'dropped {int((~ok).sum())}] | per seed {", ".join(per)}')
    print('\nSHARE OF SUV RETURNS MASKED (correct / ORACLE-B truth: SUV footprint + 0.15 m from the true poses), MASKING PRECISION '
          '(correct / masked; a masked return outside the footprint, e.g. a grazing-wall beam, counts as wrong), per seed')
    for l in layouts:
        sh, wr, pr, cr, mkn, trn = [], [], [], 0, 0, 0
        for s in seeds:
            ex = os.path.join(root, f's{s}_suv', 'extract')
            tr = np.load(os.path.join(ex, 'masks.npz'))['oracle_b']; mk = np.load(os.path.join(ex, f'masks_{l}.npz'))[l]
            sh.append(100 * (mk & tr).sum() / tr.sum()); wr.append(int((mk & ~tr).sum()))
            pr.append(100 * (mk & tr).sum() / mk.sum() if mk.sum() else float('nan'))
            cr += int((mk & tr).sum()); mkn += int(mk.sum()); trn += int(tr.sum())
        sh, pr = np.array(sh), np.array(pr)
        print(f'   {LAYOUT_NAMES.get(l, l):>12}: share masked {sh.mean():.2f} % +- {sh.std(ddof=1):.2f} [{sh.min():.2f} .. {sh.max():.2f}] '
              f'(pooled {100 * cr / trn:.2f} %) | precision {np.nanmean(pr):.2f} % [{np.nanmin(pr):.2f} .. {np.nanmax(pr):.2f}] '
              f'(pooled {100 * cr / mkn if mkn else float("nan"):.2f} %) | masked {mkn}, correct {cr}, wrong per seed {", ".join(map(str, wr))}')

print()
print('=' * 120)
print('PAIRING CHECK: EKF RMS of the SUV drive vs the NO-SUV drive of the same seed (same biases, different sims)')
a, b = vals('RAW', 'ekf_rms'), vals('NO-SUV', 'ekf_rms')
print('   suv   ' + ', '.join(f'{x:.4f}' for x in a))
print('   nosuv ' + ', '.join(f'{x:.4f}' for x in b))
print(f'   |diff| mean {np.abs(a - b).mean():.4f} m, max {np.abs(a - b).max():.4f} m; spread across seeds (sd of suv) {a.std(ddof=1):.4f} m; '
      f'Pearson r {np.corrcoef(a, b)[0, 1]:.4f}')
