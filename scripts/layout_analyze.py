#!/usr/bin/env python3
"""Camera-layout comparison on localization error (main) and ghost trail (secondary), replays at
map_update_interval 1 s (scripts/layout_replays.sh, scripts/mu1_replays.sh). ROS 2 Humble system Python.
Localization error = the drift experiment's definition (scripts/drift_analyze.py drift(): SLAM's estimate of
base_link, slam_map -> odom_combined composed with the true pose, aligned at the start pose, vs the true pose),
evaluated at every true-pose sample from the first SLAM transform to 5 s after the ego stops (the whole drive):
  RMS   = sqrt(mean(error^2)) over that window (main metric)
  final = error at the last sample; max = largest error. Both are checked equal to drift()'s own values.
Ghost cells: occupied (>= 65), y 0.5..1.1, -9.8 < x < 9.8, in every /map; peak, ghost-seconds (count x interval to
the next map), lane-clear time (first ghost -> first map after which the lane stays 0).
Paired vs RAW (same five drives): per-drive differences, range overlap, paired t-test p, exact Wilcoxon signed-rank p
(two-sided; minimum achievable at n = 5 is 2/32 = 0.0625, and it is undefined with zero differences).
Values rounded to 1e-6 before statistics (float noise; drift report correction C2).
Usage: layout_analyze.py <drift_root>
"""
import math, os, sys
import numpy as np
from scipy import stats

root = sys.argv[1]
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'drift_analyze.py')).read()
exec(src.split('root = sys.argv[1]')[0] + src.split('root = sys.argv[1]')[1].split('# parked SUV poses')[0])

CONDS = [('L0 RAW', 'raw'), ('L1a 1x60 front (ORACLE-A)', 'oracle_a'), ('L1b 1x90 front', 'l1b'), ('L2a 60 front+rear', 'l2a'),
         ('L2b 90 front+rear', 'l2b'), ('L3 4x90 one point', 'l3'), ('L4 1x360 one point', 'l4'),
         ('ORACLE-A360 6x60 one point', 'oracle_a360'), ('ORACLE-B (ref)', 'oracle_b')]


def err_series(z):
    """drift()'s computation, returning the whole error series (same alignment and window)."""
    gt = z['gt']; gt = gt[np.argsort(gt[:, 0], kind='stable')]
    _, keep = np.unique(gt[:, 0], return_index=True); gt = gt[keep]
    sl = z['slam']; sl = sl[np.argsort(sl[:, 0], kind='stable')]
    rev = sl[::-1]; _, keep = np.unique(rev[:, 0], return_index=True); sl = rev[keep]
    t = gt[:, 0]
    moving = (gt[:, 1] > 7.0) & (np.abs(gt[:, 4]) < 1e-3)
    t_stop = t[np.argmax(moving)] if moving.any() else float('nan')
    sel = (t >= sl[0, 0]) & (t <= t_stop + 5.0)
    g = gt[sel]; tt = g[:, 0]
    cyaw = np.unwrap(sl[:, 4])
    C = (np.interp(tt, sl[:, 0], sl[:, 2]), np.interp(tt, sl[:, 0], sl[:, 3]), np.interp(tt, sl[:, 0], cyaw))
    G = (g[:, 1], g[:, 2], g[:, 3])
    E = compose(C, G)
    A = compose(tuple(x[0] for x in G), inverse(tuple(e[0] for e in E)))
    Ea = compose(A, E)
    return tt, np.hypot(Ea[0] - G[0], Ea[1] - G[1])


def ghosts(z):
    off, s = 0, []
    for clk, (h, w), (ox, oy) in zip(z['maps_clock'], z['maps_shape'], z['maps_origin']):
        g = z['maps_data'][off:off + h * w].reshape(h, w).astype(int); off += h * w
        ys, xs = np.nonzero(g >= 65); wx, wy = ox + (xs + 0.5) * 0.05, oy + (ys + 0.5) * 0.05
        s.append((float(clk), int(((wy >= 0.5) & (wy <= 1.1) & (wx > -9.8) & (wx < 9.8)).sum())))
    t = np.array([a for a, _ in s]); n = np.array([b for _, b in s])
    dt = np.diff(np.append(t, t[-1])); nz = np.nonzero(n)[0]
    if len(nz):
        clear = (t[nz[-1] + 1] if nz[-1] + 1 < len(t) else float('nan')) - t[nz[0]]
    else:
        clear = 0.0
    return int(n.max()), float(np.sum(n * dt)), float(clear), len(t)


R = {}
print(f'{"drive":5s} {"layout":28s} | {"RMS m":>7s} {"final m":>7s} {"max m":>7s} | check vs drift() | {"peak":>4s} {"ghost-s":>7s} {"clear s":>7s} | maps')
recs = [(f's{k}', c) for k in range(1, 6) for _, c in CONDS] + [(f'n{k}', 'raw') for k in range(1, 6)]
for rec, c in recs:
    z = np.load(os.path.join(root, rec, f'replay_{c}_mu1', 'replay.npz'))
    tt, e = err_series(z); d = drift(z)
    ok = abs(e[-1] - d['final']) < 1e-9 and abs(e.max() - d['max']) < 1e-9
    pk, gs, cl, nm = ghosts(z)
    R[(rec, c)] = dict(rms=float(np.sqrt(np.mean(e ** 2))), final=float(e[-1]), max=float(e.max()), peak=pk, gs=gs, clear=cl, n=len(e))
    r = R[(rec, c)]
    name = dict((b, a) for a, b in CONDS).get(c, c) if rec.startswith('s') else 'NO-SUV'
    print(f'{rec:5s} {name:28s} | {r["rms"]:7.4f} {r["final"]:7.4f} {r["max"]:7.4f} | {"same" if ok else "DIFFERENT"} ({len(e)} samples) | '
          f'{pk:4d} {gs:7.1f} {cl:7.2f} | {nm}')


def vals(c, m):
    recs_ = [f'n{k}' for k in range(1, 6)] if c == 'nosuv' else [f's{k}' for k in range(1, 6)]
    return np.round(np.array([R[(r, 'raw' if c == 'nosuv' else c)][m] for r in recs_], float), 6)


print('\nPER LAYOUT (n = 5 drives; NO-SUV = n1..n5): values | mean +- sd [min .. max]')
for m, lab in (('rms', 'RMS localization error (m)'), ('final', 'final error (m)'), ('max', 'max error (m)'),
               ('peak', 'peak ghost cells'), ('gs', 'ghost-seconds'), ('clear', 'first ghost -> lane clear (s)')):
    print(f'{lab}:')
    for name, c in CONDS + [('NO-SUV (ref)', 'nosuv')]:
        v = vals(c, m)
        print(f'   {name:28s}: {", ".join(f"{x:.4f}" if m in ("rms", "final", "max") else f"{x:g}" for x in v):45s} | '
              f'{v.mean():.4f} +- {v.std(ddof=1):.4f} [{v.min():g} .. {v.max():g}]')

print('\nPAIRED vs L0 RAW (diff = layout - RAW per drive s1..s5; Wilcoxon exact two-sided, floor 0.0625 at n = 5)')
for m in ('rms', 'final', 'max', 'gs', 'peak', 'clear'):
    a = vals('raw', m)
    print(f'-- {m}')
    for name, c in CONDS[1:]:
        b = vals(c, m); d = b - a
        ov = 'NO overlap' if a.min() > b.max() or b.min() > a.max() else 'overlap'
        tp = stats.ttest_rel(b, a).pvalue if np.any(d != 0) else float('nan')
        wp = stats.wilcoxon(b, a, mode='exact').pvalue if np.count_nonzero(d) == len(d) else float('nan')
        lower = int(np.sum(d < 0))
        print(f'   {name:28s}: diffs {", ".join(f"{x:+.4f}" for x in d)} | mean {d.mean():+.4f} | lower than RAW in {lower}/5 | '
              f'ranges {ov} | paired t p={tp:.4f} | Wilcoxon p=' + (f'{wp:.4f}' if not math.isnan(wp) else 'n/a (zero diffs)'))
print('\nUNPAIRED vs NO-SUV (reference): Welch / Mann-Whitney exact (floor 2/252 = 0.0079 at 5 vs 5)')
for m in ('rms', 'final', 'max'):
    a = vals('nosuv', m)
    for name, c in CONDS:
        b = vals(c, m)
        print(f'   {m:5s} {name:28s}: mean {b.mean():.4f} vs NO-SUV {a.mean():.4f} | Welch p={stats.ttest_ind(b, a, equal_var=False).pvalue:.4f} | '
              f'MW p={stats.mannwhitneyu(b, a, method="exact").pvalue:.4f}')
print('\nRETAINED SHARE OF L4 (RAW -> layout as a fraction of RAW -> L4), on the means: ' + '; '.join(
    f'{m}: ' + ', '.join(f'{name.split()[0]} {(vals("raw", m).mean() - vals(c, m).mean()) / (vals("raw", m).mean() - vals("l4", m).mean()) * 100:.0f}%'
                         if vals("raw", m).mean() != vals("l4", m).mean() else f'{name.split()[0]} n/a'
                         for name, c in CONDS[1:6]) for m in ('rms', 'gs', 'peak', 'clear')))
