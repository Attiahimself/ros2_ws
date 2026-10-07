#!/usr/bin/env python3
"""Part 2 analysis: ghost trail over time and drift, replays at map_update_interval 1 s (scripts/mu1_replays.sh).
ROS 2 Humble system Python. drift() is executed from scripts/drift_analyze.py's own source (same definition).
Ghost cells = occupied (>= 65) cells with centre y 0.5..1.1 (SUV lane) and -9.8 < x < 9.8, counted in EVERY /map.
Per replay:
  peak          largest count over all maps
  t_first       sim time of the first map with a ghost cell
  t_clear       sim time of the first map after which the lane stays at 0 until the end of the run
  duration      t_clear - t_first (0 if no ghost ever)
  ghost-s       sum over maps of count x (time to the next map); ghost-s (x1 s) = sum of counts x 1 s
  final / max drift (m)
Drift check: each condition's drift against its earlier replay with the committed params (replay_<cond>, map timer
default): identical or not, per run.
Usage: mu1_analyze.py <drift_root> <suffix>
"""
import os, sys
import numpy as np
from scipy import stats

root, suf = sys.argv[1], sys.argv[2]
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'drift_analyze.py')).read()
exec(src.split('root = sys.argv[1]')[0] + src.split('root = sys.argv[1]')[1].split('# parked SUV poses')[0])
CONDS = [('RAW', 'raw'), ('YOLO-FT', 'yolo_ft'), ('ORACLE-A', 'oracle_a'), ('ORACLE-A360', 'oracle_a360'), ('ORACLE-B', 'oracle_b')]


def series(z):
    off, out = 0, []
    for clk, (h, w), (ox, oy) in zip(z['maps_clock'], z['maps_shape'], z['maps_origin']):
        g = z['maps_data'][off:off + h * w].reshape(h, w).astype(int); off += h * w
        ys, xs = np.nonzero(g >= 65)
        wx, wy = ox + (xs + 0.5) * 0.05, oy + (ys + 0.5) * 0.05
        out.append((float(clk), int(((wy >= 0.5) & (wy <= 1.1) & (wx > -9.8) & (wx < 9.8)).sum())))
    return out


R = {}
recs = [(f's{k}', c) for k in range(1, 6) for _, c in CONDS] + [(f'n{k}', 'raw') for k in range(1, 6)]
for rec, c in recs:
    z = np.load(os.path.join(root, rec, f'replay_{c}_{suf}', 'replay.npz'))
    s = series(z)
    t = np.array([a for a, _ in s]); n = np.array([b for _, b in s])
    dt = np.diff(np.append(t, t[-1]))
    nz = np.nonzero(n)[0]
    if len(nz):
        t_first = t[nz[0]]; last = nz[-1]
        t_clear = t[last + 1] if last + 1 < len(t) else float('nan')
    else:
        t_first = t_clear = float('nan')
    d = drift(z)
    orig = os.path.join(root, rec, f'replay_{c}', 'replay.npz')
    same = None
    if os.path.exists(orig):
        do = drift(np.load(orig))
        same = (round(do['final'], 6) == round(d['final'], 6) and round(do['max'], 6) == round(d['max'], 6), do['final'], do['max'])
    R[(rec, c)] = dict(peak=int(n.max()), t_first=t_first, t_clear=t_clear,
                       dur=(t_clear - t_first) if len(nz) else 0.0, gs=float(np.sum(n * dt)), gs1=float(n.sum()),
                       final=d['final'], max=d['max'], nmaps=len(t), dtmed=float(np.median(np.diff(t))), same=same,
                       series=s)
    r = R[(rec, c)]
    print(f'{rec:>3} {c:>11} | maps {r["nmaps"]:3d} (median interval {r["dtmed"]:.2f} s) | peak {r["peak"]:3d} | first {r["t_first"]:6.2f} s'
          f' clear {r["t_clear"]:6.2f} s duration {r["dur"]:5.2f} s | ghost-s {r["gs"]:7.1f} (x1 s {r["gs1"]:6.0f}) | '
          f'final {r["final"]:.4f} max {r["max"]:.4f} | ' +
          (f'drift vs earlier replay: {"SAME" if same[0] else "DIFFERENT"} (earlier {same[1]:.4f} / {same[2]:.4f})' if same else 'no earlier replay'))
    print('      ' + ' '.join(f'{a:.1f}:{b}' for a, b in s if b) or '      (no ghost cells in any map)')


def vals(c, m):
    recs_ = [f'n{k}' for k in range(1, 6)] if c == 'nosuv' else [f's{k}' for k in range(1, 6)]
    return np.round(np.array([R[(r, 'raw' if c == 'nosuv' else c)][m] for r in recs_], float), 6)


print('\nPER CONDITION (n = 5): values s1..s5 (NO-SUV n1..n5) | mean +- sd [min .. max]')
for m, lab in (('peak', 'peak ghost cells'), ('dur', 'duration first ghost -> lane clear (s)'), ('gs', 'ghost-seconds'),
               ('gs1', 'ghost-seconds (x 1 s)'), ('final', 'final drift (m)'), ('max', 'max drift (m)')):
    print(f'{lab}:')
    for name, c in CONDS + [('NO-SUV', 'nosuv')]:
        v = vals(c, m)
        print(f'   {name:>11}: {", ".join(f"{x:g}" for x in v):45s} | {v.mean():.4f} +- {v.std(ddof=1):.4f} [{v.min():g} .. {v.max():g}]')

print('\nPER-PAIR vs RAW (same recordings): values, per-pair reduction, reduction of means, range overlap, paired t')
for m in ('peak', 'dur', 'gs', 'final', 'max'):
    a = vals('raw', m)
    for name, c in CONDS[1:]:
        b = vals(c, m)
        red = [f'{100 * (x - y) / x:.1f}%' if x else 'n/a' for x, y in zip(a, b)]
        ov = 'NO overlap' if a.min() > b.max() or b.min() > a.max() else 'OVERLAP'
        p = stats.ttest_rel(b, a).pvalue if np.any(b != a) else float('nan')
        print(f'  {m:5s} RAW {", ".join(f"{x:g}" for x in a)} | {name} {", ".join(f"{x:g}" for x in b)} | per-pair '
              f'{", ".join(red)} | means {a.mean():.3f} -> {b.mean():.3f}' +
              (f' ({100 * (a.mean() - b.mean()) / a.mean():.1f}%)' if a.mean() else '') + f' | {ov} | paired t p={p:.4f}')
print('\nORACLE-A360 vs ORACLE-B (paired): ' + ', '.join(
    f'{m} {", ".join(f"{x:+g}" for x in vals("oracle_a360", m) - vals("oracle_b", m))}' for m in ('peak', 'dur', 'gs', 'final', 'max')))
