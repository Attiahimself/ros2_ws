#!/usr/bin/env python3
"""Scores the same-direction pilot (2026-11-03): per seed RAW and ORACLE-B (replays of the SUV drive) and NO-SUV (replay of
the paired drive), loc_score.py metrics, ghost cells in the EGO's lane (run with GHOST_LANE="-1.1 -0.5").
  t_suv_stop : first time after which the SUV stays below 1 mm/s to the end of the recording (extract suv_track, true pose)
  ghost-s    : moving phase only (map time < t_suv_stop), cells x time to the next map; parked phase reported apart
Prints one table per metric and writes <out>/pilot_per_run.csv.
Usage: GHOST_LANE="-1.1 -0.5" samedir_analyze.py <root> <out_dir> <seed> [<seed> ...]
"""
import csv, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root, out = sys.argv[1:3]
seeds = [int(s) for s in sys.argv[3:]]
os.makedirs(out, exist_ok=True)
COND = {'RAW': ('suv', 'raw'), 'ORACLE-B': ('suv', 'oracle_b'), 'NO-SUV': ('nosuv', 'raw')}
rows = []
for s in seeds:
    st = np.load(os.path.join(root, f's{s}_suv', 'extract', 'scans.npz'))['suv_track']
    v = np.abs(np.diff(st[:, 1]) / np.maximum(np.diff(st[:, 0]), 1e-6))
    mv = np.nonzero(v >= 1e-3)[0]
    ts = st[mv[-1] + 1, 0] if len(mv) and st[mv[-1] + 1, 0] < st[-1, 0] - 0.2 else float('nan')
    for c, (m, rp) in COND.items():
        o = L.score(L.load(os.path.join(root, f's{s}_{m}', f'replay_{rp}_mu1', 'replay.npz')))
        sl, g = o['slam'], o['ghost']
        ser = np.array(g['series'], dtype=float)
        dt = np.diff(np.append(ser[:, 0], ser[-1, 0] + g['dtmed']))
        mov = ser[:, 0] < ts if np.isfinite(ts) else np.ones(len(ser), bool)
        rows.append(dict(seed=s, cond=c, rms=sl['rms'], final=sl['final'], max=sl['max'], atfinal=sl['atfinal'], atmean=sl['atmean'],
                         gs_moving=float((ser[:, 1] * dt)[mov].sum()), peak_moving=int(ser[mov, 1].max()) if mov.any() else 0,
                         parked_cell_s=float((ser[:, 1] * dt)[~mov].sum()), lane_final=int(ser[-1, 1]), poses=o['poses'],
                         scans_rx=o['scans_rx'], t_stop=o['t_stop'], t_suv_stop=ts))
with open(os.path.join(out, 'pilot_per_run.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
V = {(r['seed'], r['cond']): r for r in rows}
for k, lab, dp in [('rms', 'SLAM RMS m', 4), ('final', 'final m', 4), ('atfinal', 'along-track final m (+ = ahead of truth)', 4),
                   ('atmean', 'along-track mean m', 4), ('gs_moving', 'ghost-s moving phase (ego lane)', 1), ('peak_moving', 'peak ghost cells', 0),
                   ('parked_cell_s', 'parked-phase lane cell-s', 1), ('lane_final', 'lane cells final map', 0), ('poses', 'scans processed', 0)]:
    print(f'\n{lab}\n| seed | RAW | ORACLE-B | NO-SUV | RAW - NO-SUV | ORACLE-B - NO-SUV |\n|---|---|---|---|---|---|')
    a = {c: np.array([float(V[(s, c)][k]) for s in seeds]) for c in COND}
    for i, s in enumerate(seeds):
        print(f"| {s} | {a['RAW'][i]:.{dp}f} | {a['ORACLE-B'][i]:.{dp}f} | {a['NO-SUV'][i]:.{dp}f} | {a['RAW'][i] - a['NO-SUV'][i]:+.{dp}f} | {a['ORACLE-B'][i] - a['NO-SUV'][i]:+.{dp}f} |")
    d = a['RAW'] - a['NO-SUV']
    print(f"| mean | {a['RAW'].mean():.{dp}f} | {a['ORACLE-B'].mean():.{dp}f} | {a['NO-SUV'].mean():.{dp}f} | {d.mean():+.{dp}f} | {(a['ORACLE-B'] - a['NO-SUV']).mean():+.{dp}f} |")
    print(f"RAW - NO-SUV: worse on {int((d > 0).sum())}/{len(seeds)}, better on {int((d < 0).sum())}/{len(seeds)}, sd {d.std(ddof=1):.{max(dp, 1)}f}")
print('\nt_suv_stop per seed:', {s: round(V[(s, 'RAW')]['t_suv_stop'], 2) for s in seeds}, '| ego t_stop:', {s: round(V[(s, 'RAW')]['t_stop'], 2) for s in seeds})
