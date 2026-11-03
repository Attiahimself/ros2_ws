#!/usr/bin/env python3
"""Scores the same-direction pilot (2026-11-03): per seed RAW and ORACLE-B (replays of the SUV drive) and NO-SUV (replay of
the paired drive), loc_score.py metrics, ghost cells in the EGO's lane (run with GHOST_LANE="-1.1 -0.5").
  t_suv_stop : first time after which the SUV stays below 1 mm/s to the end of the recording (extract suv_track, true pose)
  lane cells : split per map (owner request 2026-11-03) into
               (a) CAR   = cells within the SUV's current footprint x [x_s - 0.0625, x_s + 0.3812] +- MARGIN (default 0.2 m:
                           ORACLE-B's 0.15 m + one 0.05 m cell), placed where SLAM maps it: true SUV x + this replay's
                           along-track error at the map time (SLAM's own lag shifts the mapped car; held after the window)
               (b) TRAIL = every other lane cell (left behind, or anywhere else): the ONLY ghost figure. ahead = the part of
                           (b) in front of the car window (reported apart). NO-SUV has no car: all its lane cells are (b).
  ghost-s    : (b) cells x time to the next map, whole replay; also split at t_suv_stop (moving / parked phase)
  lane cell-s: (a) + (b), the unsplit figure of the first pilot report (moving phase / parked phase), kept for comparison
Prints one table per metric and writes <out>/pilot_per_run.csv. MARGIN in the environment changes the car window.
Usage: GHOST_LANE="-1.1 -0.5" samedir_analyze.py <root> <out_dir> <seed> [<seed> ...]
"""
import csv, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root, out = sys.argv[1:3]
seeds = [int(s) for s in sys.argv[3:]]
os.makedirs(out, exist_ok=True)
MARGIN = float(os.environ.get('MARGIN', 0.2))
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
        car = np.zeros(len(ser)); ahead = np.zeros(len(ser))
        if m == 'suv':
            at = np.interp(ser[:, 0], sl['t'], sl['at'])
            cx = np.interp(ser[:, 0], st[:, 0], st[:, 1]) + at
            for i, lx in enumerate(g['lane_x']):
                lx = np.asarray(lx)
                car[i] = np.sum((lx >= cx[i] - 0.0625 - MARGIN) & (lx <= cx[i] + 0.3812 + MARGIN))
                ahead[i] = np.sum(lx > cx[i] + 0.3812 + MARGIN)
        trail = ser[:, 1] - car
        rows.append(dict(seed=s, cond=c, rms=sl['rms'], final=sl['final'], max=sl['max'], atfinal=sl['atfinal'], atmean=sl['atmean'],
                         ghost_s=float((trail * dt).sum()), ghost_s_moving=float((trail * dt)[mov].sum()), ghost_s_parked=float((trail * dt)[~mov].sum()),
                         ghost_peak=int(trail.max()), ghost_final=int(trail[-1]), ghost_ahead_s=float((ahead * dt).sum()),
                         car_cell_s=float((car * dt).sum()), car_final=int(car[-1]),
                         lane_s_moving=float((ser[:, 1] * dt)[mov].sum()), lane_s_parked=float((ser[:, 1] * dt)[~mov].sum()), lane_final=int(ser[-1, 1]), poses=o['poses'],
                         scans_rx=o['scans_rx'], t_stop=o['t_stop'], t_suv_stop=ts))
with open(os.path.join(out, 'pilot_per_run.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
V = {(r['seed'], r['cond']): r for r in rows}
for k, lab, dp in [('rms', 'SLAM RMS m', 4), ('final', 'final m', 4), ('atfinal', 'along-track final m (+ = ahead of truth)', 4),
                   ('atmean', 'along-track mean m', 4), ('ghost_s', 'GHOST-S = (b) trail cell-s, whole replay', 1),
                   ('ghost_s_moving', '(b) trail cell-s, moving phase', 1), ('ghost_s_parked', '(b) trail cell-s, parked phase', 1),
                   ('ghost_peak', '(b) peak trail cells', 0), ('ghost_final', '(b) trail cells in the final map', 0), ('ghost_ahead_s', '(b) part ahead of the car window, cell-s', 1),
                   ('car_cell_s', '(a) car cell-s (real object, not ghosts)', 1), ('car_final', '(a) car cells in the final map', 0),
                   ('lane_s_moving', 'unsplit lane cell-s, moving phase (first report)', 1), ('lane_s_parked', 'unsplit lane cell-s, parked phase (first report)', 1),
                   ('lane_final', 'unsplit lane cells, final map', 0), ('poses', 'scans processed', 0)]:
    print(f'\n{lab}\n| seed | RAW | ORACLE-B | NO-SUV | RAW - NO-SUV | ORACLE-B - NO-SUV |\n|---|---|---|---|---|---|')
    a = {c: np.array([float(V[(s, c)][k]) for s in seeds]) for c in COND}
    for i, s in enumerate(seeds):
        print(f"| {s} | {a['RAW'][i]:.{dp}f} | {a['ORACLE-B'][i]:.{dp}f} | {a['NO-SUV'][i]:.{dp}f} | {a['RAW'][i] - a['NO-SUV'][i]:+.{dp}f} | {a['ORACLE-B'][i] - a['NO-SUV'][i]:+.{dp}f} |")
    d = a['RAW'] - a['NO-SUV']
    print(f"| mean | {a['RAW'].mean():.{dp}f} | {a['ORACLE-B'].mean():.{dp}f} | {a['NO-SUV'].mean():.{dp}f} | {d.mean():+.{dp}f} | {(a['ORACLE-B'] - a['NO-SUV']).mean():+.{dp}f} |")
    print(f"RAW - NO-SUV: worse on {int((d > 0).sum())}/{len(seeds)}, better on {int((d < 0).sum())}/{len(seeds)}, sd {d.std(ddof=1):.{max(dp, 1)}f}")
print(f'\ncar window margin {MARGIN} m')
print('t_suv_stop per seed:', {s: round(V[(s, 'RAW')]['t_suv_stop'], 2) for s in seeds}, '| ego t_stop:', {s: round(V[(s, 'RAW')]['t_stop'], 2) for s in seeds})
