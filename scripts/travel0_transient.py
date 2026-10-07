#!/usr/bin/env python3
"""Part 1 follow-up: ghost cells DURING the run, from replays logged with DRIFT_LOGGER_ALL_MAPS=1 (every /map SLAM
Toolbox published, ~every 10 s of sim time). ROS 2 Humble system Python.
Ghost cells as in Part 1 (corrected definition): occupied (>= 65), -9.8 < x < 9.8, y 0.5..1.1 (lane) and
0.4..1.2 (wide). Per replay: every map's count with its sim time and the SUV / ego x at that time; peak = the
largest count over the run. Pairs RAW vs YOLO-FT and RAW vs ORACLE-A per recording in the parked-ego 5-pair
format (values, mean, sd, range, per-pair reduction) for the peak and for each map index; the maps of a pair
are published within ~0.4 s sim of each other (listed), so map index k compares the same moment of the pass.
Usage: travel0_transient.py <drift_root> <suffix e.g. t0_allmaps>
"""
import os, sys
import numpy as np

root, suffix = sys.argv[1], sys.argv[2]
CONDS = ('raw', 'yolo_ft', 'oracle_a')


def maps(z):
    off = 0
    for clk, (h, w), (ox, oy) in zip(z['maps_clock'], z['maps_shape'], z['maps_origin']):
        g = z['maps_data'][off:off + h * w].reshape(h, w).astype(int); off += h * w
        ys, xs = np.nonzero(g >= 65)
        wx, wy = ox + (xs + 0.5) * 0.05, oy + (ys + 0.5) * 0.05
        inx = (wx > -9.8) & (wx < 9.8)
        yield clk, int(((wy >= 0.5) & (wy <= 1.1) & inx).sum()), int(((wy >= 0.4) & (wy <= 1.2) & inx).sum()), \
            wx[(wy >= 0.4) & (wy <= 1.2) & inx]


R = {}
for k in range(1, 6):
    e = np.load(os.path.join(root, f's{k}', 'extract', 'scans.npz'))
    st, eg = e['suv_track'], e['ego_track']
    for c in CONDS:
        z = np.load(os.path.join(root, f's{k}', f'replay_{c}_{suffix}', 'replay.npz'))
        rows = []
        for clk, lane, wide, xs in maps(z):
            sx = st[min(np.searchsorted(st[:, 0], clk), len(st) - 1), 1]
            ex = eg[min(np.searchsorted(eg[:, 0], clk), len(eg) - 1), 1]
            rows.append((clk, lane, wide, sx, ex, (float(xs.min()), float(xs.max())) if len(xs) else None))
        R[(k, c)] = rows
        print(f's{k} {c:8s}: ' + ' | '.join(f'{clk:5.1f}s SUV {sx:5.1f} ego {ex:5.1f}: lane {l:3d} wide {w:3d}'
                                           + (f' x {xr[0]:.1f}..{xr[1]:.1f}' if xr else '') for clk, l, w, sx, ex, xr in rows))
        fin = np.load(os.path.join(root, f's{k}', f'replay_{c}_t0', 'replay.npz'))['map_data'] if suffix.startswith('t0') else None
        if fin is not None:
            print(f'      final map identical to replay_{c}_t0: {np.array_equal(fin, z["map_data"])}')


def pair_table(name, getter):
    print(f'\n{name}')
    for other, lab in (('yolo_ft', 'YOLO-FT'), ('oracle_a', 'ORACLE-A')):
        for m, mi in (('lane', 1), ('wide', 2)):
            a = np.array([getter(R[(k, 'raw')], mi) for k in range(1, 6)], float)
            b = np.array([getter(R[(k, other)], mi) for k in range(1, 6)], float)
            red = [f'{100 * (x - y) / x:.1f}%' if x else 'n/a' for x, y in zip(a, b)]
            ov = 'NO overlap' if a.min() > b.max() or b.min() > a.max() else 'OVERLAP'
            print(f'  {m}: RAW {", ".join(f"{x:g}" for x in a)} (mean {a.mean():.1f} sd {a.std(ddof=1):.1f}) | {lab} '
                  f'{", ".join(f"{x:g}" for x in b)} (mean {b.mean():.1f} sd {b.std(ddof=1):.1f}) | per-pair reduction '
                  f'{", ".join(red)} | reduction of means ' + (f'{100 * (a.mean() - b.mean()) / a.mean():.1f}%' if a.mean() else 'n/a')
                  + f' | ranges {ov}')


pair_table('PEAK over the run (max over all published maps)', lambda rows, i: max(r[i] for r in rows))
n = min(len(R[(k, c)]) for k in range(1, 6) for c in CONDS)
for j in range(n):
    times = [R[(k, c)][j][0] for k in range(1, 6) for c in CONDS]
    pair_table(f'MAP {j + 1} (sim time {min(times):.2f}..{max(times):.2f} s across all 15 replays)', lambda rows, i, j=j: rows[j][i])
