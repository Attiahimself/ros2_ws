#!/usr/bin/env python3
"""Scores the lead-car study (2026-11-05/06; pilot geometry, docs/thesis_samedir_pilot_2026-11-03.txt) into CSVs for
leadcar_report.py. ROS 2 Humble system Python; run with GHOST_LANE="-1.1 -0.5" (the ego's lane).
Conditions: RAW, YOLO-2x120, ORACLE-B (replays of the SUV drive), NO-SUV (replay of the paired drive); loc_score.py metrics.
Lane cells, split as samedir_analyze.py (owner request 2026-11-03), per 1 s map:
  (a) CAR   = cells within the SUV's current footprint x [x_s - 0.0625, x_s + 0.3812] +- MARGIN (default 0.2 m), placed at the
              true SUV x + this replay's along-track error at the map time (held after the scoring window)
  (b) TRAIL = every other lane cell: the only ghost figure (ghost-s = (b) cells x time to the next map, whole replay).
              NO-SUV has no car: all its lane cells are (b).
Masks (SUV drive): ORACLE-B truth = footprint + 0.15 m from the true poses (extract/masks.npz); YOLO-2x120 = masks_yolo_2x120;
  share masked = correct / truth, precision = correct / masked. Unmasked SUV returns (truth & ~YOLO) by where they are:
  out_fov = outside the front camera's 120 deg view (bearing from the camera at base_link (0.37, 0) beyond +-60 deg);
  no_box  = inside it, but the scan has no YOLO box on the front frame (no detection or no saved frame);
  box     = inside it and a front box exists (the return is outside the box's u-range or beyond the 0.6 m depth gate);
  and by phase: cruise (before the SUV brakes, true x >= 7.619), closing (SUV braking to the ego's stop), parked (after both
  stopped).
Writes <out>/per_run.csv, masks.csv, unmasked.csv, series.npz (error, along-track and lane-cell series per run).
Usage: GHOST_LANE="-1.1 -0.5" leadcar_analyze.py <root> <out_dir> <seed> [<seed> ...]
"""
import csv, math, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root, out = sys.argv[1:3]
seeds = [int(s) for s in sys.argv[3:]]
os.makedirs(out, exist_ok=True)
MARGIN = float(os.environ.get('MARGIN', 0.2))
COND = {'RAW': ('suv', 'raw'), 'YOLO-2x120': ('suv', 'yolo_2x120'), 'ORACLE-B': ('suv', 'oracle_b'), 'NO-SUV': ('nosuv', 'raw')}
SUV_BRAKE_X = -6.556 + 14.175
CAM_X, HALF_FOV = 0.37, 60.0

FIELDS = ['seed', 'cond', 'rms', 'final', 'max', 'hfinal', 'atfinal', 'atmean', 'atmin', 'ekf_rms', 'poses', 'scans_rx', 't_stop', 't_suv_brake', 't_suv_stop',
          'ghost_s', 'ghost_s_moving', 'ghost_s_parked', 'ghost_peak', 'ghost_final', 'car_cell_s', 'car_final', 'lane_final']
pr = csv.DictWriter(open(os.path.join(out, 'per_run.csv'), 'w', newline=''), FIELDS); pr.writeheader()
mkf = csv.writer(open(os.path.join(out, 'masks.csv'), 'w', newline=''))
mkf.writerow(['seed', 'truth', 'masked', 'correct', 'wrong', 'share_pct', 'precision_pct', 'scans_with_suv', 'scans_with_suv_masked_any'])
umf = csv.writer(open(os.path.join(out, 'unmasked.csv'), 'w', newline=''))
umf.writerow(['seed', 'phase', 'truth', 'unmasked', 'out_fov', 'no_box', 'box', 'box_beyond_gate', 'box_outside_u'])
series = {}
for s in seeds:
    A = os.path.join(root, f's{s}_suv')
    z = np.load(os.path.join(A, 'extract', 'scans.npz'))
    st = z['suv_track']
    v = np.abs(np.diff(st[:, 1]) / np.maximum(np.diff(st[:, 0]), 1e-6)); mv = np.nonzero(v >= 1e-3)[0]
    ts = st[mv[-1] + 1, 0] if len(mv) and st[mv[-1] + 1, 0] < st[-1, 0] - 0.2 else float('nan')
    tb = st[np.argmax(st[:, 1] >= SUV_BRAKE_X), 0]
    for c, (m, rc) in COND.items():
        rp = os.path.join(root, f's{s}_{m}', f'replay_{rc}_mu1', 'replay.npz')
        o = L.score(L.load(rp)); sl, g = o['slam'], o['ghost']
        ser = np.array(g['series'], dtype=float)
        dt = np.diff(np.append(ser[:, 0], ser[-1, 0] + g['dtmed']))
        mov = ser[:, 0] < ts if np.isfinite(ts) else np.ones(len(ser), bool)
        car = np.zeros(len(ser))
        if m == 'suv':
            at = np.interp(ser[:, 0], sl['t'], sl['at'])
            cx = np.interp(ser[:, 0], st[:, 0], st[:, 1]) + at
            for i, lx in enumerate(g['lane_x']):
                lx = np.asarray(lx)
                car[i] = np.sum((lx >= cx[i] - 0.0625 - MARGIN) & (lx <= cx[i] + 0.3812 + MARGIN))
        trail = ser[:, 1] - car
        pr.writerow(dict(seed=s, cond=c, rms=sl['rms'], final=sl['final'], max=sl['max'], hfinal=sl['hfinal'], atfinal=sl['atfinal'], atmean=sl['atmean'],
                         atmin=float(sl['at'].min()), ekf_rms=o['ekf']['rms'], poses=o['poses'], scans_rx=o['scans_rx'], t_stop=o['t_stop'], t_suv_brake=tb, t_suv_stop=ts,
                         ghost_s=float((trail * dt).sum()), ghost_s_moving=float((trail * dt)[mov].sum()), ghost_s_parked=float((trail * dt)[~mov].sum()),
                         ghost_peak=int(trail.max()), ghost_final=int(trail[-1]), car_cell_s=float((car * dt).sum()), car_final=int(car[-1]), lane_final=int(ser[-1, 1])))
        k = f'{s}_{c}'
        series[k + '_t'] = sl['t'][::10]; series[k + '_e'] = sl['e'][::10]; series[k + '_at'] = sl['at'][::10]
        series[k + '_gt'] = ser[:, 0]; series[k + '_gn'] = trail
    # masks
    tr = np.load(os.path.join(A, 'extract', 'masks.npz'))['oracle_b']; mk = np.load(os.path.join(A, 'extract', 'masks_yolo_2x120.npz'))['yolo_2x120']
    c_ = int((mk & tr).sum())
    has = tr.any(1)
    mkf.writerow([s, int(tr.sum()), int(mk.sum()), c_, int(mk.sum()) - c_, 100 * c_ / tr.sum(), 100 * c_ / mk.sum() if mk.sum() else float('nan'),
                  int(has.sum()), int((has & (mk & tr).any(1)).sum())])
    # unmasked SUV returns: where
    boxes = {}
    for r in csv.DictReader(open(os.path.join(A, 'extract', 'dets_yolo_2x120.csv'))):
        if r['cam'] == 'camera_front':
            boxes.setdefault(round(float(r['scan_stamp']), 3), []).append(float(r['conf']))
    stamps = np.round(z['stamps'], 3)
    i, j = np.nonzero(tr & ~mk)
    LX, LY, LW = z['laser']
    ang = z['angle_min'][i] + z['angle_inc'][i] * j; r_ = z['ranges'][i, j]
    bx, by = LX + r_ * np.cos(LW + ang), LY + r_ * np.sin(LW + ang)
    inf = np.abs(np.degrees(np.arctan2(by, bx - CAM_X))) <= HALF_FOV
    hb = np.array([stamps[k] in boxes for k in i], dtype=bool)
    # in view with a box: beyond the gate if a masked return of the same scan in view lies nearer (in camera depth) by > 0.6 m
    xc = bx - CAM_X
    beyond = np.zeros(len(i), bool)
    for n_, k in enumerate(i):
        if inf[n_] and hb[n_]:
            jj = np.nonzero(mk[k])[0]
            if len(jj):
                a2 = z['angle_min'][k] + z['angle_inc'][k] * jj; r2 = z['ranges'][k, jj]
                x2 = LX + r2 * np.cos(LW + a2) - CAM_X
                beyond[n_] = xc[n_] > x2.min() + 0.6
    t_ = z['stamps'][i]
    ts_e = L.score(L.load(os.path.join(A, 'replay_raw_mu1', 'replay.npz')))['t_stop']
    ph = np.where(t_ < tb, 'cruise', np.where(t_ < max(ts if np.isfinite(ts) else 0, ts_e), 'closing', 'parked'))
    tph = np.where(z['stamps'] < tb, 'cruise', np.where(z['stamps'] < max(ts if np.isfinite(ts) else 0, ts_e), 'closing', 'parked'))
    for p in ('all', 'cruise', 'closing', 'parked'):
        sel = np.ones(len(i), bool) if p == 'all' else ph == p
        ntr = int(tr.sum()) if p == 'all' else int(tr[tph == p].sum())
        umf.writerow([s, p, ntr, int(sel.sum()), int((sel & ~inf).sum()), int((sel & inf & ~hb).sum()), int((sel & inf & hb).sum()),
                      int((sel & inf & hb & beyond).sum()), int((sel & inf & hb & ~beyond).sum())])
    print(f'seed {s} done', flush=True)
np.savez_compressed(os.path.join(out, 'series.npz'), **series)
print('written', out)
