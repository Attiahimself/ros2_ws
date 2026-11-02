#!/usr/bin/env python3
"""Scores every condition of every speed setting into per-run CSVs (ROS 2 Humble system Python). Replays and metrics of
loc_score.py, same params as A5. Settings: S1..S4 under <root>, REF = the existing A5 drives and replays (<a5_root>): scored
again with this script, nothing re-run.
Conditions: RAW, YOLO-2x120, ORACLE-B (replays of the SUV drive), NO-SUV (replay of the paired drive).
Drive facts, from the true poses (extract ego_track, suv_track; not used by any method):
  t_suv_stop : first time after which the SUV stays below 1 mm/s to the end of the recording; empty if it is still moving
               in the last 0.2 s of the recording (S1 by design: recording ends ~8 s after the EGO stops)
  in range   : the SUV's nearest footprint point within 12 m of the laser; seconds of the recording, first, last
  scans in range: scans SLAM processed (/pose stamps of the replay) while the SUV was in range
  also wall clearance, minimum footprint gap ego-SUV, pass complete, margin to each car's first brake (as speed_dryrun_check.py)
Ghost cells: lane cells per 1 s map (loc_score.py). A map time < t_suv_stop belongs to the MOVING phase, otherwise to the PARKED
phase (no parked phase without a t_suv_stop). NO-SUV uses the t_suv_stop of its paired SUV drive.
  gs_moving    : ghost-seconds = sum over moving-phase maps of cells x time to the next map, the only ghost-seconds figure
  peak_moving  : highest cell count in a moving-phase map
  parked_cell_s, parked_peak, parked_final: same sum, peak, and last-map count in the parked phase, not called ghosts
  lane_final   : lane cells in the last map of the replay, whatever the phase
  parked_car_cell_s, parked_trail_cell_s: parked_cell_s split by world x: within 0.5 m of the SUV's rest x (the car itself) or not
Writes <out>/per_run.csv, per_drive.csv, masks.csv, series.npz (error, along-track and ghost series per run, for the plots).
Usage: speed_analyze.py <root> <a5_root> <out_dir> <seed> [<seed> ...]
"""
import csv, math, os, re, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root, a5, out = sys.argv[1:4]
seeds = [int(s) for s in sys.argv[4:]]
os.makedirs(out, exist_ok=True)
SET = [('S1', 0.8, 0.3, 5.669, 17.419), ('S2', 0.8, 0.8, 5.669, 14.669), ('S3', 0.3, 0.3, 8.419, 17.419), ('S4', 0.3, 0.8, 8.419, 14.669),
       ('REF', 0.5, 0.5, 7.62, 16.62)]
COND = {'RAW': ('suv', 'raw'), 'YOLO-2x120': ('suv', 'yolo_2x120'), 'ORACLE-B': ('suv', 'oracle_b'), 'NO-SUV': ('nosuv', 'raw')}
if os.environ.get('SETTINGS'):
    SET = [x for x in SET if x[0] in os.environ['SETTINGS'].split(',')]
base = lambda sc: a5 if sc == 'REF' else os.path.join(root, sc)


def drive_facts(d, ev, es, sv, ss):
    z = np.load(os.path.join(d, 'extract', 'scans.npz'))
    et, st = z['ego_track'], z['suv_track']
    t = et[:, 0]; ex = et[:, 1]; ey = et[:, 2]
    sx = np.interp(t, st[:, 0], st[:, 1]); sy = np.interp(t, st[:, 0], st[:, 2])
    v = np.abs(np.diff(st[:, 1]) / np.maximum(np.diff(st[:, 0]), 1e-6))
    moved = np.nonzero(v >= 1e-3)[0]
    tend = min(t[-1], st[-1, 0])
    ts = st[moved[-1] + 1, 0] if len(moved) and st[moved[-1] + 1, 0] < tend - 0.2 else float('nan')
    lx = ex + 0.17
    sx1, sx2 = sx - 0.3812, sx + 0.0625
    dx = np.maximum(np.maximum(sx1 - lx, lx - sx2), 0); dy = np.maximum(np.maximum(sy - 0.181 - ey, ey - sy - 0.181), 0)
    inr = np.hypot(dx, dy) <= 12.0
    ex1, ex2 = ex - 0.0625, ex + 0.3812
    gx = np.maximum(np.maximum(sx1 - ex2, ex1 - sx2), 0); gy = np.maximum(np.maximum(sy - 0.181 - (ey + 0.181), ey - 0.181 - (sy + 0.181)), 0)
    done = t[np.argmax(sx2 <= ex1)] if (sx2 <= ex1).any() else float('nan')
    te = t[np.argmax(ex >= es)] if (ex >= es).any() else float('nan')
    sod = 9 - st[:, 1]
    tb = st[np.argmax(sod >= ss), 0] if (sod >= ss).any() else float('nan')
    return dict(t_suv_stop=ts, rest_x=float(st[-1, 1]), in_range_s=float(inr.mean() * (t[-1] - t[0])), range_first=float(t[inr][0]), range_last=float(t[inr][-1]),
                rec_end=float(t[-1]), clear_ego=float(10 - ex2.max()), clear_suv=float(sx1.min() + 10), min_gap=float(np.hypot(gx, gy).min()),
                t_pass=float(done), brake_ego=float(te), brake_suv=float(tb), inr_mask=(t, inr))


FIELDS = ['setting', 'seed', 'cond', 'rms', 'final', 'max', 'hfinal', 'hmax', 'atfinal', 'atmean', 'ekf_rms', 'ekf_final', 'poses', 'scans_rx', 'poses_in_range', 't_stop',
          'gs_all', 'gs_moving', 'peak_moving', 'parked_s', 'parked_cell_s', 'parked_peak', 'parked_final', 'parked_car_cell_s', 'parked_trail_cell_s', 'lane_final', 'nmaps', 'final_occ', 'final_on_static']
DF = ['setting', 'seed', 'mode', 'path', 'ego_speed', 'suv_speed', 'live_rms', 'live_poses', 'band', 'imu_lead', 'drawn', 't_suv_stop', 'rest_x', 'in_range_s', 'range_first', 'range_last', 'rec_end', 'clear_ego', 'clear_suv', 'min_gap', 't_pass', 'brake_ego', 'brake_suv']
pr = csv.DictWriter(open(os.path.join(out, 'per_run.csv'), 'w', newline=''), FIELDS); pr.writeheader()
pd = csv.DictWriter(open(os.path.join(out, 'per_drive.csv'), 'w', newline=''), DF); pd.writeheader()
mkf = csv.writer(open(os.path.join(out, 'masks.csv'), 'w', newline='')); mkf.writerow(['setting', 'seed', 'truth', 'masked', 'correct', 'wrong', 'share_pct', 'precision_pct'])
series = {}
for sc, ev, sv, es, ss in SET:
    b = base(sc)
    for s in seeds:
        A = os.path.join(b, f's{s}_suv'); N = os.path.join(b, f's{s}_nosuv')
        f = drive_facts(A, ev, es, sv, ss)
        tin, inr = f.pop('inr_mask')
        ez = np.load(os.path.join(N, 'extract', 'scans.npz'))
        for m, d in (('suv', A), ('nosuv', N)):
            lv = L.score(L.load(d)); log = open(os.path.join(d, 'launch.log')).read()
            g = re.search(r'scale error ([-+\d.]+) %, steering bias ([-+\d.]+) deg', log)
            imu = ''
            ip = os.path.join(b, f's{s}_seed_imu.txt')
            if m == 'suv' and os.path.exists(ip):
                q = re.search(r'leading bit-identical samples (\d+)', open(ip).read()); imu = q.group(1) if q else ''
            row = dict(setting=sc, seed=s, mode=m, path=os.path.realpath(d), ego_speed=ev, suv_speed=sv, live_rms=lv['slam']['rms'], live_poses=lv['poses'],
                       band=int(np.load(os.path.join(d, 'extract', 'scans.npz'))['band'].sum()), imu_lead=imu, drawn=g.group(0) if g else '')
            if m == 'suv':
                row.update(f)
            pd.writerow(row)
        tr = np.load(os.path.join(A, 'extract', 'masks.npz'))['oracle_b']; mk = np.load(os.path.join(A, 'extract', 'masks_yolo_2x120.npz'))['yolo_2x120']
        c_ = int((mk & tr).sum()); mkf.writerow([sc, s, int(tr.sum()), int(mk.sum()), c_, int(mk.sum()) - c_, 100 * c_ / tr.sum(), 100 * c_ / mk.sum() if mk.sum() else float('nan')])
        for c, (m, rc) in COND.items():
            rp = os.path.join(b, f's{s}_{m}', f'replay_{rc}_mu1', 'replay.npz')
            o = L.score(L.load(rp)); sl, g = o['slam'], o['ghost']
            tm = np.array([a for a, _ in g['series']]); n = np.array([x for _, x in g['series']], dtype=float)
            dt = np.diff(np.append(tm, tm[-1]))
            ts = f['t_suv_stop']
            mov = tm < ts if not math.isnan(ts) else np.ones(len(tm), bool)
            park = ~mov
            car = np.array([np.sum(np.abs(x - f['rest_x']) <= 0.5) for x in g['lane_x']], dtype=float)
            pose_t = np.load(rp)['pose']
            row = dict(setting=sc, seed=s, cond=c, rms=sl['rms'], final=sl['final'], max=sl['max'], hfinal=sl['hfinal'], hmax=sl['hmax'], atfinal=sl['atfinal'], atmean=sl['atmean'],
                       ekf_rms=o['ekf']['rms'], ekf_final=o['ekf']['final'], poses=o['poses'], scans_rx=o['scans_rx'], t_stop=o['t_stop'],
                       poses_in_range=int(inr[np.clip(np.searchsorted(tin, pose_t), 0, len(tin) - 1)].sum()) if m == 'suv' else '',
                       gs_all=g['gs'], gs_moving=float((n * dt)[mov].sum()), peak_moving=int(n[mov].max()) if mov.any() else 0,
                       parked_s=float(dt[park].sum()), parked_cell_s=float((n * dt)[park].sum()), parked_peak=int(n[park].max()) if park.any() else 0,
                       parked_final=int(n[-1]) if park.any() else 0, parked_car_cell_s=float((car * dt)[park].sum()), parked_trail_cell_s=float(((n - car) * dt)[park].sum()),
                       lane_final=int(n[-1]), nmaps=g['nmaps'], final_occ=o.get('final_map_occ'), final_on_static=o.get('final_map_on_static'))
            pr.writerow(row)
            k = f'{sc}_{s}_{c}'
            series[k + '_t'] = sl['t'][::10]; series[k + '_e'] = sl['e'][::10]; series[k + '_at'] = sl['at'][::10]; series[k + '_gt'] = tm; series[k + '_gn'] = n
    print('scored', sc, flush=True)
np.savez_compressed(os.path.join(out, 'series.npz'), **series)
