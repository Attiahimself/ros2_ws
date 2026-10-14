#!/usr/bin/env python3
"""Per-seed look at HOW the SUV changes SLAM's localization (paired experiment replays, realistic stack).
ROS 2 Humble system Python. For one seed, conditions RAW / ORACLE-B (SUV drive) and NO-SUV (no-SUV drive):
  error series   loc_score alignment (A = G0 o E0^-1), error split into along-track (world x) and cross-track (world y)
                 and heading, sampled every 1 s
  correction     C = slam_map -> odom, every 1 s (what scan matching has added to the EKF)
  SUV context    per 1 s: SUV returns in the scans (extract band count, SUV drive), ghost cells in the RAW map
  divergence     first time |RAW - ORACLE-B| along-track error difference exceeds 0.02 m and its value at the end
  SUV-in-scan vs map (RAW): for every scan SLAM processed (/pose stamp = scan stamp), the scan's SUV returns are put
                 into slam_map with SLAM's own pose for that scan (C o O at the stamp, laser offset) and their
                 distance to the nearest occupied cell of the last map published BEFORE that scan is measured; a
                 return within 0.05 m (one cell) of an occupied cell is "on structure" (the scan matcher can lock it).
                 The occupied cells are labelled ghost (inside the SUV-lane band in world coordinates) or static.
All-seed summary (--all): final along-track / cross-track error per condition and the RAW - ORACLE-B shift.
Usage: seed_investigate.py <root> <seed> | seed_investigate.py <root> --all <seed> [<seed> ...]
"""
import math, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root = sys.argv[1]
COND = {'RAW': ('suv', 'raw'), 'ORACLE-B': ('suv', 'oracle_b'), 'NO-SUV': ('nosuv', 'raw')}


def series(d):
    """per true-pose sample in the score window: t, ex (along), ey (cross), eh (deg), C (x, y, yaw), A"""
    o = L.score(d)
    gt = L._last_per_stamp(d['gt'])
    sl = L._last_per_stamp(d['slam'])
    ob = L._last_per_stamp(d['odom_bl'])
    t = gt[:, 0]
    sel = (t >= sl[0, 0]) & (t <= o['t_stop'] + 5.0)
    g = gt[sel]; tt = g[:, 0]
    C = L._interp(sl, tt, (1, 2, 3))
    E = L.compose(C, L._interp(ob, tt, (1, 2, 3)))
    Ea = L.compose(o['A'], E)
    return dict(t=tt, ex=Ea[0] - g[:, 1], ey=Ea[1] - g[:, 2], eh=np.degrees(L.wrap(Ea[2] - g[:, 3])),
                C=C, A=o['A'], o=o, sl=sl, ob=ob)


def load(seed):
    S = {}
    for c, (m, rc) in COND.items():
        S[c] = series(L.load(os.path.join(root, f's{seed}_{m}', f'replay_{rc}_mu1', 'replay.npz')))
    return S


if sys.argv[2] == '--all':
    print('seed | final along-track (x) error m: RAW  ORACLE-B  NO-SUV | RAW-ORACLE-B | final cross-track (y): RAW ORACLE-B NO-SUV'
          ' | EKF final along-track m | drawn scale %, steer deg')
    import re
    for seed in [int(s) for s in sys.argv[3:]]:
        S = load(seed)
        ekf = S['RAW']['o']['ekf']
        # EKF along-track at the end: O aligned at its first sample
        d = L.load(os.path.join(root, f's{seed}_suv', 'replay_raw_mu1', 'replay.npz'))
        ob = L._last_per_stamp(d['odom_bl']); gt = L._last_per_stamp(d['gt'])
        tend = S['RAW']['t'][-1]
        tt = gt[(gt[:, 0] >= ob[0, 0]) & (gt[:, 0] <= tend)]
        O = L._interp(ob, tt[:, 0], (1, 2, 3)); G = (tt[:, 1], tt[:, 2], tt[:, 3])
        A = L.compose(tuple(x[0] for x in G), L.inverse(tuple(e[0] for e in O))); Oa = L.compose(A, O)
        dr = re.search(r'scale error ([-+\d.]+) %, steering bias ([-+\d.]+) deg',
                       open(os.path.join(root, f's{seed}_suv', 'launch.log')).read())
        print(f'{seed:4d} | {S["RAW"]["ex"][-1]:+.4f} {S["ORACLE-B"]["ex"][-1]:+.4f} {S["NO-SUV"]["ex"][-1]:+.4f} | '
              f'{S["RAW"]["ex"][-1] - S["ORACLE-B"]["ex"][-1]:+.4f} | {S["RAW"]["ey"][-1]:+.4f} {S["ORACLE-B"]["ey"][-1]:+.4f} '
              f'{S["NO-SUV"]["ey"][-1]:+.4f} | {Oa[0][-1] - G[0][-1]:+.4f} | {dr.group(1)}, {dr.group(2)}')
    print('\nRAW - ORACLE-B along-track correction gap (C_x RAW - C_x ORACLE-B) at the first and last scan with SUV '
          'returns and at the end; share of the final gap built while the SUV was in the scans')
    for seed in [int(s) for s in sys.argv[3:]]:
        S = load(seed)
        ext = np.load(os.path.join(root, f's{seed}_suv', 'extract', 'scans.npz'))
        vis = ext['stamps'][ext['band'] > 0]
        t1, t2 = vis.min(), vis.max()
        gap = lambda t: (np.interp(t, S['RAW']['t'], S['RAW']['C'][0]) - np.interp(t, S['ORACLE-B']['t'], S['ORACLE-B']['C'][0]))
        g1, g2, g3 = gap(t1), gap(t2), gap(S['RAW']['t'][-1])
        print(f'{seed:4d} | SUV in scans {t1:5.1f}..{t2:5.1f} s | gap {g1:+.3f} -> {g2:+.3f} -> end {g3:+.3f} m | built while '
              f'visible {100 * (g2 - g1) / g3 if g3 else float("nan"):.0f}%')
    sys.exit(0)

seed = int(sys.argv[2])
S = load(seed)
ext = np.load(os.path.join(root, f's{seed}_suv', 'extract', 'scans.npz'))
raw_d = L.load(os.path.join(root, f's{seed}_suv', 'replay_raw_mu1', 'replay.npz'))
gs = dict(S['RAW']['o']['ghost']['series'])
print(f'seed {seed}: SLAM RMS RAW {S["RAW"]["o"]["slam"]["rms"]:.4f}, ORACLE-B {S["ORACLE-B"]["o"]["slam"]["rms"]:.4f}, '
      f'NO-SUV {S["NO-SUV"]["o"]["slam"]["rms"]:.4f}; ego stops at {S["RAW"]["o"]["t_stop"]:.2f} s')
print('per 1 s: t | error along-track x / cross-track y / heading deg for RAW ; ORACLE-B ; NO-SUV | correction C x,y,yaw RAW ; '
      'ORACLE-B | SUV returns in scans (1 s) | RAW ghost cells')
t0 = S['RAW']['t'][0]
for k in np.arange(math.ceil(t0), S['RAW']['t'][-1], 1.0):
    row = f'{k:5.1f} |'
    for c in COND:
        s = S[c]; i = np.searchsorted(s['t'], k)
        if i >= len(s['t']):
            i = len(s['t']) - 1
        row += f' {s["ex"][i]:+.3f} {s["ey"][i]:+.3f} {s["eh"][i]:+.2f} ;'
    row += ' |'
    for c in ('RAW', 'ORACLE-B'):
        s = S[c]; i = min(np.searchsorted(s['t'], k), len(s['t']) - 1)
        row += f' {s["C"][0][i]:+.3f} {s["C"][1][i]:+.3f} {math.degrees(s["C"][2][i]):+.2f} ;'
    nb = int(ext['band'][(ext['stamps'] >= k - 1) & (ext['stamps'] < k)].sum())
    gk = [v for tm, v in gs.items() if k - 1 <= tm < k]
    row += f' | {nb:4d} | {gk[0] if gk else "-"}'
    print(row)
diff = S['RAW']['ex'] - np.interp(S['RAW']['t'], S['ORACLE-B']['t'], S['ORACLE-B']['ex'])
j = np.argmax(np.abs(diff) > 0.02) if np.any(np.abs(diff) > 0.02) else None
print(f'RAW - ORACLE-B along-track difference: first |.| > 0.02 m at '
      f'{S["RAW"]["t"][j]:.2f} s' if j is not None else 'never > 0.02 m', f'; at the end {diff[-1]:+.4f} m; max |.| {np.abs(diff).max():.4f} m')

# SUV returns in processed scans vs SLAM Toolbox's matching buffer (RAW). Karto matches each new scan against the
# running buffer of recent processed scans (scan_buffer_size default 10), not against the published map. Using the
# TRUE world positions (the geometry the matcher sees, up to its own pose error): for each processed scan, the
# distance of its SUV returns to the nearest return of the previous 10 processed scans, split by whether that
# nearest return was an SUV return or a static one; and the SUV's true along-track displacement since the previous
# processed scan (the shift that would line its returns up with the buffer's SUV returns).
pose_t = np.unique(np.round(np.load(os.path.join(root, f's{seed}_suv', 'replay_raw_mu1', 'replay.npz'))['pose'], 6))
LX, LY, LW = ext['laser']
idx = [int(np.argmin(np.abs(ext['stamps'] - t))) for t in pose_t]
idx = [i for i, t in zip(idx, pose_t) if abs(ext['stamps'][i] - t) < 1e-3]


def world(i):
    r = ext['ranges'][i]
    ang = ext['angle_min'][i] + ext['angle_inc'][i] * np.arange(len(r))
    ex_, ey_, ew_ = ext['ego'][i]
    ok = np.isfinite(r) & (r >= ext['range_min'][i]) & (r <= ext['range_max'][i])
    wx = ex_ + LX * np.cos(ew_) - LY * np.sin(ew_) + r * np.cos(ew_ + LW + ang)
    wy = ey_ + LX * np.sin(ew_) + LY * np.cos(ew_) + r * np.sin(ew_ + LW + ang)
    suv = ok & (wy >= 0.5) & (wy <= 1.1) & (wx > -9.8) & (wx < 9.8)
    return wx[ok], wy[ok], suv[ok]


print('\nRAW, processed scans with SUV returns vs the previous 10 processed scans (true positions): t | SUV returns | '
      'nearest buffer return is SUV / static | median distance to nearest buffer SUV return m | to nearest static m | '
      'SUV along-track motion since previous processed scan m')
tot = dict(n=0, suv=0, static=0, dsuv=[], dstat=[])
for k, i in enumerate(idx):
    wx, wy, suv = world(i)
    if not suv.any() or k == 0:
        continue
    bx, by, bs = [], [], []
    for j in idx[max(0, k - 10):k]:
        a_, b_, c_ = world(j); bx.append(a_); by.append(b_); bs.append(c_)
    bx, by, bs = np.concatenate(bx), np.concatenate(by), np.concatenate(bs)
    sx, sy = wx[suv], wy[suv]
    d = np.hypot(sx[:, None] - bx[None, :], sy[:, None] - by[None, :])
    nn = d.argmin(axis=1)
    near_suv = bs[nn]
    ds = d[:, bs].min(axis=1) if bs.any() else np.full(len(sx), np.inf)
    dst = d[:, ~bs].min(axis=1)
    dm = ext['suv'][i, 0] - ext['suv'][idx[k - 1], 0]
    tot['n'] += len(sx); tot['suv'] += int(near_suv.sum()); tot['static'] += int((~near_suv).sum())
    tot['dsuv'] += list(ds); tot['dstat'] += list(dst)
    print(f'{ext["stamps"][i]:6.2f} | {len(sx):3d} | {int(near_suv.sum()):3d} / {int((~near_suv).sum()):3d} | {np.median(ds):.3f} | '
          f'{np.median(dst):.3f} | {dm:+.3f}')
print(f'total SUV returns in processed scans {tot["n"]}: nearest buffer return is an SUV return {tot["suv"]}, a static '
      f'return {tot["static"]}; median distance to nearest buffer SUV return {np.median(tot["dsuv"]):.3f} m, to nearest '
      f'static return {np.median(tot["dstat"]):.3f} m')
