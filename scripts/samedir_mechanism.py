#!/usr/bin/env python3
"""Mechanism of the same-direction pilot's lag (replay-only, the method of seed_investigate.py / paired n = 20 doc 1.2).
ROS 2 Humble system Python. Per seed, RAW replay of the SUV drive:
  buffer test : SLAM Toolbox matches each new scan against the running buffer of its previous processed scans
                (scan_buffer_size default 10). For every processed scan (/pose stamp = scan stamp) with SUV returns, every
                SUV return (ORACLE-B truth, extract/masks.npz: footprint + 0.15 m from the true pose; here the SUV is in
                the ego's lane, so the SUV-lane band of seed_investigate.py does not apply) is placed at its TRUE world
                position and its nearest return among the previous 10 processed scans is found: an earlier SUV return or a
                static one; distances to the nearest of each. Returns up to the scan's range_max (12 m), as in
                seed_investigate.py (SLAM itself uses max_laser_range 10 m).
  motion      : between consecutive processed scans, the SUV's and the ego's true along-track (x) displacement and their
                difference (SUV relative to the ego). A matcher that lines the SUV returns up with the buffer's SUV
                returns shifts the new pose by minus the SUV's world displacement.
  gap build   : C_x(RAW) - C_x(ORACLE-B) (slam_map -> odom x, what scan matching added to the EKF) and the along-track error
                difference RAW - ORACLE-B, at the phase boundaries: first SLAM pose, SUV brake (true x >= 7.619), ego brake
                (true x >= 6.175), SUV stop, ego stop, end of the scoring window.
Usage: samedir_mechanism.py <root> <seed> [<seed> ...]
"""
import os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root = sys.argv[1]
seeds = [int(s) for s in sys.argv[2:]]
SUV_BRAKE_X, EGO_BRAKE_X = -6.556 + 14.175, 6.175


def series(d):
    """per true-pose sample in the score window: t, along-track error ex (world x), correction C"""
    o = L.score(d)
    gt = L._last_per_stamp(d['gt']); sl = L._last_per_stamp(d['slam']); ob = L._last_per_stamp(d['odom_bl'])
    t = gt[:, 0]
    g = gt[(t >= sl[0, 0]) & (t <= o['t_stop'] + 5.0)]; tt = g[:, 0]
    C = L._interp(sl, tt, (1, 2, 3))
    Ea = L.compose(o['A'], L.compose(C, L._interp(ob, tt, (1, 2, 3))))
    return dict(t=tt, ex=Ea[0] - g[:, 1], C=C, o=o)


ALL = dict(n=0, suv=0, static=0, dsuv=[], dstat=[], share=[], dsx=[], dex=[], drel=[])
for seed in seeds:
    rp = lambda c: os.path.join(root, f's{seed}_suv', f'replay_{c}_mu1', 'replay.npz')
    R, B = series(L.load(rp('raw'))), series(L.load(rp('oracle_b')))
    ext = np.load(os.path.join(root, f's{seed}_suv', 'extract', 'scans.npz'))
    truth = np.load(os.path.join(root, f's{seed}_suv', 'extract', 'masks.npz'))['oracle_b']
    LX, LY, LW = ext['laser']
    pose_t = np.unique(np.round(np.load(rp('raw'))['pose'], 6))
    idx = [int(np.argmin(np.abs(ext['stamps'] - t))) for t in pose_t]
    idx = [i for i, t in zip(idx, pose_t) if abs(ext['stamps'][i] - t) < 1e-3]

    def world(i):
        r = ext['ranges'][i]
        ang = ext['angle_min'][i] + ext['angle_inc'][i] * np.arange(len(r))
        ex_, ey_, ew_ = ext['ego'][i]
        ok = np.isfinite(r) & (r >= ext['range_min'][i]) & (r <= ext['range_max'][i])
        wx = ex_ + LX * np.cos(ew_) - LY * np.sin(ew_) + r * np.cos(ew_ + LW + ang)
        wy = ey_ + LX * np.sin(ew_) + LY * np.cos(ew_) + r * np.sin(ew_ + LW + ang)
        return wx[ok], wy[ok], truth[i][ok]

    S = dict(n=0, suv=0, static=0, dsuv=[], dstat=[], share=[], dsx=[], dex=[], drel=[], scans=0)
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
        near_suv = bs[d.argmin(axis=1)]
        S['scans'] += 1; S['n'] += len(sx); S['suv'] += int(near_suv.sum()); S['static'] += int((~near_suv).sum())
        S['dsuv'] += list(d[:, bs].min(axis=1)) if bs.any() else []
        S['dstat'] += list(d[:, ~bs].min(axis=1))
        S['share'].append(suv.sum() / len(suv))
        p = idx[k - 1]
        dsx = ext['suv'][i, 0] - ext['suv'][p, 0]; dex = ext['ego'][i, 0] - ext['ego'][p, 0]
        S['dsx'].append(dsx); S['dex'].append(dex); S['drel'].append(dsx - dex)
    for k in ALL:
        ALL[k] += S[k] if isinstance(S[k], (int, list)) else []
    print(f'seed {seed}: processed scans {len(idx)}, with SUV returns {S["scans"]}; SUV returns {S["n"]}, median share of the '
          f'scan\'s returns {100 * np.median(S["share"]):.1f} %')
    print(f'  nearest buffer return: earlier SUV return {S["suv"]}, static {S["static"]}; median distance to the nearest buffer '
          f'SUV return {np.median(S["dsuv"]):.3f} m, to the nearest static return {np.median(S["dstat"]):.3f} m')
    print(f'  between processed scans (median): SUV moves {np.median(S["dsx"]):+.3f} m, ego {np.median(S["dex"]):+.3f} m, '
          f'SUV relative to the ego {np.median(S["drel"]):+.3f} m (5-95 %: {np.percentile(S["drel"], 5):+.3f} .. '
          f'{np.percentile(S["drel"], 95):+.3f})')
    et, st = ext['ego_track'], ext['suv_track']
    tb_s = st[np.argmax(st[:, 1] >= SUV_BRAKE_X), 0]; tb_e = et[np.argmax(et[:, 1] >= EGO_BRAKE_X), 0]
    v = np.abs(np.diff(st[:, 1]) / np.maximum(np.diff(st[:, 0]), 1e-6)); mv = np.nonzero(v >= 1e-3)[0]
    ts_s = st[mv[-1] + 1, 0]; ts_e = R['o']['t_stop']
    marks = [('first SLAM pose', R['t'][0]), ('SUV brakes', tb_s), ('ego brakes', tb_e), ('SUV stopped', ts_s),
             ('ego stopped', ts_e), ('window end', R['t'][-1])]
    cg = lambda t: np.interp(t, R['t'], R['C'][0]) - np.interp(t, B['t'], B['C'][0])
    eg = lambda t: np.interp(t, R['t'], R['ex']) - np.interp(t, B['t'], B['ex'])
    fin = eg(R['t'][-1])
    print('  RAW - ORACLE-B: ' + ' | '.join(f'{nm} {t:.1f} s: C_x {cg(t):+.3f}, along-track {eg(t):+.3f}' for nm, t in marks))
    prev = R['t'][0]
    parts = []
    for nm, t in marks[1:]:
        parts.append(f'to {nm}: {100 * (eg(t) - eg(prev)) / fin:.0f} %')
        prev = t
    print(f'  share of the final along-track gap ({fin:+.3f} m) built per phase: ' + ', '.join(parts))
    tt = np.arange(np.ceil(R['t'][0]), R['t'][-1], 5.0)
    print('  along-track gap every 5 s: ' + ' '.join(f'{t:.0f}:{eg(t):+.3f}' for t in tt))
print(f'\nALL seeds: SUV returns in processed scans {ALL["n"]}: nearest buffer return an earlier SUV return {ALL["suv"]} '
      f'({100 * ALL["suv"] / ALL["n"]:.1f} %), static {ALL["static"]}; median distance to the nearest buffer SUV return '
      f'{np.median(ALL["dsuv"]):.3f} m, to the nearest static {np.median(ALL["dstat"]):.3f} m; median SUV share of a scan '
      f'{100 * np.median(ALL["share"]):.1f} %; SUV world motion between processed scans {np.median(ALL["dsx"]):+.3f} m, '
      f'relative to the ego {np.median(ALL["drel"]):+.3f} m')
