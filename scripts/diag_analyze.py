#!/usr/bin/env python3
"""Tables of the diagnosis report (docs/thesis_diagnosis_2026-11-11.md, parts C, D, E). ROS 2 Humble system Python (loc_score.py).
Statistics as the speed / lead-car reports: paired by seed, A - B rounded to 1e-6; mean [95 % t-CI]; median; seeds higher / lower;
paired t and exact two-sided Wilcoxon signed-rank (zero differences dropped). Recovery kept = (RAW - X) / (RAW - ORACLE-B) of the
means, 95 % range = 2.5 / 97.5 percentiles over 10000 bootstrap resamples of the seeds (rng 0).
Parts:
  c1 : descriptive, no replays. Every SLAM-processed scan (/pose stamps of the RAW replay), returns within SLAM's 10 m range placed
       in the world with the true pose: end walls (|x| >= 9.95), +-x faces of the parked boxes (within 0.05 m of x = cx +- 0.3,
       |y - cy| <= 0.15) and the SUV (ORACLE-B truth); SUV share = SUV / (SUV + end walls + box x-faces) per scan; phases cruise
       (before the first driver's stop trigger), closing (until both cars are at rest), parked. Lead car vs REF head-on, seeds 1-20.
  c2 : harm (RAW - NO-SUV) with the synthetic posts (replay_posts_mu1) vs without (replay_raw_mu1), lead car and REF
  c3 : harm with the along-track features removed (replay_noaxial_mu1) vs without, lead car
  d  : S1, S2: RAW, YOLO-2x120, YOLO+gap (replay_yolo_gap_mu1), ORACLE-B; recovery kept; YOLO+gap - ORACLE-B; masked shares;
       SLAM-processed scans with SUV returns in the side gap per setting (S1-S4, REF)
  e  : S4 with SLAM processing every 2nd scan (replay_raw_diagE1_mu1) and S2 every 4th scan (replay_raw_diagE2_mu1) vs the
       thesis configuration (replay_raw_mu1): SUV displacement between processed scans, processed scans with the SUV in range,
       harm (RMS) and along-track push (final along-track error RAW - NO-SUV)
Usage: diag_analyze.py <c1|c2|c3|d|e>
"""
import csv, math, os, sys
import numpy as np
from scipy import stats

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

part = sys.argv[1]
T = os.path.expanduser('~/thesis_data')
SEEDS = list(range(1, 21))
SET = {'LEAD': (f'{T}/leadcar/run', f'{T}/leadcar/run'), 'REF': (f'{T}/cam2x120/run', f'{T}/cam2x120/run'),
       'S1': (f'{T}/speed/run/S1', f'{T}/speed/run/nosuv_e08'), 'S2': (f'{T}/speed/run/S2', f'{T}/speed/run/nosuv_e08'),
       'S3': (f'{T}/speed/run/S3', f'{T}/speed/run/nosuv_e03'), 'S4': (f'{T}/speed/run/S4', f'{T}/speed/run/nosuv_e03')}
LANE = {'LEAD': '-1.1 -0.5'}
cache = {}


def sc(path):
    if path not in cache:
        o = L.score(L.load(path))
        cache[path] = (o['slam']['rms'], o['slam']['atfinal'], o['slam']['final'], o['poses'])
    return cache[path]


def col(st, mode, rep, k):
    base = SET[st][0] if mode == 'suv' else SET[st][1]
    return np.round(np.array([sc(f'{base}/s{s}_{mode}/{rep}/replay.npz')[k] for s in SEEDS]), 6)


def paired(a, b):
    d = np.round(a - b, 6); n = len(d); m = int(np.count_nonzero(d))
    h = stats.t.ppf(0.975, n - 1) * d.std(ddof=1) / math.sqrt(n) if n > 1 else float('nan')
    tp = stats.ttest_rel(a, b).pvalue if m >= 2 else float('nan')
    wp = stats.wilcoxon(d[d != 0], mode='exact').pvalue if m >= 2 else float('nan')
    return dict(mean=d.mean(), lo=d.mean() - h, hi=d.mean() + h, med=float(np.median(d)), hi_n=int((d > 0).sum()), lo_n=int((d < 0).sum()), tp=tp, wp=wp)


def fmt(r, dp=4):
    pv = lambda p: 'n/a' if math.isnan(p) else (f'{p:.2e}' if p < 1e-3 else f'{p:.4f}')
    return f"{r['mean']:+.{dp}f} [{r['lo']:+.{dp}f}, {r['hi']:+.{dp}f}] | median {r['med']:+.{dp}f} | {r['hi_n']} / {r['lo_n']} | t p {pv(r['tp'])} | W p {pv(r['wp'])}"


def recovery(r_, x_, o_):
    idx = np.random.default_rng(0).integers(0, len(r_), (10000, len(r_)))
    db = r_[idx].mean(1) - o_[idx].mean(1); ok = db > 0
    bs = (r_[idx].mean(1) - x_[idx].mean(1))[ok] / db[ok]
    return (r_.mean() - x_.mean()) / (r_.mean() - o_.mean()), np.percentile(bs, 2.5), np.percentile(bs, 97.5), int((~ok).sum())


HEAD = '| comparison | metric | mean diff [95 % CI] | median | A higher / lower | t p | Wilcoxon p |\n|---|---|---|---|---|---|---|'
row = lambda name, met, r, dp=4: '| ' + name + ' | ' + met + ' | ' + ' | '.join(x.strip() for x in fmt(r, dp).split('|')) + ' |'

if part == 'c1':
    print('| scenario | phase | processed scans | median returns: end walls | box x-faces | SUV | median SUV share | mean SUV share | scans with SUV share > 0.5 |\n|---|---|---|---|---|---|---|---|---|')
    for st, (ego_stop, suv_stop_world, suv_dir) in (('LEAD', (6.175, 7.619, 1)), ('REF', (7.62, -7.62, -1))):
        acc = {p: [] for p in ('cruise', 'closing', 'parked', 'all')}
        for s in SEEDS:
            d = f'{SET[st][0]}/s{s}_suv'
            z = np.load(f'{d}/extract/scans.npz'); tr = np.load(f'{d}/extract/masks.npz')['oracle_b']
            et, su = z['ego_track'], z['suv_track']
            t_eb = et[np.argmax(et[:, 1] >= ego_stop), 0]
            t_sb = su[np.argmax(su[:, 1] * suv_dir >= suv_stop_world * suv_dir), 0]
            stop_t = []
            for tk in (et, su):
                v = np.abs(np.diff(tk[:, 1]) / np.maximum(np.diff(tk[:, 0]), 1e-6)); mv = np.nonzero(v >= 1e-3)[0]
                stop_t.append(tk[mv[-1] + 1, 0] if len(mv) else tk[0, 0])
            t1, t2 = min(t_eb, t_sb), max(stop_t)
            pose = set(np.round(np.load(f'{d}/replay_raw_mu1/replay.npz')['pose'], 6).tolist())
            LX, LY, LW = z['laser']
            for i, t in enumerate(z['stamps']):
                if round(float(t), 6) not in pose:
                    continue
                r = z['ranges'][i]; ang = z['angle_min'][i] + z['angle_inc'][i] * np.arange(len(r))
                ex, ey, ew = z['ego'][i]
                ok = np.isfinite(r) & (r <= 10.0)
                wx = ex + LX * np.cos(ew) - LY * np.sin(ew) + r * np.cos(ew + LW + ang)
                wy = ey + LX * np.sin(ew) + LY * np.cos(ew) + r * np.sin(ew + LW + ang)
                end = ok & (np.abs(wx) >= 9.95)
                box = np.zeros(len(r), bool)
                for cx, cy in [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]:
                    for fx in (cx - 0.3, cx + 0.3):
                        box |= ok & (np.abs(wx - fx) <= 0.05) & (np.abs(wy - cy) <= 0.15)
                suv = ok & tr[i][:len(r)]
                n_e, n_b, n_s = int((end & ~suv).sum()), int((box & ~suv).sum()), int(suv.sum())
                tot = n_e + n_b + n_s
                share = n_s / tot if tot else float('nan')
                ph = 'cruise' if t < t1 else ('closing' if t < t2 else 'parked')
                for p in (ph, 'all'):
                    acc[p].append((n_e, n_b, n_s, share))
        for p in ('cruise', 'closing', 'parked', 'all'):
            a = np.array(acc[p], dtype=float)
            if not len(a):
                continue
            sh = a[:, 3][np.isfinite(a[:, 3])]
            print(f'| {st} | {p} | {len(a)} | {np.median(a[:, 0]):.0f} | {np.median(a[:, 1]):.0f} | {np.median(a[:, 2]):.0f} | '
                  f'{np.median(sh):.2f} | {np.mean(sh):.2f} | {int((sh > 0.5).sum())} ({100 * (sh > 0.5).mean():.0f} %) |')
elif part in ('c2', 'c3'):
    var = 'replay_posts_mu1' if part == 'c2' else 'replay_noaxial_mu1'
    sts = ('LEAD', 'REF') if part == 'c2' else ('LEAD',)
    print(HEAD)
    summ = []
    for st in sts:
        os.environ['GHOST_LANE'] = LANE.get(st, '0.5 1.1')
        for k, met in ((0, 'SLAM RMS m'), (1, 'along-track final m')):
            h0 = col(st, 'suv', 'replay_raw_mu1', k) - col(st, 'nosuv', 'replay_raw_mu1', k)
            h1 = col(st, 'suv', var, k) - col(st, 'nosuv', var, k)
            print(row(f'{st}: RAW - NO-SUV, without', met, paired(col(st, 'suv', 'replay_raw_mu1', k), col(st, 'nosuv', 'replay_raw_mu1', k))))
            print(row(f'{st}: RAW - NO-SUV, {var[7:-4]}', met, paired(col(st, 'suv', var, k), col(st, 'nosuv', var, k))))
            print(row(f'{st}: harm {var[7:-4]} - harm without', met, paired(h1, np.round(h0, 6) * 0 + h0)))
            if k == 0:
                summ.append(f'{st}: mean RMS RAW / NO-SUV without {col(st, "suv", "replay_raw_mu1", 0).mean():.4f} / {col(st, "nosuv", "replay_raw_mu1", 0).mean():.4f}; '
                            f'{var[7:-4]} {col(st, "suv", var, 0).mean():.4f} / {col(st, "nosuv", var, 0).mean():.4f}; harm {h0.mean():+.4f} -> {h1.mean():+.4f} '
                            f'({100 * (h1.mean() / h0.mean() - 1):+.0f} %)')
    print('\n' + '\n'.join(summ))
elif part == 'd':
    print(HEAD)
    for st in ('S1', 'S2'):
        r_, y_, g_, o_ = (col(st, 'suv', f'replay_{c}_mu1', 0) for c in ('raw', 'yolo_2x120', 'yolo_gap', 'oracle_b'))
        print(row(f'{st}: YOLO+gap - ORACLE-B', 'SLAM RMS m', paired(g_, o_)))
        print(row(f'{st}: YOLO - ORACLE-B', 'SLAM RMS m', paired(y_, o_)))
        print(row(f'{st}: YOLO+gap - YOLO', 'SLAM RMS m', paired(g_, y_)))
    print('\n| setting | mean RMS RAW | YOLO-2x120 | YOLO+gap | ORACLE-B | recovery kept YOLO [95 %] | recovery kept YOLO+gap [95 %] |\n|---|---|---|---|---|---|---|')
    for st in ('S1', 'S2'):
        r_, y_, g_, o_ = (col(st, 'suv', f'replay_{c}_mu1', 0) for c in ('raw', 'yolo_2x120', 'yolo_gap', 'oracle_b'))
        a, b = recovery(r_, y_, o_), recovery(r_, g_, o_)
        print(f'| {st} | {r_.mean():.4f} | {y_.mean():.4f} | {g_.mean():.4f} | {o_.mean():.4f} | {a[0]:.3f} [{a[1]:.3f}, {a[2]:.3f}] | {b[0]:.3f} [{b[1]:.3f}, {b[2]:.3f}] |')
    print('\n| setting | SUV returns | masked YOLO % | masked YOLO+gap % | SUV returns in the side gap | SLAM-processed scans with SUV returns | of them with side-gap SUV returns |\n|---|---|---|---|---|---|---|')
    for st in ('S1', 'S2', 'S3', 'S4', 'REF'):
        n_t = n_y = n_g = n_gap = n_ps = n_pg = 0
        for s in SEEDS:
            d = f'{SET[st][0]}/s{s}_suv'
            z = np.load(f'{d}/extract/scans.npz'); tr = np.load(f'{d}/extract/masks.npz')['oracle_b']
            yo = np.load(f'{d}/extract/masks_yolo_2x120.npz')['yolo_2x120']
            R = z['ranges']; LX, LY, LW = z['laser']
            ang = z['angle_min'][:, None] + z['angle_inc'][:, None] * np.arange(R.shape[1])[None, :]
            rr = np.where(np.isfinite(R), R, 0.0)
            bx, by = LX + rr * np.cos(LW + ang), LY + rr * np.sin(LW + ang)
            inview = np.zeros(R.shape, bool)
            for mx, my, myaw in ((0.37, 0.0, 0.0), (-0.02, 0.0, math.pi)):
                xc = (bx - mx) * math.cos(myaw) + (by - my) * math.sin(myaw); yc = -(bx - mx) * math.sin(myaw) + (by - my) * math.cos(myaw)
                inview |= (xc > 0) & (np.abs(np.degrees(np.arctan2(yc, xc))) <= 60.0)
            gap = tr & ~inview
            n_t += int(tr.sum()); n_y += int((yo & tr).sum()); n_g += int(((yo | gap) & tr).sum()); n_gap += int(gap.sum())
            pose = set(np.round(np.load(f'{d}/replay_raw_mu1/replay.npz')['pose'], 6).tolist())
            proc = np.array([round(float(t), 6) in pose for t in z['stamps']])
            n_ps += int((proc & tr.any(1)).sum()); n_pg += int((proc & gap.any(1)).sum())
        print(f'| {st} | {n_t} | {100 * n_y / n_t:.2f} | {100 * n_g / n_t:.2f} | {n_gap} ({100 * n_gap / n_t:.1f} %) | {n_ps} | {n_pg} ({100 * n_pg / max(n_ps, 1):.1f} %) |')
elif part == 'e':
    print('| variant | SLAM processing | SUV displacement between processed scans, median [IQR] m | ego displacement median m | processed scans with SUV in range (mean per drive) |\n|---|---|---|---|---|')
    for st, rep, lab in (('S4', 'replay_raw_mu1', 'S4 thesis config'), ('S4', 'replay_raw_diagE1_mu1', 'S4 E1: every 2nd scan'),
                         ('S2', 'replay_raw_mu1', 'S2 thesis config'), ('S2', 'replay_raw_diagE2_mu1', 'S2 E2: every 4th scan')):
        ds, de, nin = [], [], []
        for s in SEEDS:
            d = f'{SET[st][0]}/s{s}_suv'
            z = np.load(f'{d}/extract/scans.npz'); et, su = z['ego_track'], z['suv_track']
            p = np.unique(np.round(np.load(f'{d}/{rep}/replay.npz')['pose'], 6))
            ex = np.interp(p, et[:, 0], et[:, 1]); ey = np.interp(p, et[:, 0], et[:, 2]); sx = np.interp(p, su[:, 0], su[:, 1]); sy = np.interp(p, su[:, 0], su[:, 2])
            inr = np.hypot(sx - ex, sy - ey) <= 12.0
            dsx, dex = np.abs(np.diff(sx)), np.abs(np.diff(ex))
            sel = (dsx > 1e-3) & (dex > 1e-3) & inr[1:] & inr[:-1]
            ds += list(dsx[sel]); de += list(dex[sel]); nin.append(int(inr.sum()))
        print(f'| {lab} | {rep} | {np.median(ds):.3f} [{np.percentile(ds, 25):.3f}, {np.percentile(ds, 75):.3f}] | {np.median(de):.3f} | {np.mean(nin):.1f} |')
    print('\n' + HEAD)
    for st, rep in (('S4', 'replay_raw_mu1'), ('S4', 'replay_raw_diagE1_mu1'), ('S2', 'replay_raw_mu1'), ('S2', 'replay_raw_diagE2_mu1')):
        for k, met in ((0, 'SLAM RMS m'), (1, 'along-track final m')):
            print(row(f'{st} {rep[7:-4]}: RAW - NO-SUV', met, paired(col(st, 'suv', rep, k), col(st, 'nosuv', rep, k))))
    for st, rep in (('S4', 'replay_raw_diagE1_mu1'), ('S2', 'replay_raw_diagE2_mu1')):
        for k, met in ((0, 'SLAM RMS m'), (1, 'along-track final m')):
            h0 = col(st, 'suv', 'replay_raw_mu1', k) - col(st, 'nosuv', 'replay_raw_mu1', k)
            h1 = col(st, 'suv', rep, k) - col(st, 'nosuv', rep, k)
            print(row(f'{st}: harm {rep[7:-4]} - harm thesis config', met, paired(h1, h0)))
