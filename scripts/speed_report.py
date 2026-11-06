#!/usr/bin/env python3
"""Builds docs/thesis_speed_scenarios_report_2026-11-02.md from the analysis CSVs (speed_analyze.py, speed_detector_eval.py):
sections 3-8 are generated here, sections 1, 2, 9, 10 come from hand-written fragments in <notes_dir> (setup.md, runlog.md,
findings.md, paths.md). Every number in the generated sections is computed from the CSVs.
Statistics: paired by seed, values rounded to 1e-6, differences A - B for "A vs B"; 95 % CI = mean +- t(0.975, n-1) sem; paired t;
exact two-sided Wilcoxon signed-rank (zero differences dropped; minimum achievable p 2 / 2^m with m nonzero pairs).
Share of ORACLE-B's recovery kept: (RAW - YOLO) / (RAW - ORACLE-B) from the means; 95 % range = 2.5 / 97.5 percentiles of the
ratio over 10000 bootstrap resamples of the seeds (numpy rng 0), resamples with RAW - ORACLE-B <= 0 dropped and counted.
Usage: speed_report.py <analysis_dir> <notes_dir> <report.md> <plots_dir>
"""
import collections, csv, math, os, sys
import numpy as np
from scipy import stats
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

an, notes, rep, plots = sys.argv[1:5]
os.makedirs(plots, exist_ok=True)
SC = ['S1', 'S2', 'S3', 'S4']
ALL = SC + ['REF']
COND = ['RAW', 'YOLO-2x120', 'ORACLE-B', 'NO-SUV']
SPEED = {'S1': (0.8, 0.3), 'S2': (0.8, 0.8), 'S3': (0.3, 0.3), 'S4': (0.3, 0.8), 'REF': (0.5, 0.5)}
LAB = {s: f'{s} ({a}, {b})' for s, (a, b) in SPEED.items()}
LAB['REF'] = 'REF (0.5, 0.5)'
rd = lambda f: list(csv.DictReader(open(os.path.join(an, f))))
num = lambda v: float('nan') if v in ('', 'None', None) else float(v)
PR = rd('per_run.csv'); PD = rd('per_drive.csv'); MK = rd('masks.csv'); FR = rd('detector_frames.csv'); WR = rd('detector_wrong.csv')
seeds = sorted({int(r['seed']) for r in PR})
V = {(r['setting'], int(r['seed']), r['cond']): r for r in PR}
D = {(r['setting'], int(r['seed'])): r for r in PD if r['mode'] == 'suv'}
M = {(r['setting'], int(r['seed'])): r for r in MK}


def col(st, c, m):
    if m == 'ahfinal':
        return np.round(np.abs([num(V[(st, s, c)]['hfinal']) for s in seeds]), 6)
    return np.round(np.array([num(V[(st, s, c)][m]) for s in seeds]), 6)


def dcol(st, k):
    return np.array([num(D[(st, s)][k]) for s in seeds])


def paired(a, b):
    """statistics of a - b"""
    d = np.round(a - b, 6)
    n = len(d); m = int(np.count_nonzero(d))
    se = d.std(ddof=1) / math.sqrt(n)
    h = stats.t.ppf(0.975, n - 1) * se
    r = dict(d=d, mean=d.mean(), lo=d.mean() - h, hi=d.mean() + h, sd=d.std(ddof=1), lower=int((d < 0).sum()), higher=int((d > 0).sum()), zero=n - m, m=m, tp=float('nan'), wp=float('nan'), minp=2 / 2 ** m if m else float('nan'))
    if m >= 2:
        r['tp'] = stats.ttest_rel(a, b).pvalue
        r['wp'] = stats.wilcoxon(d[d != 0], mode='exact').pvalue
    return r


def recovery(st, m='rms'):
    r_, y_, o_ = col(st, 'RAW', m), col(st, 'YOLO-2x120', m), col(st, 'ORACLE-B', m)
    rng = np.random.default_rng(0)
    idx = rng.integers(0, len(seeds), (10000, len(seeds)))
    db = r_[idx].mean(1) - o_[idx].mean(1); ok = db > 0
    bs = (r_[idx].mean(1) - y_[idx].mean(1))[ok] / db[ok]
    dm = r_.mean() - o_.mean()
    return (r_.mean() - y_.mean()) / dm, np.percentile(bs, 2.5), np.percentile(bs, 97.5), int((~ok).sum())


def fp(x, dp=4):
    return 'n/a' if isinstance(x, float) and math.isnan(x) else f'{x:.{dp}f}'


def pv(p):
    return 'n/a' if math.isnan(p) else (f'{p:.2e}' if p < 1e-3 else f'{p:.4f}')


def table(head, rows):
    o = ['| ' + ' | '.join(head) + ' |', '|' + '|'.join(['---'] * len(head)) + '|']
    o += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(o) + '\n'


out = []
w = out.append
# ---------- section 3
w('## 3. Per-seed tables\n')
w(f'One {len(seeds)}-row table per condition within each scenario, then the YOLO table. Heading = signed final heading error, deg. Along = signed along-track error at the end of the scoring window, m (+ = SLAM ahead of the truth). Ghost-s = moving phase only. Parked cell-s and parked peak = parked phase, not ghosts. Peak = moving-phase peak. Scans = scans processed by SLAM.\n')
for st in SC:
    w(f'### {LAB[st]}\n')
    for c in COND:
        w(f'**{c}**\n')
        rows = []
        for s in seeds:
            r = V[(st, s, c)]
            rows.append([s, fp(num(r['rms'])), fp(num(r['final'])), fp(num(r['max'])), f"{num(r['hfinal']):+.3f}", f"{num(r['atfinal']):+.4f}", fp(num(r['gs_moving']), 1), r['peak_moving'], fp(num(r['parked_cell_s']), 1), r['parked_peak'], r['poses']])
        w(table(['seed', 'RMS m', 'final m', 'max m', 'heading deg', 'along m', 'ghost-s', 'peak', 'parked cell-s', 'parked peak', 'scans'], rows))
    w('**YOLO-2x120 masks and detector, per seed**\n')
    rows = []
    for s in seeds:
        fs = [f for f in FR if f['scenario'] == st and int(f['seed']) == s]
        pos = [f for f in fs if f['status'] == 'label']; neg = [f for f in fs if f['status'] == 'not_in_view']
        hits = sum(int(f['hit']) for f in pos); nfp = sum(int(f['n_fp']) for f in pos + neg)
        lowc = min((num(f['match_conf']) for f in pos if f['hit'] == '1'), default=float('nan'))
        m = M[(st, s)]
        rows.append([s, fp(num(m['share_pct']), 2), fp(num(m['precision_pct']), 2), m['truth'], m['masked'], m['wrong'], f'{hits}/{len(pos)}', fp(100 * hits / len(pos), 2) if pos else 'n/a', nfp, len(pos) + len(neg), fp(lowc, 3)])
    w(table(['seed', 'SUV points masked %', 'precision %', 'SUV points', 'masked', 'wrong', 'hits', 'hit rate %', 'FP', 'frames', 'lowest correct conf'], rows))

# ---------- section 4
SUM = [('rms', 'SLAM RMS m', 4), ('final', 'final m', 4), ('max', 'max m', 4), ('ahfinal', '|final heading| deg', 3), ('hmax', 'max |heading| deg', 3), ('atfinal', 'along-track final m', 4), ('atmean', 'along-track mean m', 4),
       ('gs_moving', 'ghost-s (moving)', 1), ('peak_moving', 'peak ghost cells (moving)', 1), ('parked_cell_s', 'parked cell-s', 1), ('parked_car_cell_s', 'parked cell-s at the car', 1), ('parked_trail_cell_s', 'parked cell-s elsewhere', 1), ('parked_peak', 'parked peak cells', 1), ('lane_final', 'lane cells in the final map', 1),
       ('poses', 'scans processed', 1), ('ekf_rms', 'EKF RMS m', 4)]
w('## 4. Per-scenario summary tables\n')
w(f'Mean, sd (ddof 1), median, min, max over the {len(seeds)} seeds.\n')
for st in ALL:
    w(f'### {LAB[st]}\n' if st != 'REF' else '### REF (0.5, 0.5): A5 drives (seeds 2 and 7 re-recorded 2026-11-05), scored with this report\'s metrics\n')
    rows = []
    for m, lab, dp in SUM:
        for c in COND:
            v = col(st, c, m)
            rows.append([lab, c, fp(v.mean(), dp), fp(v.std(ddof=1), dp), fp(np.median(v), dp), fp(v.min(), dp), fp(v.max(), dp)])
    w(table(['metric', 'condition', 'mean', 'sd', 'median', 'min', 'max'], rows))
    dr = [('t_suv_stop', 'SUV stop s'), ('in_range_s', 'SUV in LiDAR range s'), ('range_first', 'first in range s'), ('range_last', 'last in range s'), ('rec_end', 'recording end s'), ('clear_ego', 'wall clearance ego m'), ('clear_suv', 'wall clearance SUV m'), ('min_gap', 'min gap ego-SUV m')]
    rows = []
    for k, lab in dr:
        v = dcol(st, k)
        rows.append([lab, fp(np.nanmean(v), 3) if np.isfinite(v).any() else 'n/a', fp(np.nanmin(v), 3) if np.isfinite(v).any() else 'n/a', fp(np.nanmax(v), 3) if np.isfinite(v).any() else 'n/a'])
    v = col(st, 'RAW', 'poses_in_range'); rows.append(['scans processed with the SUV in range (RAW)', fp(v.mean(), 1), fp(v.min(), 0), fp(v.max(), 0)])
    v = dcol(st, 'brake_ego') - dcol(st, 't_pass'); v2 = dcol(st, 'brake_suv') - dcol(st, 't_pass')
    rows.append(['pass complete to first brake s', fp(np.nanmean(np.fmin(v, v2)), 2), fp(np.nanmin(np.fmin(v, v2)), 2), fp(np.nanmax(np.fmin(v, v2)), 2)])
    w(table(['drive fact', 'mean', 'min', 'max'], rows))

# ---------- section 5
PAIRS = [('RAW', 'NO-SUV', 'does the SUV hurt?'), ('YOLO-2x120', 'RAW', 'does masking help?'), ('YOLO-2x120', 'ORACLE-B', 'as good as perfect removal?'), ('ORACLE-B', 'NO-SUV', 'does perfect removal reach no SUV?')]
w('## 5. Paired statistics\n')
w(f'n = {len(seeds)} seeds. "A vs B" = differences A - B; lower = A has less error. Minimum achievable exact Wilcoxon p at 20 nonzero pairs: {2 / 2 ** 20:.2e}. No correction for multiple comparisons (16 main tests below).\n')
w('### SLAM RMS, all scenarios\n')
rows = []
for st in ALL:
    for a, b, q in PAIRS:
        r = paired(col(st, a, 'rms'), col(st, b, 'rms'))
        rows.append([st, f'{a} vs {b}', r['lower'], r['higher'], r['zero'], f"{r['mean']:+.4f}", f"[{r['lo']:+.4f}, {r['hi']:+.4f}]", pv(r['tp']), pv(r['wp']), pv(r['minp'])])
w(table(['setting', 'comparison', 'A lower', 'A higher', 'equal', 'mean diff m', '95 % CI', 't p', 'Wilcoxon p', 'min p'], rows))
w('### Share of ORACLE-B\'s recovery kept by YOLO-2x120 (SLAM RMS)\n')
rows = []
for st in ALL:
    a, l, h, dr_ = recovery(st); g = col(st, 'RAW', 'rms').mean() - col(st, 'ORACLE-B', 'rms').mean()
    rows.append([st, f'{g:+.4f}', f'{a:.3f}', f'[{l:.3f}, {h:.3f}]', dr_])
w(table(['setting', 'RAW - ORACLE-B m', 'share kept', '95 % range', 'resamples dropped'], rows))
w(f"Share = (RAW - YOLO-2x120) / (RAW - ORACLE-B) of the means. A resample is dropped when its RAW - ORACLE-B is <= 0. Where that denominator is close to zero (S4: {col('S4', 'RAW', 'rms').mean() - col('S4', 'ORACLE-B', 'rms').mean():+.4f} m, not separable from 0) the share is unstable and its range is not informative.\n")
w('### Per-seed differences, SLAM RMS (m)\n')
for st in SC:
    w(f'**{LAB[st]}**\n')
    rows = [[s] + [f"{paired(col(st, a, 'rms'), col(st, b, 'rms'))['d'][i]:+.4f}" for a, b, _ in PAIRS] for i, s in enumerate(seeds)]
    w(table(['seed'] + [f'{a} - {b}' for a, b, _ in PAIRS], rows))
w('### Other metrics\n')
rows = []
for st in SC:
    for m, lab, dp in [('final', 'final m', 4), ('max', 'max m', 4), ('ahfinal', '|final heading| deg', 3), ('atfinal', 'along-track final m', 4), ('gs_moving', 'ghost-s (moving)', 1)]:
        for a, b, q in PAIRS:
            r = paired(col(st, a, m), col(st, b, m))
            rows.append([st, lab, f'{a} vs {b}', r['lower'], r['higher'], r['zero'], f"{r['mean']:+.{dp}f}", f"[{r['lo']:+.{dp}f}, {r['hi']:+.{dp}f}]", pv(r['tp']), pv(r['wp'])])
w(table(['setting', 'metric', 'comparison', 'A lower', 'A higher', 'equal', 'mean diff', '95 % CI', 't p', 'Wilcoxon p'], rows))

# ---------- section 6
RB = [(0, 2.5), (2.5, 4), (4, 6), (6, 8), (8, 10), (10, 99)]
w('## 6. Detector results\n')
w('Seed A, threshold 0.458, FP32, every scan-paired frame the masking used. Hit = IoU >= 0.5 with the vertex label. Frames excluded from the label set (too small, sliver, occluded, border partial, marker only) count neither way. Ego 0.8 m/s (S1, S2) is outside the training range.\n')
rows = []; rr = []; wrongs = []
for st in SC:
    fs = [f for f in FR if f['scenario'] == st]
    for cam in ('front', 'rear', 'both'):
        c = [f for f in fs if cam == 'both' or f['cam'] == cam]
        pos = [f for f in c if f['status'] == 'label']; neg = [f for f in c if f['status'] == 'not_in_view']
        h = sum(int(f['hit']) for f in pos); fpn = sum(int(f['n_fp']) for f in neg); fpp = sum(int(f['n_fp']) for f in pos)
        low = min((num(f['match_conf']) for f in pos if f['hit'] == '1'), default=float('nan'))
        exc = [f for f in c if f['status'] not in ('label', 'not_in_view')]
        rows.append([st, cam, f'{h}/{len(pos)}', fp(100 * h / len(pos), 2) if pos else 'n/a', fpn, len(neg), fp(fpn / len(neg), 5) if neg else 'n/a', fpp, fp(low, 3), len(exc), sum(int(f['n_det']) for f in exc)])
        row = [st, cam]
        for a, b in RB:
            p = [f for f in pos if a <= num(f['range_m']) < b]
            row.append(f"{sum(int(f['hit']) for f in p)}/{len(p)}")
        rr.append(row)
    wr = [x for x in WR if x['scenario'] == st]
    wrongs.append([st] + [sum(int(x[k]) for x in wr) for k in ('wrong', 'side_walls', 'end_walls', 'parked_boxes', 'near_suv', 'other')])
w('### Hit rate and false positives by camera\n')
w(table(['setting', 'camera', 'hits', 'hit rate %', 'FP on negatives', 'negative frames', 'FP per negative frame', 'extra FP on positives', 'lowest correct conf', 'excluded frames', 'detections on excluded'], rows))
w('### Hits by range bin (m from camera), hits/labelled\n')
w(table(['setting', 'camera'] + [f'{a}-{b if b < 99 else "..."}' for a, b in RB], rr))
w(f'### Wrong-mask classes: masked returns that are not the SUV, summed over {len(seeds)} seeds\n')
w(table(['setting', 'wrong', 'side walls', 'end walls', 'parked boxes', 'near the SUV', 'other'], wrongs))

# ---------- section 7
w('## 7. Cross-scenario comparison\n')
order = ['S3', 'S1', 'REF', 'S4', 'S2']
def stat(st, a, b, dp=4):
    r = paired(col(st, a, 'rms'), col(st, b, 'rms'))
    return f"{r['mean']:+.{dp}f} [{r['lo']:+.{dp}f}, {r['hi']:+.{dp}f}]"
rows = [['ego speed m/s'] + [SPEED[s][0] for s in order], ['SUV speed m/s'] + [SPEED[s][1] for s in order], ['closing speed m/s'] + [f'{SPEED[s][0] + SPEED[s][1]:.1f}' for s in order]]
for c in COND:
    rows.append([f'SLAM RMS {c} m'] + [fp(col(s, c, 'rms').mean()) for s in order])
rows.append(['harm RAW - NO-SUV m [95 % CI]'] + [stat(s, 'RAW', 'NO-SUV') for s in order])
rows.append(['harm, seeds worse / better'] + [(lambda r: f"{r['higher']} / {r['lower']}")(paired(col(s, 'RAW', 'rms'), col(s, 'NO-SUV', 'rms'))) for s in order])
rows.append(['harm Wilcoxon p'] + [pv(paired(col(s, 'RAW', 'rms'), col(s, 'NO-SUV', 'rms'))['wp']) for s in order])
rows.append(['harm % of NO-SUV'] + [f"{100 * (col(s, 'RAW', 'rms').mean() / col(s, 'NO-SUV', 'rms').mean() - 1):+.0f} %" for s in order])
rows.append(['YOLO - RAW m [95 % CI]'] + [stat(s, 'YOLO-2x120', 'RAW') for s in order])
rows.append(['YOLO - RAW Wilcoxon p'] + [pv(paired(col(s, 'YOLO-2x120', 'rms'), col(s, 'RAW', 'rms'))['wp']) for s in order])
rows.append(['YOLO - ORACLE-B m [95 % CI]'] + [stat(s, 'YOLO-2x120', 'ORACLE-B') for s in order])
rows.append(['YOLO - ORACLE-B Wilcoxon p'] + [pv(paired(col(s, 'YOLO-2x120', 'rms'), col(s, 'ORACLE-B', 'rms'))['wp']) for s in order])
rows.append(['ORACLE-B - NO-SUV m [95 % CI]'] + [stat(s, 'ORACLE-B', 'NO-SUV') for s in order])
rows.append(['recovery kept [95 % range]'] + [(lambda r: f'{r[0]:.3f} [{r[1]:.3f}, {r[2]:.3f}]')(recovery(s)) for s in order])
for c in COND:
    rows.append([f'along-track final {c} m'] + [f"{col(s, c, 'atfinal').mean():+.4f}" for s in order])
for c in COND:
    rows.append([f'ghost-s (moving) {c}'] + [fp(col(s, c, 'gs_moving').mean(), 1) for s in order])
rows.append(['peak ghost cells RAW / YOLO'] + [f"{col(s, 'RAW', 'peak_moving').mean():.1f} / {col(s, 'YOLO-2x120', 'peak_moving').mean():.1f}" for s in order])
rows.append(['parked cell-s RAW / YOLO'] + [f"{col(s, 'RAW', 'parked_cell_s').mean():.1f} / {col(s, 'YOLO-2x120', 'parked_cell_s').mean():.1f}" for s in order])
rows.append(['lane cells in the final map RAW / YOLO'] + [f"{col(s, 'RAW', 'lane_final').mean():.1f} / {col(s, 'YOLO-2x120', 'lane_final').mean():.1f}" for s in order])
rows.append(['SUV points masked % (pooled)'] + [f"{100 * sum(int(M[(s, q)]['correct']) for q in seeds) / sum(int(M[(s, q)]['truth']) for q in seeds):.2f}" for s in order])
rows.append(['masking precision % (pooled)'] + [f"{100 * sum(int(M[(s, q)]['correct']) for q in seeds) / sum(int(M[(s, q)]['masked']) for q in seeds):.2f}" for s in order])
def hr(s):
    if s == 'REF':
        return 'not measured'
    p = [f for f in FR if f['scenario'] == s and f['status'] == 'label']
    return f"{sum(int(f['hit']) for f in p)}/{len(p)}"
rows.append(['YOLO hits/labelled'] + [hr(s) for s in order])
rows.append(['scans processed RAW'] + [fp(col(s, 'RAW', 'poses').mean(), 1) for s in order])
rows.append(['scans processed with SUV in range'] + [fp(col(s, 'RAW', 'poses_in_range').mean(), 1) for s in order])
rows.append(['SUV in LiDAR range s'] + [fp(dcol(s, 'in_range_s').mean(), 1) for s in order])
w(table(['metric'] + [LAB[s] for s in order], rows))
w('### Does the harm depend on ego speed, SUV speed or closing speed?\n')
w('Within the 2 x 2 design S1-S4, per seed (each seed gives one value of each contrast). harm = RAW - NO-SUV, SLAM RMS.\n')
h = {s: np.round(col(s, 'RAW', 'rms') - col(s, 'NO-SUV', 'rms'), 6) for s in ALL}
rg = {s: np.round(col(s, 'YOLO-2x120', 'rms') - col(s, 'ORACLE-B', 'rms'), 6) for s in ALL}
def contrast(name, v):
    r = paired(v, np.zeros(len(v)))
    return [name, f"{r['mean']:+.4f}", f"[{r['lo']:+.4f}, {r['hi']:+.4f}]", f"{r['higher']} / {r['lower']}", pv(r['tp']), pv(r['wp'])]
C = [('ego 0.8 minus ego 0.3: (S1+S2)/2 - (S3+S4)/2', lambda x: (x['S1'] + x['S2']) / 2 - (x['S3'] + x['S4']) / 2),
     ('SUV 0.8 minus SUV 0.3: (S2+S4)/2 - (S1+S3)/2', lambda x: (x['S2'] + x['S4']) / 2 - (x['S1'] + x['S3']) / 2),
     ('interaction: (S2-S1) - (S4-S3)', lambda x: (x['S2'] - x['S1']) - (x['S4'] - x['S3'])),
     ('same closing speed 1.1: S1 - S4', lambda x: x['S1'] - x['S4']),
     ('closing 1.6 minus 0.6: S2 - S3', lambda x: x['S2'] - x['S3'])]
w(table(['contrast on the harm', 'mean m', '95 % CI', 'seeds + / -', 't p', 'Wilcoxon p'], [contrast(n, f(h)) for n, f in C]))
w('Same contrasts on the gap to perfect removal (YOLO-2x120 - ORACLE-B):\n')
w(table(['contrast on YOLO - ORACLE-B', 'mean m', '95 % CI', 'seeds + / -', 't p', 'Wilcoxon p'], [contrast(n, f(rg)) for n, f in C]))
w('Linear fits on the 5 setting means (exploratory: 5 points). Slope 95 % range = bootstrap of the seeds (rng 0, 2000 resamples).\n')
hm = np.array([h[s].mean() for s in ALL]); E = np.array([SPEED[s][0] for s in ALL]); U = np.array([SPEED[s][1] for s in ALL])
inr = np.array([col(s, 'RAW', 'poses_in_range').mean() for s in ALL])
mods = {'closing speed': (E + U)[:, None], 'ego + SUV speed': np.c_[E, U], 'SUV / ego ratio': (U / E)[:, None], 'scans processed with SUV in range': inr[:, None], 'ego speed': E[:, None], 'SUV speed': U[:, None]}
rng = np.random.default_rng(0)
idx = rng.integers(0, len(seeds), (2000, len(seeds)))
rows = []
for n, X in mods.items():
    Xc = np.c_[np.ones(5), X]
    b = np.linalg.lstsq(Xc, hm, rcond=None)[0]
    r2 = 1 - ((hm - Xc @ b) ** 2).sum() / ((hm - hm.mean()) ** 2).sum()
    bs = np.array([np.linalg.lstsq(Xc, np.array([h[s][i].mean() for s in ALL]), rcond=None)[0][1:] for i in idx])
    lo, hi = np.percentile(bs, [2.5, 97.5], axis=0)
    rows.append([n, ', '.join(f'{v:+.4f}' for v in b[1:]), ', '.join(f'[{l:+.4f}, {u:+.4f}]' for l, u in zip(lo, hi)), f'{r2:.3f}'])
w(table(['predictor', 'slope(s) m per unit', 'slope 95 % range', 'R2 on the 5 means'], rows))

# ---------- section 8
SURF, INK, MUTE, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e6e5e0'
COL = {'RAW': '#2a78d6', 'YOLO-2x120': '#eb6834', 'ORACLE-B': '#1baf7a', 'NO-SUV': '#eda100'}
LS = {'RAW': '-', 'YOLO-2x120': '-', 'ORACLE-B': (0, (4, 2)), 'NO-SUV': (0, (3, 1, 1, 1))}
plt.rcParams.update({'figure.facecolor': SURF, 'axes.facecolor': SURF, 'savefig.facecolor': SURF, 'font.size': 10, 'axes.edgecolor': GRID, 'axes.labelcolor': MUTE, 'xtick.color': MUTE, 'ytick.color': MUTE, 'text.color': INK,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.axisbelow': True})
SR = np.load(os.path.join(an, 'series.npz'))
rep_seed = {st: seeds[int(np.argmin(np.abs(h[st] - np.median(h[st]))))] for st in SC}


def marks(ax, st, s):
    for t, lab in ((num(D[(st, s)]['t_pass']), 'pass'), (num(D[(st, s)]['t_suv_stop']), 'SUV stop')):
        if not math.isnan(t):
            ax.axvline(t, color=MUTE, lw=1, ls=':')
            ax.text(t, 1, ' ' + lab, transform=ax.get_xaxis_transform(), va='top', fontsize=8, color=MUTE)


fig, axs = plt.subplots(2, 2, figsize=(11, 7), sharey=True)
for ax, st in zip(axs.flat, SC):
    s = rep_seed[st]
    for c in COND:
        k = f'{st}_{s}_{c}'
        ax.plot(SR[k + '_t'], SR[k + '_e'], color=COL[c], ls=LS[c], lw=1.6, label=c)
    marks(ax, st, s); ax.set_title(f'{LAB[st]}, seed {s}', loc='left', fontsize=11); ax.set_xlabel('sim time, s'); ax.set_ylabel('SLAM position error, m')
axs[0, 0].legend(frameon=False, fontsize=9, loc='upper left', ncol=2)
fig.tight_layout(); fig.savefig(os.path.join(plots, 'error_over_time.png'), dpi=150); plt.close(fig)
fig, axs = plt.subplots(1, 5, figsize=(13, 4.4), sharey=True)
for ax, st in zip(axs, order):
    data = [col(st, c, 'rms') for c in COND]
    bp = ax.boxplot(data, widths=0.55, patch_artist=True, showfliers=False, medianprops=dict(color=INK, lw=1.6), whiskerprops=dict(color=MUTE), capprops=dict(color=MUTE))
    for p, c in zip(bp['boxes'], COND):
        p.set_facecolor(COL[c] + '40'); p.set_edgecolor(COL[c])
    for i, (v, c) in enumerate(zip(data, COND)):
        ax.scatter(np.full(len(v), i + 1) + np.linspace(-0.18, 0.18, len(v)), v, s=9, color=COL[c], lw=0, zorder=3)
    ax.set_xticks(range(1, 5)); ax.set_xticklabels(['RAW', 'YOLO', 'ORACLE-B', 'NO-SUV'], rotation=35, ha='right', fontsize=9); ax.set_title(LAB[st], loc='left', fontsize=10); ax.grid(axis='x', visible=False)
axs[0].set_ylabel('SLAM RMS error, m'); fig.tight_layout(); fig.savefig(os.path.join(plots, 'rms_boxplots.png'), dpi=150); plt.close(fig)
fig, axs = plt.subplots(2, 3, figsize=(13, 7), sharey=True)
for ax, st in zip(axs.flat, order):
    for c in COND:
        tg = np.arange(0, 80, 1.0)
        yy = np.array([np.interp(tg, SR[f'{st}_{s}_{c}_gt'], SR[f'{st}_{s}_{c}_gn'], left=0, right=np.nan) for s in seeds])
        ok = np.isfinite(yy).sum(0) >= len(seeds) / 2
        ax.plot(tg[ok], np.nanmean(yy, 0)[ok], color=COL[c], ls=LS[c], lw=1.6, label=c)
    ts = dcol(st, 't_suv_stop')
    if np.isfinite(ts).any():
        ax.axvline(np.nanmedian(ts), color=MUTE, lw=1, ls=':'); ax.text(np.nanmedian(ts), 1, ' SUV stop', transform=ax.get_xaxis_transform(), va='top', fontsize=8, color=MUTE)
    ax.set_title(LAB[st], loc='left', fontsize=11); ax.set_xlabel('sim time, s'); ax.set_ylabel(f'cells in the SUV lane (mean of {len(seeds)} seeds)')
axs.flat[-1].axis('off'); hd, lb = axs.flat[0].get_legend_handles_labels(); axs.flat[-1].legend(hd, lb, frameon=False, loc='center', fontsize=11)
fig.tight_layout(); fig.savefig(os.path.join(plots, 'ghost_cells_over_time.png'), dpi=150); plt.close(fig)
pd_ = os.path.basename(os.path.normpath(plots))
w('## 8. Plots\n')
w(f'Representative seed = the seed whose harm (RAW - NO-SUV) is nearest its scenario\'s median: ' + ', '.join(f'{st} seed {rep_seed[st]}' for st in SC) + '.\n')
w(f'![SLAM position error over time, one representative seed per scenario]({pd_}/error_over_time.png)\n')
w(f'![SLAM RMS per condition and speed setting, 20 seeds]({pd_}/rms_boxplots.png)\n')
w(f'![Mean cells in the SUV lane over time per speed setting]({pd_}/ghost_cells_over_time.png)\n')
frag = lambda n: open(os.path.join(notes, n)).read().rstrip() + '\n'
open(rep, 'w').write(frag('setup.md') + '\n' + frag('runlog.md') + '\n' + '\n'.join(out) + '\n' + frag('findings.md') + '\n' + frag('paths.md'))
print('written', rep)
