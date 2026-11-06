#!/usr/bin/env python3
"""Builds the lead-car study report from leadcar_analyze.py's CSVs, speed_detector_eval.py's detector CSVs (SCENARIOS=run) and
leadcar_detector_check.py's output; sections 1, 2, 9, 10 come from hand-written fragments in <notes_dir> (setup.md, runlog.md,
findings.md, paths.md). Every number in the generated sections is computed here.
Statistics as speed_report.py: paired by seed, values rounded to 1e-6, differences A - B for "A vs B"; 95 % CI = mean +-
t(0.975, n-1) sem; paired t; exact two-sided Wilcoxon signed-rank (zero differences dropped). Share of ORACLE-B's recovery
kept: (RAW - YOLO) / (RAW - ORACLE-B) from the means; 95 % range = 2.5 / 97.5 percentiles over 10000 bootstrap resamples of
the seeds (numpy rng 0), resamples with RAW - ORACLE-B on the wrong side of zero dropped and counted.
Usage: leadcar_report.py <analysis_dir> <notes_dir> <detector_check.txt> <report.md> <plots_dir>
"""
import csv, math, os, sys
import numpy as np
from scipy import stats
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

an, notes, dchk, rep, plots = sys.argv[1:6]
os.makedirs(plots, exist_ok=True)
COND = ['RAW', 'YOLO-2x120', 'ORACLE-B', 'NO-SUV']
rd = lambda f: list(csv.DictReader(open(os.path.join(an, f))))
num = lambda v: float('nan') if v in ('', 'None', None) else float(v)
PR = rd('per_run.csv'); MK = {int(r['seed']): r for r in rd('masks.csv')}; UM = rd('unmasked.csv')
FR = rd('detector_frames.csv')
seeds = sorted({int(r['seed']) for r in PR})
V = {(int(r['seed']), r['cond']): r for r in PR}
col = lambda c, m: np.round(np.array([num(V[(s, c)][m]) for s in seeds]), 6)


def paired(a, b):
    """statistics of a - b"""
    d = np.round(a - b, 6)
    n = len(d); m = int(np.count_nonzero(d))
    se = d.std(ddof=1) / math.sqrt(n)
    h = stats.t.ppf(0.975, n - 1) * se
    r = dict(d=d, mean=d.mean(), lo=d.mean() - h, hi=d.mean() + h, lower=int((d < 0).sum()), higher=int((d > 0).sum()), zero=n - m, tp=float('nan'), wp=float('nan'))
    if m >= 2:
        r['tp'] = stats.ttest_rel(a, b).pvalue
        r['wp'] = stats.wilcoxon(d[d != 0], mode='exact').pvalue
    return r


def recovery(m):
    r_, y_, o_ = col('RAW', m), col('YOLO-2x120', m), col('ORACLE-B', m)
    sg = np.sign(r_.mean() - o_.mean())
    rng = np.random.default_rng(0)
    idx = rng.integers(0, len(seeds), (10000, len(seeds)))
    db = r_[idx].mean(1) - o_[idx].mean(1); ok = db * sg > 0
    bs = (r_[idx].mean(1) - y_[idx].mean(1))[ok] / db[ok]
    return (r_.mean() - y_.mean()) / (r_.mean() - o_.mean()), np.percentile(bs, 2.5), np.percentile(bs, 97.5), int((~ok).sum())


def fp(x, dp=4):
    return 'n/a' if isinstance(x, float) and math.isnan(x) else f'{x:.{dp}f}'


def pv(p):
    return 'n/a' if math.isnan(p) else (f'{p:.2e}' if p < 1e-3 else f'{p:.4f}')


def table(head, rows):
    o = ['| ' + ' | '.join(head) + ' |', '|' + '|'.join(['---'] * len(head)) + '|']
    o += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(o) + '\n'


def ci(v, dp=4):
    h = stats.t.ppf(0.975, len(v) - 1) * v.std(ddof=1) / math.sqrt(len(v))
    return f'{v.mean():.{dp}f} [{v.mean() - h:.{dp}f}, {v.mean() + h:.{dp}f}]'


out = []
w = out.append
MET = [('rms', 'SLAM RMS m', 4), ('final', 'final m', 4), ('max', 'max m', 4), ('atfinal', 'along-track final m', 4), ('atmean', 'along-track mean m', 4),
       ('atmin', 'along-track min m', 4), ('ghost_s', 'trail ghost-s', 1), ('ghost_peak', 'trail peak cells', 1), ('ghost_final', 'trail cells, final map', 1),
       ('car_cell_s', 'car cell-s (not ghosts)', 1), ('poses', 'scans processed', 1)]
# ---------- section 3
w('## 3. Per-seed tables\n')
w(f'One {len(seeds)}-row table per condition. Along = signed along-track error, m (+ = SLAM ahead of the truth, − = behind). Heading = signed final heading error, deg. Trail ghost-s = (b) cells × time over the whole replay (the only ghost figure); car cell-s = (a), the real SUV mapped where SLAM puts it. Scans = scans processed by SLAM (/pose).\n')
for c in COND:
    w(f'**{c}**\n')
    rows = []
    for s in seeds:
        r = V[(s, c)]
        rows.append([s, fp(num(r['rms'])), fp(num(r['final'])), fp(num(r['max'])), f"{num(r['hfinal']):+.2f}", f"{num(r['atfinal']):+.4f}", f"{num(r['atmin']):+.4f}",
                     fp(num(r['ghost_s']), 1), r['ghost_peak'], r['ghost_final'], fp(num(r['car_cell_s']), 1), r['poses']])
    w(table(['seed', 'RMS m', 'final m', 'max m', 'heading deg', 'along final m', 'along min m', 'trail ghost-s', 'trail peak', 'trail final', 'car cell-s', 'scans'], rows))
w('**YOLO-2x120 masks and detector, per seed** (ORACLE-B truth = SUV footprint + 0.15 m; detector on the front camera, which sees the SUV from behind)\n')
rows = []
for s in seeds:
    m = MK[s]
    fs = [f for f in FR if int(f['seed']) == s and f['cam'] == 'front']
    pos = [f for f in fs if f['status'] == 'label']
    rows.append([s, m['truth'], m['masked'], f"{num(m['share_pct']):.2f}", f"{num(m['precision_pct']):.2f}", f"{sum(int(f['hit']) for f in pos)}/{len(pos)}",
                 sum(int(f['n_fp']) for f in FR if int(f['seed']) == s)])
w(table(['seed', 'SUV returns', 'masked', 'share masked %', 'precision %', 'front hits / labelled', 'FP (both cameras)'], rows))

# ---------- section 4
w('## 4. Summary per condition\n')
w(f'Mean [95 % CI] over {len(seeds)} seeds.\n')
rows = []
for k, lab, dp in MET:
    rows.append([lab] + [ci(col(c, k), dp) for c in COND])
w(table(['metric'] + COND, rows))

# ---------- section 5
w('## 5. Paired tests\n')
w('Differences A − B per seed. "A lower" / "A higher" = number of seeds. For the along-track error a NEGATIVE difference means A lags further behind the truth.\n')
rows = []
for a, b in [('RAW', 'NO-SUV'), ('YOLO-2x120', 'RAW'), ('YOLO-2x120', 'ORACLE-B'), ('ORACLE-B', 'NO-SUV'), ('YOLO-2x120', 'NO-SUV')]:
    for k, lab, dp in MET[:7]:
        r = paired(col(a, k), col(b, k))
        rows.append([f'{a} vs {b}', lab, r['lower'], r['higher'], r['zero'], f"{r['mean']:+.{dp}f}", f"[{r['lo']:+.{dp}f}, {r['hi']:+.{dp}f}]", pv(r['tp']), pv(r['wp'])])
w(table(['comparison', 'metric', 'A lower', 'A higher', 'equal', 'mean diff', '95 % CI', 't p', 'Wilcoxon p'], rows))
w('### Share of ORACLE-B\'s recovery kept by YOLO-2x120\n')
w('(RAW − YOLO) / (RAW − ORACLE-B) from the means; 1 = all of perfect removal\'s gain, 0 = none.\n')
rows = []
for k, lab, dp in MET[:7]:
    r = recovery(k)
    rows.append([lab, f'{r[0]:.3f}', f'[{r[1]:.3f}, {r[2]:.3f}]', r[3]])
w(table(['metric', 'recovery kept', '95 % range', 'resamples dropped'], rows))

# ---------- section 6
w('## 6. Masking\n')
T = sum(int(m['truth']) for m in MK.values()); M_ = sum(int(m['masked']) for m in MK.values()); C_ = sum(int(m['correct']) for m in MK.values())
sh = np.array([num(MK[s]['share_pct']) for s in seeds]); pr = np.array([num(MK[s]['precision_pct']) for s in seeds])
w(f'Pooled over {len(seeds)} SUV drives: SUV returns (truth) {T}, masked {M_}, correct {C_}, wrong {M_ - C_}: share masked {100 * C_ / T:.2f} %, precision {100 * C_ / M_:.2f} %. '
  f'Per seed: share {sh.min():.2f}–{sh.max():.2f} % (mean {sh.mean():.2f}), precision {pr.min():.2f}–{pr.max():.2f} % (mean {pr.mean():.2f}). '
  f'Scans with SUV returns: {sum(int(MK[s]["scans_with_suv"]) for s in seeds)}, of them with at least one SUV return masked: {sum(int(MK[s]["scans_with_suv_masked_any"]) for s in seeds)}.\n')
w('### Where the unmasked SUV returns are (pooled)\n')
w('out of view = outside the front camera\'s ±60° view (bearing from the camera); no box = in view but no YOLO box on that scan\'s front frame; box = in view with a box: beyond the 0.6 m depth gate behind the nearest masked return (approximate: nearest = nearest masked return of that scan), or outside the box\'s u-range. Phases: cruise = before the SUV brakes; closing = SUV braking until both stopped; parked = both stopped.\n')
rows = []
for p in ('all', 'cruise', 'closing', 'parked'):
    u = [x for x in UM if x['phase'] == p]
    t_ = sum(int(x['truth']) for x in u); n_ = sum(int(x['unmasked']) for x in u)
    g = lambda k: sum(int(x[k]) for x in u)
    pc = lambda k: f'{g(k)} ({100 * g(k) / n_:.1f} %)' if n_ else '0'
    rows.append([p, t_, f'{n_} ({100 * n_ / t_:.2f} %)' if t_ else '0', pc('out_fov'), pc('no_box'), pc('box_beyond_gate'), pc('box_outside_u')])
w(table(['phase', 'SUV returns', 'unmasked (% of SUV returns)', 'out of view', 'no box', 'box, beyond gate', 'box, outside u-range'], rows))

# ---------- section 7
w('## 7. Detector\n')
w('Seed A, threshold 0.458, FP32, imgsz 1280, every scan-paired frame the masking used. Hit = IoU ≥ 0.5 with the vertex label. Frames excluded from the label set count neither way. The front camera sees the SUV from BEHIND at 1–2 m for the whole drive, a view not in the training set; the rear camera never sees it (negatives only).\n')
w('Output of `scripts/leadcar_detector_check.py` (verbatim):\n\n```text\n' + open(dchk).read().rstrip() + '\n```\n')

# ---------- section 8
SURF, INK, MUTE, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e6e5e0'
COL = {'RAW': '#2a78d6', 'YOLO-2x120': '#eb6834', 'ORACLE-B': '#1baf7a', 'NO-SUV': '#eda100'}
LS = {'RAW': '-', 'YOLO-2x120': '-', 'ORACLE-B': (0, (4, 2)), 'NO-SUV': (0, (3, 1, 1, 1))}
plt.rcParams.update({'figure.facecolor': 'white', 'axes.facecolor': 'white', 'savefig.facecolor': 'white', 'font.size': 10, 'axes.edgecolor': GRID, 'axes.labelcolor': MUTE, 'xtick.color': MUTE, 'ytick.color': MUTE, 'text.color': INK,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.axisbelow': True})
SR = np.load(os.path.join(an, 'series.npz'))
h = col('RAW', 'rms') - col('NO-SUV', 'rms')
rep_seed = seeds[int(np.argmin(np.abs(h - np.median(h))))]
tb = np.array([num(V[(s, 'RAW')]['t_suv_brake']) for s in seeds]); te = np.array([num(V[(s, 'RAW')]['t_stop']) for s in seeds])


def marks(ax, b, e):
    for t, lab in ((b, 'SUV brakes'), (e, 'ego stopped')):
        ax.axvline(t, color=MUTE, lw=1, ls=':'); ax.text(t, 1, ' ' + lab, transform=ax.get_xaxis_transform(), va='top', fontsize=8, color=MUTE)


# 1: RMS per seed, paired lines
fig, ax = plt.subplots(figsize=(7.5, 4.6))
data = [col(c, 'rms') for c in COND]
for i in range(len(seeds)):
    ax.plot(range(4), [d[i] for d in data], color=GRID, lw=1, zorder=1)
for k, (c, d) in enumerate(zip(COND, data)):
    ax.scatter(np.full(len(d), k), d, s=22, color=COL[c], lw=0, zorder=3, label=c)
    ax.plot([k - 0.25, k + 0.25], [d.mean()] * 2, color=INK, lw=2, zorder=4)
ax.set_xticks(range(4)); ax.set_xticklabels(COND); ax.set_ylabel('SLAM RMS position error, m'); ax.grid(axis='x', visible=False)
ax.set_title(f'SLAM RMS error per seed (n = {len(seeds)}; grey lines join one seed, black bar = mean)', loc='left', fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(plots, 'rms_per_seed.png'), dpi=300); plt.close(fig)
# 2: along-track error over time, mean and 10-90 % band
fig, ax = plt.subplots(figsize=(9, 4.6))
tg = np.arange(0, 60, 0.25)
for c in COND:
    yy = np.array([np.interp(tg, SR[f'{s}_{c}_t'], SR[f'{s}_{c}_at'], left=np.nan, right=np.nan) for s in seeds])
    ok = np.isfinite(yy).sum(0) >= len(seeds) / 2
    ax.plot(tg[ok], np.nanmean(yy, 0)[ok], color=COL[c], ls=LS[c], lw=1.8, label=c)
    if c in ('RAW', 'YOLO-2x120'):
        ax.fill_between(tg[ok], np.nanpercentile(yy, 10, 0)[ok], np.nanpercentile(yy, 90, 0)[ok], color=COL[c], alpha=0.12, lw=0)
marks(ax, np.median(tb), np.median(te))
ax.axhline(0, color=MUTE, lw=0.8)
ax.set_xlabel('sim time, s'); ax.set_ylabel('along-track error, m (− = SLAM behind)'); ax.legend(frameon=False, fontsize=9, loc='lower left')
ax.set_title(f'Signed along-track error, mean of {len(seeds)} seeds (band: 10–90 % of seeds, RAW and YOLO-2x120)', loc='left', fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(plots, 'along_track_over_time.png'), dpi=300); plt.close(fig)
# 3: position error over time, representative seed
fig, ax = plt.subplots(figsize=(9, 4.4))
for c in COND:
    ax.plot(SR[f'{rep_seed}_{c}_t'], SR[f'{rep_seed}_{c}_e'], color=COL[c], ls=LS[c], lw=1.6, label=c)
marks(ax, num(V[(rep_seed, 'RAW')]['t_suv_brake']), num(V[(rep_seed, 'RAW')]['t_stop']))
ax.set_xlabel('sim time, s'); ax.set_ylabel('SLAM position error, m'); ax.legend(frameon=False, fontsize=9, loc='upper left')
ax.set_title(f'SLAM position error over time, seed {rep_seed} (harm nearest the median)', loc='left', fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(plots, 'error_over_time_seed.png'), dpi=300); plt.close(fig)
# 4: trail cells over time
fig, ax = plt.subplots(figsize=(9, 4.4))
tg = np.arange(0, 60, 1.0)
for c in COND:
    yy = np.array([np.interp(tg, SR[f'{s}_{c}_gt'], SR[f'{s}_{c}_gn'], left=0, right=np.nan) for s in seeds])
    ok = np.isfinite(yy).sum(0) >= len(seeds) / 2
    ax.plot(tg[ok], np.nanmean(yy, 0)[ok], color=COL[c], ls=LS[c], lw=1.8, label=c)
marks(ax, np.median(tb), np.median(te))
ax.set_xlabel('sim time, s'); ax.set_ylabel('trail cells in the ego lane'); ax.legend(frameon=False, fontsize=9, loc='upper left')
ax.set_title(f'Trail (ghost) cells per map, mean of {len(seeds)} seeds (car cells excluded)', loc='left', fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(plots, 'trail_cells_over_time.png'), dpi=300); plt.close(fig)
pd_ = os.path.relpath(plots, os.path.dirname(os.path.abspath(rep)))
w('## 8. Plots\n')
w(f'PNG, 300 dpi. Representative seed = the seed whose harm (RAW − NO-SUV RMS) is nearest the median: seed {rep_seed}. Dotted lines: median SUV brake time and ego stop time. Where YOLO-2x120 equals ORACLE-B exactly (section 5), its line lies under the ORACLE-B line.\n')
w(f'![SLAM RMS per seed and condition]({pd_}/rms_per_seed.png)\n')
w(f'![Signed along-track error over time]({pd_}/along_track_over_time.png)\n')
w(f'![SLAM position error over time, representative seed]({pd_}/error_over_time_seed.png)\n')
w(f'![Trail cells over time]({pd_}/trail_cells_over_time.png)\n')
frag = lambda n: open(os.path.join(notes, n)).read().rstrip() + '\n'
open(rep, 'w').write(frag('setup.md') + '\n' + frag('runlog.md') + '\n' + '\n'.join(out) + '\n' + frag('findings.md') + '\n' + frag('paths.md'))
print('written', rep)
