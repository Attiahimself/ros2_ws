#!/usr/bin/env python3
"""Step 4 (closed loop) scores (docs/thesis_live_node_2026-11-07.md, section 2026-11-11 Part B). ROS 2 Humble system Python.
loc_score.py exactly as in the reports (start-pose aligned, until ego stop + 5 s). Per scenario and seed:
  LIVE      : the closed-loop drive itself (SLAM Toolbox live on /scan_filtered; the drive folder's bag)
  REPLAY-LF : offline replay of that drive's recorded /scan_filtered (replay_live_filtered_mu1)
  YOLO-OFF  : offline YOLO-2x120 replay of the ORIGINAL drive of that seed (replay_yolo_2x120_mu1)
  RAW, NO-SUV: offline replays of the original SUV drive / the paired NO-SUV drive (context, as in the reports)
Also per closed-loop drive: masked share of the live /scan_filtered vs the ORACLE-B truth of that drive is not computed (no
extract of the new drive); scans in /scan vs /scan_filtered are.
Statistics: (a) LIVE - YOLO-OFF and (b) LIVE - REPLAY-LF per seed, mean [95 % t-CI], median, higher / lower, Wilcoxon (n = 5:
a functional check, not a statistical result).
Usage: live_node_closed_loop_report.py <partB_root>
"""
import math, os, sys
import numpy as np
import yaml
from scipy import stats

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

root = sys.argv[1]
T = os.path.expanduser('~/thesis_data')
ORIG = {'leadcar': f'{T}/leadcar/run', 'ref': f'{T}/cam2x120/run'}
LANE = {'leadcar': '-1.1 -0.5', 'ref': '0.5 1.1'}
pv = lambda p: 'n/a' if math.isnan(p) else (f'{p:.2e}' if p < 1e-3 else f'{p:.4f}')
for setn in ('leadcar', 'ref'):
    os.environ['GHOST_LANE'] = LANE[setn]
    rows = []
    for s in range(1, 6):
        d = f'{root}/{setn}/s{s}_suv'
        if not os.path.exists(f'{d}/bag'):
            print(f'{setn} s{s}: no closed-loop drive'); continue
        sc = lambda p: L.score(L.load(p))['slam']
        live = sc(d)
        lf = sc(f'{d}/replay_live_filtered_mu1/replay.npz') if os.path.exists(f'{d}/replay_live_filtered_mu1/replay.npz') else None
        yo = sc(f'{ORIG[setn]}/s{s}_suv/replay_yolo_2x120_mu1/replay.npz')
        raw = sc(f'{ORIG[setn]}/s{s}_suv/replay_raw_mu1/replay.npz'); ns = sc(f'{ORIG[setn]}/s{s}_nosuv/replay_raw_mu1/replay.npz')
        m = yaml.safe_load(open(f'{d}/bag/metadata.yaml'))['rosbag2_bagfile_information']
        c = {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}
        rows.append((s, live, lf, yo, raw, ns, c.get('/scan'), c.get('/scan_filtered'), c.get('/pose')))
    print(f'\n### {setn}\n')
    print('| seed | LIVE RMS | REPLAY-LF RMS | YOLO-OFF RMS | RAW RMS | NO-SUV RMS | LIVE along final | REPLAY-LF along | YOLO-OFF along | RAW along | NO-SUV along | /scan, /scan_filtered, /pose |\n|---|---|---|---|---|---|---|---|---|---|---|---|')
    f = lambda x, k: f'{x[k]:+.4f}' if (x is not None and k == 'atfinal') else (f'{x[k]:.4f}' if x is not None else 'n/a')
    for s, live, lf, yo, raw, ns, n1, n2, n3 in rows:
        print(f'| {s} | {f(live, "rms")} | {f(lf, "rms")} | {f(yo, "rms")} | {f(raw, "rms")} | {f(ns, "rms")} | {f(live, "atfinal")} | {f(lf, "atfinal")} | '
              f'{f(yo, "atfinal")} | {f(raw, "atfinal")} | {f(ns, "atfinal")} | {n1}, {n2}, {n3} |')
    A = lambda i, k: np.round(np.array([r[i][k] for r in rows if r[i] is not None]), 6)
    print(f'| mean | {A(1, "rms").mean():.4f} | {A(2, "rms").mean() if len(A(2, "rms")) else float("nan"):.4f} | {A(3, "rms").mean():.4f} | {A(4, "rms").mean():.4f} | '
          f'{A(5, "rms").mean():.4f} | {A(1, "atfinal").mean():+.4f} | {A(2, "atfinal").mean() if len(A(2, "atfinal")) else float("nan"):+.4f} | '
          f'{A(3, "atfinal").mean():+.4f} | {A(4, "atfinal").mean():+.4f} | {A(5, "atfinal").mean():+.4f} | |')
    print('\n| comparison (n = %d, functional check) | metric | mean diff [95 %% CI] | median | higher / lower | Wilcoxon p |\n|---|---|---|---|---|---|' % len(rows))
    for name, i, j in (('(a) LIVE - YOLO-OFF', 1, 3), ('(b) LIVE - REPLAY-LF', 1, 2), ('LIVE - NO-SUV', 1, 5), ('YOLO-OFF - NO-SUV', 3, 5)):
        ok = [r for r in rows if r[i] is not None and r[j] is not None]
        for k, met in (('rms', 'SLAM RMS m'), ('atfinal', 'along-track final m')):
            a = np.round(np.array([r[i][k] for r in ok]), 6); b = np.round(np.array([r[j][k] for r in ok]), 6)
            dd = np.round(a - b, 6); n = len(dd)
            h = stats.t.ppf(0.975, n - 1) * dd.std(ddof=1) / math.sqrt(n) if n > 1 else float('nan')
            wp = stats.wilcoxon(dd[dd != 0], mode='exact').pvalue if np.count_nonzero(dd) >= 2 else float('nan')
            print(f'| {name} | {met} | {dd.mean():+.4f} [{dd.mean() - h:+.4f}, {dd.mean() + h:+.4f}] | {np.median(dd):+.4f} | {int((dd > 0).sum())} / {int((dd < 0).sum())} | {pv(wp)} |')
