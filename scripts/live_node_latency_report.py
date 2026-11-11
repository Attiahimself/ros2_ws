#!/usr/bin/env python3
"""Step 3 (live latency and load) figures of one live drive with or without the scan filter node
(docs/thesis_live_node_2026-11-07.md, section 2026-11-11 Part A). ROS 2 Humble system Python (bag counts).
Inputs in <run_dir> (paired_record.sh drive folder): node_stats.csv, node_images.csv (node runs), bag/metadata.yaml, startup.log;
in <run_dir>/..: sampler.csv (live_node_sampler.py), gz_stats.txt (gz topic -e -t /stats).
  latency  : node_stats.csv total_ms (scan received -> /scan_filtered published, wall) p50 / p95 / max; YOLO ms p50 / p95 / max
  delivery : node_images.csv recv_sim - img_stamp per camera p50 / p95 / max (node clock = sim time), and stamp gaps > 1.5 frames
  stale    : stale flags, MID-DRIVE only (not the first scan, not scans after the camera's last frame); cause per stale scan:
             'late' = a frame within max_frame_age of the scan arrived after the scan was decided (scan_recv_wall + wait_ms),
             'not received' = no frame within max_frame_age of the scan ever reached the node (a stamp gap at that time)
  dropped  : /scan vs /scan_filtered message counts in the bag; node scans_in / scans_out from node.log
  load     : sampler rows between the unpause and the end of the drive: CPU total %, node CPU %, gz server CPU %, GPU %, GPU MiB
  RTF      : gz /stats real_time_factor while not paused and sim time > 2 s (median, mean); and d(sim) / d(real) over that span
Prints one block. Usage: live_node_latency_report.py <run_dir> [max_frame_age]
"""
import csv, os, re, sys
import numpy as np
import yaml

d = sys.argv[1]
MAX_AGE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.05
top = os.path.dirname(os.path.normpath(d))
pc = lambda v, q: float(np.percentile(v, q)) if len(v) else float('nan')
out = [f'== {d}']
m = yaml.safe_load(open(os.path.join(d, 'bag', 'metadata.yaml')))['rosbag2_bagfile_information']
cnt = {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}
out.append(f"bag: /scan {cnt.get('/scan')}, /scan_filtered {cnt.get('/scan_filtered', '-')}")
if '/scan_filtered' in cnt:   # dropped = /scan stamps inside the node's working window [first, last /scan_filtered] with no output
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/scan_filtered']))
    sx = {'/scan': set(), '/scan_filtered': set()}
    while rd.has_next():
        tp_, data_, _ = rd.read_next(); h_ = deserialize_message(data_, LaserScan).header
        sx[tp_].add(round(h_.stamp.sec + h_.stamp.nanosec * 1e-9, 3))
    lo, hi = min(sx['/scan_filtered']), max(sx['/scan_filtered'])
    inside = sorted(t for t in sx['/scan'] - sx['/scan_filtered'] if lo <= t <= hi)
    before = sorted(t for t in sx['/scan'] if t < lo); after = sorted(t for t in sx['/scan'] if t > hi)
    out.append(f'dropped scans inside the node window {lo:.3f}..{hi:.3f} s: {len(inside)} {inside[:10]}; outside it (not counted): '
               f'{len(before)} before ({before[:3]}: before the node was subscribed), {len(after)} after (after the node was stopped)')
ns = os.path.join(d, 'node_stats.csv')
if os.path.exists(ns):
    rows = list(csv.DictReader(open(ns)))
    tot = np.array([float(r['total_ms']) for r in rows]); yo = np.array([float(r['yolo_ms']) for r in rows if float(r['yolo_ms']) > 0])
    wt = np.array([float(r['wait_ms']) for r in rows])
    out.append(f'node: scans {len(rows)}; callback total ms p50 {pc(tot, 50):.1f} p95 {pc(tot, 95):.1f} max {tot.max():.1f}; '
               f'wait ms p50 {pc(wt, 50):.1f} p95 {pc(wt, 95):.1f}; YOLO ms p50 {pc(yo, 50):.1f} p95 {pc(yo, 95):.1f} max {yo.max():.1f}; '
               f'p95 < 100 ms: {pc(tot, 95) < 100}')
    log = open(os.path.join(d, 'extra.log')).read() if os.path.exists(os.path.join(d, 'extra.log')) else ''
    mm = re.findall(r'scans in (\d+), out (\d+), pending (\d+), stale (\{[^}]*\})', log)
    out.append(f'node log: scans in / out / pending / stale {mm[-1] if mm else "n/a"}')
    im = list(csv.DictReader(open(os.path.join(d, 'node_images.csv'))))
    cams = sorted({r['cam'] for r in im})
    first_scan = float(rows[0]['scan_stamp'])
    stale_total = 0
    for c in cams:
        ir = [r for r in im if r['cam'] == c]
        st = np.array([float(r['img_stamp']) for r in ir]); rs = np.array([float(r['recv_sim']) for r in ir]); rw = np.array([float(r['recv_wall']) for r in ir])
        ok = st > 0
        dl = 1000 * (rs[ok] - st[ok])
        su = np.unique(st[ok]); gaps = np.diff(su)
        out.append(f'{c}: frames received {ok.sum()}, stamps {su[0]:.3f}..{su[-1]:.3f}; delivery delay ms (sim) p50 {pc(dl, 50):.1f} p95 {pc(dl, 95):.1f} '
                   f'max {dl.max():.1f}; stamp gaps > 1.5 frame periods: {int((gaps > 1.5 / 30).sum())} (max gap {1000 * gaps.max():.0f} ms)')
        last = su[-1]
        mid = [r for r in rows if r[f'{c}_stale'] == '1' and float(r['scan_stamp']) != first_scan and float(r['scan_stamp']) <= last]
        stale_total += len(mid)
        for r in mid:
            ts = float(r['scan_stamp']); dec = float(r['scan_recv_wall']) + float(r['wait_ms']) / 1000
            near = [(s_, w_) for s_, w_ in zip(st, rw) if abs(s_ - ts) <= MAX_AGE]
            cause = 'not received' if not near else ('late (arrived %.0f ms after the decision)' % (1000 * (min(w_ for _, w_ in near) - dec)) if min(w_ for _, w_ in near) > dec else 'received before the decision (?)')
            out.append(f'  mid-drive stale {c} scan {ts:.3f}: {cause}; wait {r["wait_ms"]} ms')
    out.append(f'mid-drive stale frames (both cameras): {stale_total}')
su = os.path.join(d, 'startup.log')
t_unp = None
if os.path.exists(su):
    for line in open(su):
        if 'UNPAUSED' in line:
            t_unp = line.split()[0]
sm = os.path.join(top, 'sampler.csv')
if os.path.exists(sm):
    S = list(csv.DictReader(open(sm)))
    import datetime
    con = open(d.rstrip('/') + '.console.txt').read() if os.path.exists(d.rstrip('/') + '.console.txt') else ''
    stop = re.findall(r'^(\d\d:\d\d:\d\d) stopping (?:extra|recorder)', con, re.M)
    if t_unp:   # only the drive: from the unpause to the first stop line of stage1_run.sh
        day = datetime.datetime.fromtimestamp(float(S[0]['wall']))
        hms = lambda x: day.replace(hour=int(x[:2]), minute=int(x[3:5]), second=int(x[6:8])).timestamp()
        t0 = hms(t_unp); t1 = hms(stop[0]) if stop else 1e18
        S = [r for r in S if t0 <= float(r['wall']) <= t1]
    g = lambda k: np.array([float(r[k]) for r in S if r[k] not in ('', None)])
    for k, lab in (('cpu_total_pct', 'CPU total %'), ('node_cpu_pct', 'node CPU % (1 core = 100)'), ('gz_server_cpu_pct', 'gz server CPU %'),
                   ('gpu_util_pct', 'GPU util %'), ('gpu_mem_mib', 'GPU memory MiB')):
        v = g(k)
        out.append(f'{lab}: ' + (f'mean {v.mean():.1f}, p95 {pc(v, 95):.1f}, max {v.max():.1f} ({len(v)} s)' if len(v) else 'n/a'))
gs = os.path.join(top, 'gz_stats.txt')
if os.path.exists(gs):
    txt = open(gs).read()
    msgs = [x for x in txt.split('\n\n') if 'sim_time' in x]   # one message per blank-line-separated block
    rtf, sims, reals = [], [], []
    for mg in msgs:
        r_ = re.search(r'real_time_factor: ([\d.eE+-]+)', mg)
        s_ = re.search(r'sim_time \{\s*(?:sec: (\d+))?\s*(?:nsec: (\d+))?', mg)
        q_ = re.search(r'real_time \{\s*(?:sec: (\d+))?\s*(?:nsec: (\d+))?', mg)
        p_ = 'paused: true' in mg
        if s_ and q_ and not p_:
            st_ = int(s_.group(1) or 0) + int(s_.group(2) or 0) * 1e-9
            rt_ = int(q_.group(1) or 0) + int(q_.group(2) or 0) * 1e-9
            if st_ > 2.0:
                sims.append(st_); reals.append(rt_)
                if r_:
                    rtf.append(float(r_.group(1)))
    if sims:
        out.append(f'gz RTF (sim > 2 s, not paused): /stats real_time_factor median {np.median(rtf):.3f}, mean {np.mean(rtf):.3f} '
                   f'({len(rtf)} msgs); d(sim)/d(real) over {sims[-1] - sims[0]:.1f} s sim: {(sims[-1] - sims[0]) / max(reals[-1] - reals[0], 1e-9):.3f}')
    else:
        out.append(f'gz RTF: no unpaused /stats with sim > 2 s parsed ({len(msgs)} messages)')
print('\n'.join(out))
