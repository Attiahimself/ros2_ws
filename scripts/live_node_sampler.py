#!/usr/bin/env python3
"""Load sampler for the live scan filter test (docs/thesis_live_node_2026-11-07.md step 3). No ROS. Every <period> s until
SIGINT / SIGTERM, one CSV row: wall time; whole-machine CPU busy % (from /proc/stat, all cores = 100 %); CPU % of the
scan_filter_node.py process and of the gz sim server (from /proc/<pid>/stat, 100 % = one core); GPU utilisation % and GPU
memory used MiB (nvidia-smi). Processes are found by command line each sample.
Usage: live_node_sampler.py <out_csv> [period_s]
"""
import csv, os, signal, subprocess, sys, time

out = sys.argv[1]
period = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
HZ = os.sysconf('SC_CLK_TCK')
signal.signal(signal.SIGTERM, signal.default_int_handler)   # SIGTERM ends the loop like SIGINT (KeyboardInterrupt)
f = open(out, 'w', newline='')
w = csv.writer(f)
w.writerow(['wall', 'cpu_total_pct', 'node_cpu_pct', 'gz_server_cpu_pct', 'gpu_util_pct', 'gpu_mem_mib'])
prev_tot = prev_proc = None
t_prev = time.time()
try:
    while True:
        with open('/proc/stat') as fh:
            v = [int(x) for x in fh.readline().split()[1:]]
        busy, total = sum(v) - v[3] - v[4], sum(v)
        procs = {}
        for pid in filter(str.isdigit, os.listdir('/proc')):
            try:
                cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='replace')
                if 'scan_filter_node.py' in cmd or 'gz sim server' in cmd:
                    st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
                    procs['node' if 'scan_filter_node.py' in cmd else 'gz'] = procs.get('node' if 'scan_filter_node.py' in cmd else 'gz', 0) + int(st[11]) + int(st[12])
            except (FileNotFoundError, ProcessLookupError, PermissionError, IndexError):
                pass
        now = time.time()
        g = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used', '--format=csv,noheader,nounits'],
                           capture_output=True, text=True).stdout.strip().split(',')
        if prev_tot is not None:
            dt = now - t_prev
            w.writerow([f'{now:.3f}', f'{100 * (busy - prev_tot[0]) / max(total - prev_tot[1], 1):.1f}',
                        f'{100 * (procs.get("node", 0) - prev_proc.get("node", 0)) / HZ / dt:.1f}' if 'node' in procs else '',
                        f'{100 * (procs.get("gz", 0) - prev_proc.get("gz", 0)) / HZ / dt:.1f}' if 'gz' in procs else '',
                        g[0].strip() if len(g) == 2 else '', g[1].strip() if len(g) == 2 else ''])
            f.flush()
        prev_tot, prev_proc, t_prev = (busy, total), procs, now
        time.sleep(period)
except KeyboardInterrupt:
    pass
f.close()
