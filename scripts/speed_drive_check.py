#!/usr/bin/env python3
"""Per-drive validity check of the speed-scenario batch, on the finished recording (POST_CHECK of paired_record.sh; runs
after its message-count, /tf, frame and SUV-removal checks). ROS 2 Humble system Python.
  commanded  : drivers' start lines in launch.log = the scenario's ego speed and stop point (SUV drives: SUV speed, stop)
  SUV band   : SUV-band returns of drift_extract.py (run here; laser mount applied): 0 on a NO-SUV drive, >= 100 on an SUV
               drive. Not band_check.log: the live count ignores the mount and counts the end wall once the ego is parked
               (A5 s1_nosuv: 92 live, 0 extracted)
  pair (SUV drives): seed_imu_check.py against the NO-SUV drive of that seed and ego speed: >= 1 leading bit-identical IMU
               sample (six identical doubles cannot happen by chance: same per-run biases; how many follow depends only on when
               the LiDAR thread first draws from the shared generator; A5 pairs 20..131, S4 seed 1: 10), and the same drawn
               wheel errors. Output kept as <dir>/seed_imu.txt
Prints one line; exit 1 if any check fails.
Usage: speed_drive_check.py <ego_speed> <ego_stop_x> <suv_speed> <suv_stop_odom_x> <nosuv_root> <run_dir> <suv|nosuv>
"""
import os, re, subprocess, sys
import numpy as np

ego, es, suv, ss, nroot, d, mode = sys.argv[1:8]
log = open(os.path.join(d, 'launch.log')).read()
bad, msg = [], []
started = dict((k, (float(a), float(b))) for k, a, b in re.findall(r'(Ego vehicle|Crossing vehicle) driver started: ([\d.]+) m/s until (?:world|odom) x >= ([\d.]+)', log))
if started.get('Ego vehicle') != (float(ego), float(es)):
    bad.append(f'ego driver {started.get("Ego vehicle")}')
if mode == 'suv' and started.get('Crossing vehicle') != (float(suv), float(ss)):
    bad.append(f'SUV driver {started.get("Crossing vehicle")}')
here = os.path.dirname(os.path.abspath(__file__))
if not os.path.exists(os.path.join(d, 'extract', 'scans.npz')):
    with open(os.path.join(d, 'extract.log'), 'w') as f:
        subprocess.run([sys.executable, os.path.join(here, 'drift_extract.py'), d], stdout=f, stderr=subprocess.STDOUT)
n = int(np.load(os.path.join(d, 'extract', 'scans.npz'))['band'].sum())
msg.append(f'SUV-band {n}')
if (mode == 'nosuv' and n != 0) or (mode == 'suv' and n < 100):
    bad.append(f'SUV-band returns {n}')
if mode == 'suv':
    seed = re.match(r's(\d+)_', os.path.basename(os.path.normpath(d))).group(1)
    p = os.path.join(nroot, f's{seed}_nosuv')
    if not os.path.exists(os.path.join(p, 'bag')):
        bad.append(f'no NO-SUV drive {p}')
    else:
        o = subprocess.run([sys.executable, os.path.join(here, 'seed_imu_check.py'), f'suv={d}', f'nosuv={p}'],
                           capture_output=True, text=True).stdout
        open(os.path.join(d, 'seed_imu.txt'), 'w').write(o)
        g = re.search(r'leading bit-identical samples (\d+)', o)
        lead = int(g.group(1)) if g else -1
        msg.append(f'IMU leading {lead}')
        if lead < 1:
            bad.append(f'IMU leading {lead}')
        dr = [re.search(r'scale error ([-+\d.]+) %, steering bias ([-+\d.]+) deg', open(os.path.join(x, 'launch.log')).read()) for x in (d, p)]
        if not all(dr) or dr[0].groups() != dr[1].groups():
            bad.append('drawn wheel errors differ')
print('; '.join(msg) + (' | FAILED: ' + ', '.join(bad) if bad else ' | post-check ok'))
sys.exit(1 if bad else 0)
