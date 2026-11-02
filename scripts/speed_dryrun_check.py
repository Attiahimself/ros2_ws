#!/usr/bin/env python3
"""Dry-run check of one speed scenario (recording with stage1_run.sh, launch args ego_speed, ego_stop_x, suv_speed,
suv_stop_odom_x). ROS 2 Humble system Python. Poses: ego /odom_combined (frame_id odom_combined), SUV
/crossing_vehicle/odom (spawn 9, 0.8, yaw pi: world x = 9 - x, y = 0.8 - y; exact in this sim).
Footprint of both vehicles (collision boxes incl. wheels, base_link frame): x -0.0625..0.3812, y +-0.181.
  speeds     : plateau speed (median |vx| from true-pose differences between 40 % and 60 % of the drive to the stop point)
  stops      : time and position of the stop trigger (drivers' log lines), rest position, wall clearance = inner wall face
               x = +-10.0 vs the footprint corner nearest it, minimum over the recording
  contact    : minimum footprint gap between the two vehicles, and vehicle to parked boxes / side walls; maximum lateral
               drift |y - y0|; a contact would also show as a speed drop between the end of the acceleration ramp and the
               stop trigger (max drop reported)
  pass       : SUV level with ego: first time SUV front (x_s - 0.3812) <= ego front (x_e + 0.3812); pass complete: first time
               SUV rear (x_s + 0.0625) <= ego rear (x_e - 0.0625); margin = stop trigger time of each car - pass-complete
               time, in s and in m of that car's travel
  LiDAR      : time the SUV's nearest footprint point is within 12 m of the laser, /scan count in it, SUV-band returns
  health     : /tf and /pose counts, frames saved, EKF and SLAM error (loc_score.py), gz crash lines
Usage: speed_dryrun_check.py <run_dir> <ego_speed> <suv_speed>
"""
import csv, math, os, re, sys
import numpy as np
import rosbag2_py, yaml
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loc_score as L

d, ev, sv = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
BOX = [(cx - 0.3, cx + 0.3, cy - 0.15, cy + 0.15) for cx, cy in [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]]
yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/odom_combined', '/crossing_vehicle/odom']))
ego, suv = [], []
while r.has_next():
    tp, data, _ = r.read_next(); m = deserialize_message(data, Odometry); p = m.pose.pose
    if tp == '/odom_combined':
        if m.header.frame_id == 'odom_combined':
            ego.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
    else:
        suv.append((st(m.header), 9 - p.position.x, 0.8 - p.position.y, math.pi + yaw_of(p.orientation)))
ego, suv = np.array(sorted(ego)), np.array(sorted(suv))
ts = ego[:, 0]
sx = np.interp(ts, suv[:, 0], suv[:, 1]); sy = np.interp(ts, suv[:, 0], suv[:, 2])
log = open(os.path.join(d, 'launch.log')).read()
trig = re.findall(r'\[(?:ego|crossing)_vehicle_driver-\d+\] \[INFO\] \[[\d.]+\] \[(ego|crossing)_vehicle_driver\]: (?:Ego s|Crossing vehicle s)top point reached at (?:odom )?x = ([\d.]+)', log)
started = re.findall(r'(Ego vehicle|Crossing vehicle) driver started: ([\d.]+) m/s until (?:world|odom) x >= ([\d.]+)', log)


def speed(tab, sign):
    v = sign * np.gradient(tab[:, 1], tab[:, 0])
    return v


ve, vs = speed(ego, 1), speed(suv, -1)
# stop trigger from the commanded stop point: first true-pose stamp past it
ess = float(started[[s[0] for s in started].index('Ego vehicle')][2]); sss = float(started[[s[0] for s in started].index('Crossing vehicle')][2])
te_stop = ego[np.argmax(ego[:, 1] >= ess), 0] if (ego[:, 1] >= ess).any() else float('nan')
s_odom = 9 - suv[:, 1]
ts_stop = suv[np.argmax(s_odom >= sss), 0] if (s_odom >= sss).any() else float('nan')
t_move_e = ego[np.argmax(ego[:, 1] > -8.99), 0]; t_move_s = suv[np.argmax(suv[:, 1] < 8.99), 0]
pe = (ego[:, 0] > t_move_e + 0.4 * (te_stop - t_move_e)) & (ego[:, 0] < t_move_e + 0.6 * (te_stop - t_move_e))
ps = (suv[:, 0] > t_move_s + 0.4 * (ts_stop - t_move_s)) & (suv[:, 0] < t_move_s + 0.6 * (ts_stop - t_move_s))
print(f'{os.path.basename(d)}: commanded ego {ev}, SUV {sv} m/s; drivers logged {started}; stop-trigger lines {trig}')
print(f'  start: ego moves at {t_move_e:.2f} s, SUV at {t_move_s:.2f} s; plateau speed ego {np.median(ve[pe]):.3f}, SUV {np.median(vs[ps]):.3f} m/s')
print(f'  stop trigger: ego {te_stop:.2f} s (x {ess}), SUV {ts_stop:.2f} s (odom {sss}, world {9 - sss:.3f}); last poses ego x {ego[-1, 1]:.3f} (t {ego[-1, 0]:.1f}), SUV x {suv[-1, 1]:.3f} (t {suv[-1, 0]:.1f})')
rest_e = bool(np.all(np.abs(ve[-30:]) < 1e-3)); rest_s = bool(np.all(np.abs(vs[-30:]) < 1e-3))
print(f'  at rest at the end: ego {rest_e}, SUV {rest_s}; wall clearance ego {10 - (ego[:, 1].max() + 0.3812):.3f} m, SUV {(suv[:, 1].min() - 0.3812) + 10:.3f} m (target 0.75)')
# footprint gaps
ex1, ex2 = ego[:, 1] - 0.0625, ego[:, 1] + 0.3812; ey1, ey2 = ego[:, 2] - 0.181, ego[:, 2] + 0.181
sx1, sx2 = sx - 0.3812, sx + 0.0625; sy1, sy2 = sy - 0.181, sy + 0.181
gx = np.maximum(np.maximum(sx1 - ex2, ex1 - sx2), 0); gy = np.maximum(np.maximum(sy1 - ey2, ey1 - sy2), 0)
gap = np.hypot(gx, gy)
vb = [np.min(np.hypot(np.maximum(np.maximum(b[0] - ex2, ex1 - b[1]), 0), np.maximum(np.maximum(b[2] - ey2, ey1 - b[3]), 0))) for b in BOX]
sb = [np.min(np.hypot(np.maximum(np.maximum(b[0] - sx2, sx1 - b[1]), 0), np.maximum(np.maximum(b[2] - sy2, sy1 - b[3]), 0))) for b in BOX]
print(f'  contact: min footprint gap ego-SUV {gap.min():.3f} m at t {ts[np.argmin(gap)]:.2f}; ego to parked boxes min {min(vb):.3f} m, SUV to parked boxes min {min(sb):.3f} m; '
      f'side walls: ego {min(1.65 - ey2.max(), ey1.min() + 1.65):.3f} m, SUV {min(1.65 - sy2.max(), sy1.min() + 1.65):.3f} m; lateral drift ego {np.abs(ego[:, 2] + 0.8).max():.4f}, SUV {np.abs(suv[:, 2] - 0.8).max():.4f} m')
# after the acceleration ramp (the plugins limit acceleration to 0.1 m/s^2: v / 0.1 s) + 1 s
be = (ego[:, 0] > t_move_e + ev / 0.1 + 1) & (ego[:, 0] < te_stop); bs = (suv[:, 0] > t_move_s + sv / 0.1 + 1) & (suv[:, 0] < ts_stop)
print(f'  speed dip before the stop trigger: ego plateau - min {np.median(ve[be]) - ve[be].min():.3f} m/s, SUV {np.median(vs[bs]) - vs[bs].min():.3f} m/s')
lvl = ts[np.argmax(sx1 <= ex2)]; done = ts[np.argmax(sx2 <= ex1)]
xp = np.interp(done, ts, ego[:, 1]); xps = np.interp(done, ts, sx)
print(f'  pass: level {lvl:.2f} s, complete {done:.2f} s (ego x {xp:.2f}, SUV x {xps:.2f}); margin to braking: ego {te_stop - done:.2f} s / {ess - xp:.2f} m, SUV {ts_stop - done:.2f} s / {xps - (9 - sss):.2f} m')
lx = ego[:, 1] + 0.17; dx = np.maximum(np.maximum(sx1 - lx, lx - sx2), 0); dy = np.maximum(np.maximum(sy1 - ego[:, 2], ego[:, 2] - sy2), 0)
inr = np.hypot(dx, dy) <= 12.0
print(f'  SUV within 12 m of the laser: {ts[inr][0]:.2f}..{ts[inr][-1]:.2f} s ({inr.mean() * (ts[-1] - ts[0]):.1f} s of the recording)')
m = yaml.safe_load(open(os.path.join(d, 'bag', 'metadata.yaml')))['rosbag2_bagfile_information']
c = {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}
rows = list(csv.DictReader(open(os.path.join(d, 'frames.csv'))))
sv_ = {k: sum(1 for x in rows if x['cam'] == k and x['saved'] == '1') for k in ('camera_front', 'camera_rear')}
o = L.score(L.load(d))
print(f'  health: /scan {c["/scan"]}, /tf {c["/tf"]}, /pose {c["/pose"]}, /map {c["/map"]}, frames {sv_}; segfault {log.count("Segmentation fault")}, ego stop time (scorer) {o["t_stop"]:.2f} s; '
      f'SLAM RMS {o["slam"]["rms"]:.4f}, final {o["slam"]["final"]:.4f}, heading final {o["slam"]["hfinal"]:+.3f}; EKF RMS {o["ekf"]["rms"]:.4f}')
