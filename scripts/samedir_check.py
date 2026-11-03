#!/usr/bin/env python3
"""Drive check of the same-direction pilot (2026-11-03): SUV ahead of the ego in the ego's lane, both driving +x.
ROS 2 Humble system Python. Ego: /odom_combined (frame_id odom_combined, true pose). SUV: /crossing_vehicle/odom, its own
odometry from the spawn pose given as <suv_x0> <suv_y0> <suv_yaw0> (launch suv_pose): world = spawn o odom.
Footprint of both vehicles (base_link frame): x -0.0625..0.3812, y +-0.181.
  gap      : SUV rear (x_s - 0.0625) minus ego front (x_e + 0.3812), every true-pose sample; min, at rest, and the full
             2-D footprint gap (both cars' boxes) minimum
  rest     : both still (|v| < 1 mm/s over the last 30 samples); SUV wall clearance = 10.0 - (x_s + 0.3812)
  drift    : max |y - y0| of each car; speed dip after each car's ramp before its stop trigger (contact would show)
  health   : /scan, /tf, /pose counts, segfault lines; stop-trigger lines of both drivers
Usage: samedir_check.py <run_dir> <suv_x0> <suv_y0> <suv_yaw0>
"""
import math, os, re, sys
import numpy as np
import rosbag2_py, yaml
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

d = sys.argv[1]; X0, Y0, W0 = (float(v) for v in sys.argv[2:5])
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
            ego.append((st(m.header), p.position.x, p.position.y))
    else:
        c, s = math.cos(W0), math.sin(W0)
        suv.append((st(m.header), X0 + c * p.position.x - s * p.position.y, Y0 + s * p.position.x + c * p.position.y))
ego, suv = np.array(sorted(ego)), np.array(sorted(suv))
log = open(os.path.join(d, 'launch.log')).read()
trig = re.findall(r'(Ego stop point reached at x = [\d.]+|Crossing vehicle stop point reached at odom x = [\d.]+)', log)
print(f'{os.path.basename(d)}: SUV spawn ({X0}, {Y0}, {W0}); stop-trigger lines {trig}')
if not len(suv):
    print('  no SUV odometry (NO-SUV drive)')
else:
    t = ego[:, 0]; ex, ey = ego[:, 1], ego[:, 2]
    sx = np.interp(t, suv[:, 0], suv[:, 1]); sy = np.interp(t, suv[:, 0], suv[:, 2])
    ok = (t >= suv[0, 0]) & (t <= suv[-1, 0])
    gap = (sx - 0.0625) - (ex + 0.3812)
    gx = np.maximum(np.maximum((sx - 0.0625) - (ex + 0.3812), (ex - 0.0625) - (sx + 0.3812)), 0)
    gy = np.maximum(np.abs(sy - ey) - 0.362, 0)
    g2 = np.hypot(gx, gy)
    i = np.argmin(np.where(ok, gap, np.inf))
    print(f'  gap SUV rear - ego front: start {gap[ok][0]:.3f} m, min {gap[i]:.3f} m at t {t[i]:.2f} s, end {gap[ok][-1]:.3f} m; '
          f'2-D footprint gap min {g2[ok].min():.3f} m; samples with gap <= 0: {int(np.sum(ok & (g2 <= 0)))}')
    ve = np.gradient(ex, t); vs = np.gradient(suv[:, 1], suv[:, 0])
    print(f'  rest at the end: ego {bool(np.all(np.abs(ve[-30:]) < 1e-3))}, SUV {bool(np.all(np.abs(vs[-30:]) < 1e-3))}; ego rest x {ex[-1]:.3f}, '
          f'SUV rest x {suv[-1, 1]:.3f}; SUV wall clearance {10 - (suv[:, 1].max() + 0.3812):.3f} m, ego wall clearance {10 - (ex.max() + 0.3812):.3f} m')
    print(f'  lateral drift: ego {np.abs(ey + 0.8).max():.4f} m, SUV {np.abs(suv[:, 2] - Y0).max():.4f} m; speed max ego {ve.max():.3f}, SUV {vs.max():.3f} m/s')
    for nm, tt, xx, vv in [('ego', t, ex, ve), ('SUV', suv[:, 0], suv[:, 1], vs)]:
        mv = tt[np.argmax(vv > 0.01)]; plat = (tt > mv + 6) & (vv > 0.3)
        print(f'  {nm}: moves at {mv:.2f} s, plateau median {np.median(vv[plat]):.3f} m/s, max dip on the plateau {np.median(vv[plat]) - vv[plat].min():.3f} m/s')
m = yaml.safe_load(open(os.path.join(d, 'bag', 'metadata.yaml')))['rosbag2_bagfile_information']
c = {x['topic_metadata']['name']: x['message_count'] for x in m['topics_with_message_count']}
print(f'  health: /scan {c.get("/scan")}, /tf {c.get("/tf")}, /pose {c.get("/pose")}, /map {c.get("/map")}; segfault {log.count("Segmentation fault")}; '
      f'ego last x {ego[-1, 1]:.3f} at t {ego[-1, 0]:.1f}')
