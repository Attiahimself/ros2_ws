#!/usr/bin/env python3
"""Single-LiDAR check over one recorded drive (LD19-class sensor, laser = base_link + (0.17, 0, 0.09)).
ROS 2 Humble system Python. The true poses are used only to compute the EXPECTED ranges (scoring):
  ego  : /odom_combined, frame_id odom_combined, interpolated to each scan stamp
  SUV  : /crossing_vehicle/odom (exact in this sim, spawn (9, 0.8, yaw pi): world = 9 - x, 0.8 - y, pi + yaw)
Per scan: header rate, beam count, angle_min / max / increment, first-last angular separation (wrap-around).
Per beam, against a 2D ray cast of the world (walls, parked boxes, SUV visual-mesh footprint) within range_max:
  match   |measured - expected| <= 0.10 m
  gap     a hit expected, no return
  extra   a return where nothing is expected, or > 0.10 m short of the expected hit;
          self-hit if < 0.30 m (the sensor's own body would be closer than any world object)
  long    > 0.10 m beyond the expected hit; split into GRAZING (incidence on the hit surface < 15 deg: the known GPU
          depth-rendering effect) and other; on the SUV the visual footprint is larger than its cross-section at the
          scan height, so SUV beams are reported separately
Noise: residual measured - expected over the matched beams (mean, sd, robust sd = 1.4826 x MAD; the sensor's
configured noise is sd 0.02 m).
SUV visibility: returns within the SUV footprint + 0.15 m, by the SUV's bearing from the ego (ahead |b| < 45 deg,
beside 45-135, behind > 135) while its nearest footprint point is within range_max.
Usage: stage2_check_lidar.py <run_dir>
"""
import math, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

d = sys.argv[1]
MX, MY = 0.17, 0.0
RECTS = [(-10.05, 10.05, 1.65, 1.75), (-10.05, 10.05, -1.75, -1.65), (-10.1, -10.0, -1.75, 1.75), (10.0, 10.1, -1.75, 1.75)]
RECTS += [(cx - 0.3, cx + 0.3, cy - 0.15, cy + 0.15) for cx, cy in [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]]
FX, FY = (-0.2036, 0.2147), (-0.1057, 0.1113)
yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=os.path.join(d, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/odom_combined', '/crossing_vehicle/odom']))
scans, ego, suv = [], [], []
while r.has_next():
    topic, data, _ = r.read_next()
    if topic == '/scan':
        scans.append(deserialize_message(data, LaserScan))
    else:
        m = deserialize_message(data, Odometry); p = m.pose.pose
        if topic == '/odom_combined' and m.header.frame_id == 'odom_combined':
            ego.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
        elif topic == '/crossing_vehicle/odom':
            suv.append((st(m.header), 9 - p.position.x, 0.8 - p.position.y, math.pi + yaw_of(p.orientation)))
ego, suv = np.array(ego), np.array(suv)
ip = lambda tab, t: tuple(np.interp(t, tab[:, 0], tab[:, j]) for j in (1, 2)) + (np.interp(t, tab[:, 0], np.unwrap(tab[:, 3])),)


def suv_poly(s):
    x, y, w = s
    return [(x + a * math.cos(w) - b * math.sin(w), y + a * math.sin(w) + b * math.cos(w))
            for a, b in ((FX[0], FY[0]), (FX[1], FY[0]), (FX[1], FY[1]), (FX[0], FY[1]))]


def ray_rect(o, dvec, rect):
    x1, x2, y1, y2 = rect
    tmin, tmax, ax = 0.0, np.inf, None
    for k, (oo, dd, lo, hi) in enumerate(((o[0], dvec[0], x1, x2), (o[1], dvec[1], y1, y2))):
        if abs(dd) < 1e-12:
            if oo < lo or oo > hi:
                return np.inf, None
        else:
            t1, t2 = (lo - oo) / dd, (hi - oo) / dd
            if min(t1, t2) > tmin:
                tmin, ax = min(t1, t2), k
            tmax = min(tmax, max(t1, t2))
    return (tmin, ax) if tmin <= tmax and tmin > 0 else (np.inf, None)


def ray_poly(o, dvec, poly):
    best, nrm = np.inf, None
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
        ex, ey = bx - ax, by - ay
        den = dvec[0] * ey - dvec[1] * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - o[0]) * ey - (ay - o[1]) * ex) / den
        u = ((ax - o[0]) * dvec[1] - (ay - o[1]) * dvec[0]) / den
        if t > 0 and 0 <= u <= 1 and t < best:
            best, nrm = t, (-ey, ex)
    return best, nrm


stamps = np.array([st(s.header) for s in scans])
n_beams = {len(s.ranges) for s in scans}
s0 = scans[0]
print(f'/scan: {len(scans)} messages over {stamps[-1] - stamps[0]:.1f} s sim -> {(len(scans) - 1) / (stamps[-1] - stamps[0]):.3f} Hz; '
      f'frame {s0.header.frame_id!r}; beams per scan {n_beams}; angle_min {math.degrees(s0.angle_min):.4f} deg, angle_max '
      f'{math.degrees(s0.angle_max):.4f} deg, increment {math.degrees(s0.angle_increment):.4f} deg, first-last separation '
      f'{math.degrees((s0.angle_max - s0.angle_min) % (2 * math.pi)):.4f} deg (a duplicate would show 0), range {s0.range_min}..{s0.range_max}')
tot = dict(beams=0, valid=0, exp=0, match=0, gap=0, extra=0, selfhit=0, nothing=0, short=0, long_graze=0, long_suv=0, long_other=0, short_graze=0)
suv_vis = {'ahead': [0, 0], 'beside': [0, 0], 'behind': [0, 0]}
examples = {'extra': [], 'long_other': [], 'gap': []}
resid = []
for s in scans:
    t = st(s.header)
    if t < ego[0, 0] or t > ego[-1, 0]:
        continue
    ex, ey, ew = ip(ego, t)
    o = (ex + MX * math.cos(ew) - MY * math.sin(ew), ey + MX * math.sin(ew) + MY * math.cos(ew))
    sp = ip(suv, t) if len(suv) and suv[0, 0] <= t <= suv[-1, 0] else None
    poly = suv_poly(sp) if sp else None
    R = np.array(s.ranges)
    ang = s.angle_min + s.angle_increment * np.arange(len(R))
    valid = np.isfinite(R) & (R >= s.range_min) & (R <= s.range_max)
    n_suv = 0
    for k, a in enumerate(ang):
        dvec = (math.cos(ew + a), math.sin(ew + a))
        best, inc, is_suv = np.inf, 90.0, False
        for rect in RECTS:
            tt, axis = ray_rect(o, dvec, rect)
            if tt < best:
                best, is_suv = tt, False
                inc = math.degrees(math.asin(min(1.0, abs(dvec[axis])))) if axis is not None else 90.0
        if poly:
            tt, nrm = ray_poly(o, dvec, poly)
            if tt < best:
                best, is_suv = tt, True
                nn = math.hypot(*nrm)
                inc = 90 - math.degrees(math.acos(min(1.0, abs((dvec[0] * nrm[0] + dvec[1] * nrm[1]) / nn))))
        exp = best if best <= s.range_max else np.inf
        tot['beams'] += 1; tot['exp'] += int(np.isfinite(exp))
        if valid[k]:
            tot['valid'] += 1
            m = R[k]
            px, py = o[0] + m * dvec[0], o[1] + m * dvec[1]
            if poly:
                dx, dy = px - sp[0], py - sp[1]
                lx = dx * math.cos(sp[2]) + dy * math.sin(sp[2]); ly = -dx * math.sin(sp[2]) + dy * math.cos(sp[2])
                if FX[0] - 0.15 <= lx <= FX[1] + 0.15 and FY[0] - 0.15 <= ly <= FY[1] + 0.15:
                    n_suv += 1
            if m < 0.30:
                tot['selfhit'] += 1; tot['extra'] += 1
                examples['extra'].append((t, math.degrees(a), m, exp, 'SELF'))
            elif not np.isfinite(exp):
                tot['extra'] += 1; tot['nothing'] += 1; examples['extra'].append((t, math.degrees(a), m, exp, f'nothing expected'))
            elif abs(m - exp) <= 0.10:
                tot['match'] += 1
                resid.append(m - exp)
            elif m < exp - 0.10:
                if inc < 15:
                    tot['short_graze'] += 1
                else:
                    tot['extra'] += 1; tot['short'] += 1; examples['extra'].append((t, math.degrees(a), m, exp, f'short, incidence {inc:.1f}'))
            else:
                if is_suv:
                    tot['long_suv'] += 1
                elif inc < 15:
                    tot['long_graze'] += 1
                else:
                    tot['long_other'] += 1; examples['long_other'].append((t, math.degrees(a), m, exp, f'incidence {inc:.1f}'))
        elif np.isfinite(exp):
            tot['gap'] += 1; examples['gap'].append((t, math.degrees(a), np.inf, exp, ''))
    if sp:
        b = math.degrees(abs(((math.atan2(sp[1] - ey, sp[0] - ex) - ew) + math.pi) % (2 * math.pi) - math.pi))
        dmin = min(math.hypot(px - o[0], py - o[1]) for px, py in poly)
        if dmin <= s.range_max:
            cls = 'ahead' if b < 45 else ('beside' if b < 135 else 'behind')
            suv_vis[cls][0] += 1; suv_vis[cls][1] += int(n_suv > 0)
short_d = []
print(f'beams compared {tot["beams"]}: valid returns {tot["valid"]}, expected hits within range {tot["exp"]}; match {tot["match"]}, '
      f'gap {tot["gap"]}, extra {tot["extra"]} (self-hits < 0.30 m: {tot["selfhit"]}; returns where NOTHING is expected, i.e. ground / phantom hits: {tot["nothing"]}; short of the expected hit: {tot["short"]}), long: SUV {tot["long_suv"]}, grazing '
      f'{tot["long_graze"]}, other {tot["long_other"]}; short at grazing incidence {tot["short_graze"]}')
rs = np.array(resid)
print(f'noise, matched beams (n {len(rs)}): residual mean {rs.mean():+.5f} m, sd {rs.std(ddof=1):.5f} m, robust sd '
      f'{1.4826 * np.median(np.abs(rs - np.median(rs))):.5f} m; match share of valid returns {100 * tot["match"] / tot["valid"]:.2f}%')
print('SUV visible (scans with >= 1 return on the SUV footprint + 0.15 m / scans with the SUV within range): ' +
      ', '.join(f'{k} {v[1]}/{v[0]}' for k, v in suv_vis.items()))
for k, lst in examples.items():
    print(f'{k}: {len(lst)} beams' + ''.join(f'\n   t {e[0]:.2f} s, beam {e[1]:+.1f} deg: measured {e[2]:.3f}, expected {e[3]:.3f} {e[4]}' for e in lst[:10]))
