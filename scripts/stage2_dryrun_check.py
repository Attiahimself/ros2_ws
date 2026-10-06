#!/usr/bin/env python3
"""Checks one stage2_record_pass.sh recording against the clearances the Stage 2 plan relies on.
From the logged true poses (<run_dir>/gt_pose.csv, stage2_gt_pose_logger.py):
  - the true-pose log's coverage and rate, and the SUV's start pose after set_pose
  - wall clearance of both vehicles: inner wall faces x = +-10.0 vs the footprint corner nearest
    to them, minimum over the whole recording
  - SUV lateral drift: max |y - y0| and max |yaw - pi| over the pass
  - minimum distance between the SUV footprint and each parked box, the north wall face (y 1.65),
    and the ego footprint
  - true pose vs odometry: SUV world pose from wheel odometry (x0 - odom x, y0 - odom y, pi + odom yaw)
    vs true pose; ego /odom_combined (frame_id odom_combined) vs true pose
Footprint (both vehicles, base_link frame, collision boxes incl. wheels): x -0.0625..0.3812, y +-0.181.
Usage: stage2_dryrun_check.py <run_dir>
"""
import bisect, collections, json, math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

Quat = collections.namedtuple('Quat', 'x y z w')
FP = [(-0.0625, -0.181), (0.3812, -0.181), (0.3812, 0.181), (-0.0625, 0.181)]
BOXES = {f'parked_box_{i + 1}': (cx - 0.3, cx + 0.3, cy - 0.15, cy + 0.15)
         for i, (cx, cy) in enumerate([(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)])}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def corners(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in FP]


def interp(rows, ts, t):
    """Odometry row linearly interpolated to stamp t (x, y, yaw), plus the gap to the nearest sample."""
    k = bisect.bisect_left(ts, t)
    if k == 0 or k == len(ts):
        r = rows[min(k, len(ts) - 1)]
        return r[1], r[2], r[3], abs(r[0] - t)
    a, b = rows[k - 1], rows[k]
    f = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * wrap(b[3] - a[3]),
            min(t - a[0], b[0] - t))


def seg_pt(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def inside(p, poly):
    sgn = [((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])) for a, b in zip(poly, poly[1:] + poly[:1])]
    return all(s >= 0 for s in sgn) or all(s <= 0 for s in sgn)


def poly_dist(P, Q):
    """Distance between two convex polygons (0 if they overlap)."""
    if any(inside(p, Q) for p in P) or any(inside(q, P) for q in Q):
        return 0.0
    return min(min(seg_pt(p, a, b) for p in P for a, b in zip(Q, Q[1:] + Q[:1])),
               min(seg_pt(q, a, b) for q in Q for a, b in zip(P, P[1:] + P[:1])))


def box_poly(b):
    x1, x2, y1, y2 = b
    return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]


def main():
    d = sys.argv[1]
    prm = json.load(open(f'{d}/params.json'))
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=f'{d}/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/crossing_vehicle/odom', '/odom_combined']))
    gt = {'crossing_vehicle': [], 'roboworks': []}
    for line in open(f'{d}/gt_pose.csv').readlines()[1:]:
        t, nm, x, y, z, qx, qy, qz, qw = line.strip().split(',')
        gt[nm].append((float(t), float(x), float(y), float(z), yaw_of(Quat(*map(float, (qx, qy, qz, qw))))))
    so, eo = [], []
    while rd.has_next():
        topic, data, _ = rd.read_next()
        m = deserialize_message(data, Odometry)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose.position
        row = (t, p.x, p.y, yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x)
        if topic == '/crossing_vehicle/odom':
            so.append(row)
        elif m.header.frame_id == 'odom_combined':
            eo.append(row)

    print(f'== {d}')
    print(f'params: {json.dumps(prm)}')
    print('gt_pose.csv:')
    for k, v in gt.items():
        if v:
            dt = [b[0] - a[0] for a, b in zip(v, v[1:])]
            print(f'   {k}: {len(v)} poses, {v[0][0]:.3f}..{v[-1][0]:.3f} s, median dt {sorted(dt)[len(dt) // 2] * 1e3:.1f} ms')
        else:
            print(f'   {k}: NO POSES')
    ego = gt['roboworks']
    suv = gt['crossing_vehicle']

    if ego:
        e_front = max(max(c[0] for c in corners(x, y, w)) for _, x, y, _, w in ego)
        print(f'ego  wall clearance (east face x 10.0 - max footprint x): {10.0 - e_front:.3f} m;'
              f' final true pose x {ego[-1][1]:.3f} y {ego[-1][2]:+.4f} yaw {math.degrees(ego[-1][4]):+.2f} deg;'
              f' max |y + 0.8| {max(abs(r[2] + 0.8) for r in ego) * 1e3:.1f} mm')
    if prm['mode'] == 'suv' and suv:
        x0, y0 = prm['suv_x0'], prm['suv_y0']
        # set_pose arrives ~1 s into the sim: before that the SUV stands at its spawn pose (9, 0.8)
        t_set = next(r[0] for r in suv if abs(r[1] - x0) < 0.01 and abs(r[2] - y0) < 1e-3)
        print(f'SUV  requested start pose first seen at {t_set:.3f} s sim'
              f' ({sum(r[0] < t_set for r in suv)} earlier poses at the spawn pose; excluded below)')
        suv = [r for r in suv if r[0] >= t_set]
        moving = [r for r in suv if abs(r[1] - suv[0][1]) > 1e-3]
        t_move = moving[0][0] if moving else float('nan')
        pre = [r for r in suv if r[0] < t_move] or suv[:1]
        print(f'SUV  spawn pose ({gt["crossing_vehicle"][0][0]:.3f} s): x {gt["crossing_vehicle"][0][1]:.4f}'
              f' y {gt["crossing_vehicle"][0][2]:.4f} yaw {math.degrees(gt["crossing_vehicle"][0][4]):.2f} deg')
        print(f'SUV  last pose before moving ({pre[-1][0]:.3f} s, starts at {t_move:.3f} s): x {pre[-1][1]:.4f}'
              f' y {pre[-1][2]:.4f} z {pre[-1][3]:.4f} yaw {math.degrees(pre[-1][4]):.2f} deg'
              f'  (requested x {x0} y {y0} z 0.0625 yaw 180)')
        s_back = min(min(c[0] for c in corners(x, y, w)) for _, x, y, _, w in suv)
        print(f'SUV  wall clearance (min footprint x - west face x -10.0): {s_back + 10.0:.3f} m;'
              f' final true pose x {suv[-1][1]:.3f} y {suv[-1][2]:.4f}')
        ys = [r[2] for r in moving] or [suv[0][2]]
        print(f'SUV  lateral drift over the pass: max |y - y0| {max(abs(y - y0) for y in ys) * 1e3:.3f} mm'
              f' (y range {min(ys):.4f}..{max(ys):.4f}); max |yaw - 180| {max(abs(math.degrees(wrap(r[4] - math.pi))) for r in suv):.3f} deg;'
              f' max z {max(r[3] for r in suv):.4f} min z {min(r[3] for r in suv):.4f}')
        for nm, b in BOXES.items():
            dist = min(poly_dist(corners(x, y, w), box_poly(b)) for _, x, y, _, w in suv)
            print(f'SUV  min distance to {nm} (centre {(b[0] + b[1]) / 2:+.0f}, {(b[2] + b[3]) / 2:+.1f}): {dist:.3f} m')
        print(f'SUV  min distance to the north wall face (y 1.65): '
              f'{min(1.65 - max(c[1] for c in corners(x, y, w)) for _, x, y, _, w in suv):.3f} m')
        if ego:
            et = [r[0] for r in ego]
            md = []
            for t, x, y, _, w in suv:
                k = min(bisect.bisect_left(et, t), len(et) - 1)
                md.append(poly_dist(corners(x, y, w), corners(ego[k][1], ego[k][2], ego[k][4])))
            print(f'SUV  min distance to the ego footprint: {min(md):.3f} m')
        # wheel odometry -> world vs truth
        st = [r[0] for r in so]
        err = []
        for t, x, y, _, w in suv:
            if not st or t < st[0] or t > st[-1]:
                continue
            ix, iy, iw, gap = interp(so, st, t)
            err.append((t, (x0 - ix) - x, (y0 - iy) - y, math.degrees(wrap(math.pi + iw - w)), gap))
        if err:
            mx = max(err, key=lambda e: abs(e[1]))
            print(f'SUV  odometry vs truth over {len(err)} poses (odom interpolated, max gap to a sample {max(e[4] for e in err) * 1e3:.1f} ms):'
                  f' max |dx| {abs(mx[1]) * 1e3:.3f} mm (t {mx[0]:.2f}), max |dy| {max(abs(e[2]) for e in err) * 1e3:.3f} mm,'
                  f' max |dyaw| {max(abs(e[3]) for e in err):.3f} deg; final dx {err[-1][1] * 1e3:+.1f} mm dy {err[-1][2] * 1e3:+.1f} mm')
        print(f'SUV  wheel odometry final x {so[-1][1]:.4f} (stop_odom_x {prm["suv_stop_odom_x"]}), max speed'
              f' {max(r[4] for r in so):.4f} m/s')
    if ego and eo:
        et = [r[0] for r in eo]
        err = []
        for t, x, y, _, w in ego:
            if t < et[0] or t > et[-1]:
                continue
            ix, iy, iw, gap = interp(eo, et, t)
            err.append((abs(ix - x), abs(iy - y), abs(math.degrees(wrap(iw - w))), gap))
        print(f'ego  /odom_combined vs truth over {len(err)} poses (interpolated, max gap to a sample {max(e[3] for e in err) * 1e3:.1f} ms):'
              f' max |dx| {max(e[0] for e in err) * 1e3:.3f} mm, max |dy| {max(e[1] for e in err) * 1e3:.3f} mm,'
              f' max |dyaw| {max(e[2] for e in err):.3f} deg; max speed {max(r[4] for r in eo):.4f} m/s'
              f' (stop_x {prm["ego_stop_x"]})')


if __name__ == '__main__':
    main()
