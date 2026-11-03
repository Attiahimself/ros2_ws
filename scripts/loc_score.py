#!/usr/bin/env python3
"""Localization and ghost-cell scoring for the realistic stack (single LD19 LiDAR, wheel + IMU EKF, SLAM on odom).
ROS 2 Humble system Python. Importable (load / score) and a CLI that prints one line block per source.

Source: a replay log (<dir>/replay.npz from drift_replay_logger.py) or a live drive (<run_dir>/bag, read directly).
  C(t)  slam_map -> odom (SLAM Toolbox), O(t) odom -> base_link (EKF), G(t) true pose (/odom_combined, frame_id
        odom_combined: scoring only). Repeated stamps keep the LAST value; x, y and unwrapped yaw are linearly
        interpolated at the true-pose stamps, the last value held after the last stamp (tf2 semantics).
  SLAM  E = C o O, SLAM's estimate of base_link. Old perfect-odometry logs (slam_map -> odom_combined) use E = C o G,
        which is drift_analyze.py drift() unchanged.
  alignment A = G(t0) o E(t0)^-1 at t0 = the first true-pose stamp at or after the first C stamp; E' = A o E.
  window t0 .. t_stop + 5 s, t_stop = first true-pose stamp with x > 7 and |vx| < 1 mm/s (ego stopped).
  error  |xy(E') - xy(G)|: RMS (main metric), final (last sample), max; heading error wrap(yaw(E') - yaw(G)): final,
        max |.|. Signed along-track error: (xy(E') - xy(G)) along the true heading, + = the estimate is ahead of the truth:
        final, mean. Per-sample series t, e, at in the slam dict.
  EKF   O alone, aligned at its first sample, window first O stamp .. t_stop + 5 s (stage1_check_ekf_slam.py).
  scans processed: /pose messages SLAM Toolbox published (one per processed scan; replay or live bag).
GHOST CELLS: every /map. SLAM's map is in slam_map, whose origin is the EKF's start pose, not the world origin, so
  every occupied (>= 65) cell centre is mapped into world coordinates with the same alignment A before the SUV-lane
  test y 0.5..1.1, -9.8 < x < 9.8. Per source: count per map (map time = /clock at receipt for replays, header stamp
  for live bags), peak, ghost-seconds = sum of count x time to the next map, first ghost, lane clear (first map
  after which the lane stays 0), lane_x = world x of the lane cells per map. Geometry check of the same transform: share of the final map's occupied cells
  within 0.10 m of a known static surface (walls, parked boxes).
Usage: loc_score.py <replay.npz | run_dir> [...]
"""
import math, os, sys
import numpy as np

RECTS = [(-10.05, 10.05, 1.65, 1.75), (-10.05, 10.05, -1.75, -1.65), (-10.1, -10.0, -1.75, 1.75), (10.0, 10.1, -1.75, 1.75)]
RECTS += [(cx - 0.3, cx + 0.3, cy - 0.15, cy + 0.15) for cx, cy in [(-6, 1.5), (-2, -1.5), (3, 1.5), (7, -1.5)]]


# GHOST_LANE="ymin ymax" (environment, 2026-11-03 same-direction pilot: the ego's own lane) moves the lane test; unset: 0.5..1.1
LANE_Y = tuple(float(v) for v in os.environ['GHOST_LANE'].split()) if os.environ.get('GHOST_LANE') else (0.5, 1.1)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    return (a[0] + np.cos(a[2]) * b[0] - np.sin(a[2]) * b[1], a[1] + np.sin(a[2]) * b[0] + np.cos(a[2]) * b[1], a[2] + b[2])


def inverse(a):
    x, y, w = a
    return (-np.cos(w) * x - np.sin(w) * y, np.sin(w) * x - np.cos(w) * y, -w)


def _last_per_stamp(a):
    a = a[np.argsort(a[:, 0], kind='stable')]
    rev = a[::-1]
    _, keep = np.unique(rev[:, 0], return_index=True)
    return rev[keep]


def _interp(tab, t, cols):
    return tuple(np.interp(t, tab[:, 0], np.unwrap(tab[:, c]) if k == 2 else tab[:, c]) for k, c in enumerate(cols))


def load(src):
    """dict: slam (stamp, x, y, yaw), child, odom_bl (stamp, x, y, yaw), gt (stamp, x, y, yaw, vx), poses, maps
    [(time, height, width, ox, oy, res, int8 data)]"""
    if src.endswith('.npz'):
        z = np.load(src)
        sl = z['slam']
        d = dict(slam=sl[:, [0, 2, 3, 4]] if len(sl) else np.zeros((0, 4)),
                 child=str(z['slam_child']) if 'slam_child' in z.files else 'odom_combined',
                 odom_bl=z['odom_bl'] if 'odom_bl' in z.files and len(z['odom_bl']) else np.zeros((0, 4)),
                 gt=z['gt'], poses=len(z['pose']) if 'pose' in z.files else None, scans_rx=len(z['scan']), maps=[])
        if 'maps_clock' in z.files:
            off = 0
            for clk, (h, w), (ox, oy) in zip(z['maps_clock'], z['maps_shape'], z['maps_origin']):
                d['maps'].append((float(clk), int(h), int(w), float(ox), float(oy), 0.05, z['maps_data'][off:off + h * w]))
                off += h * w
        elif 'map_data' in z.files:
            g = z['map_data']
            d['maps'].append((float(z['map_rx'][-1, 0]), g.shape[0], g.shape[1], float(z['map_origin'][0]),
                              float(z['map_origin'][1]), float(z['map_res']), g.ravel()))
        return d
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import OccupancyGrid, Odometry
    from tf2_msgs.msg import TFMessage
    yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=os.path.join(src, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/odom_combined', '/pose', '/map']))
    sl, ob, gt, maps, poses = [], [], [], [], 0
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/tf':
            for t in deserialize_message(data, TFMessage).transforms:
                tr = t.transform
                row = (st(t.header), tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
                if t.header.frame_id == 'slam_map' and t.child_frame_id == 'odom':
                    sl.append(row)
                elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                    ob.append(row)
        elif topic == '/odom_combined':
            m = deserialize_message(data, Odometry)
            if m.header.frame_id == 'odom_combined':
                p = m.pose.pose
                gt.append((st(m.header), p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x))
        elif topic == '/pose':
            poses += 1
        elif topic == '/map':
            m = deserialize_message(data, OccupancyGrid)
            maps.append((st(m.header), m.info.height, m.info.width, m.info.origin.position.x, m.info.origin.position.y,
                         m.info.resolution, np.array(m.data, dtype=np.int8)))
    return dict(slam=np.array(sl), child='odom', odom_bl=np.array(ob), gt=np.array(gt), poses=poses, scans_rx=None, maps=maps)


def score(d):
    gt = _last_per_stamp(d['gt'])
    t = gt[:, 0]
    moving = (gt[:, 1] > 7.0) & (np.abs(gt[:, 4]) < 1e-3)
    t_stop = t[np.argmax(moving)] if moving.any() else float('nan')
    out = dict(t_stop=t_stop, poses=d['poses'], scans_rx=d['scans_rx'], child=d['child'])

    def errors(E, G):
        A = compose(tuple(x[0] for x in G), inverse(tuple(e[0] for e in E)))
        Ea = compose(A, E)
        e = np.hypot(Ea[0] - G[0], Ea[1] - G[1])
        h = np.degrees(wrap(Ea[2] - G[2]))
        at = (Ea[0] - G[0]) * np.cos(G[2]) + (Ea[1] - G[1]) * np.sin(G[2])
        return A, dict(rms=float(np.sqrt(np.mean(e ** 2))), final=float(e[-1]), max=float(e.max()),
                       hfinal=float(h[-1]), hmax=float(np.abs(h).max()), n=len(e),
                       atfinal=float(at[-1]), atmean=float(at.mean()), e=e, at=at)

    if len(d['slam']):
        sl = _last_per_stamp(d['slam'])
        sel = (t >= sl[0, 0]) & (t <= t_stop + 5.0)
        g = gt[sel]
        tt = g[:, 0]
        G = (g[:, 1], g[:, 2], g[:, 3])
        C = _interp(sl, tt, (1, 2, 3))
        if d['child'] == 'odom':
            ob = _last_per_stamp(d['odom_bl'])
            E = compose(C, _interp(ob, tt, (1, 2, 3)))
        else:
            E = compose(C, G)
        A, s = errors(E, G)
        s.update(t=tt, t0=float(tt[0]), t_end=float(tt[-1]), held=int(np.sum(tt > sl[-1, 0])), c_last=tuple(sl[-1, 1:]))
        out['slam'], out['A'] = s, A
    if len(d['odom_bl']):
        ob = _last_per_stamp(d['odom_bl'])
        sel = (t >= ob[0, 0]) & (t <= min(t_stop + 5.0, ob[-1, 0]))
        g = gt[sel]
        _, s = errors(_interp(ob, g[:, 0], (1, 2, 3)), (g[:, 1], g[:, 2], g[:, 3]))
        out['ekf'] = s
    if d['maps'] and 'A' in out:
        ax, ay, aw = (float(v) for v in out['A'])
        ser, lane_x = [], []
        for k, (tm, h, w, ox, oy, res, data) in enumerate(d['maps']):
            gg = np.asarray(data).reshape(h, w).astype(int)
            ys, xs = np.nonzero(gg >= 65)
            mx, my = ox + (xs + 0.5) * res, oy + (ys + 0.5) * res
            wx, wy = ax + np.cos(aw) * mx - np.sin(aw) * my, ay + np.sin(aw) * mx + np.cos(aw) * my
            lane = (wy >= LANE_Y[0]) & (wy <= LANE_Y[1]) & (wx > -9.8) & (wx < 9.8)
            ser.append((tm, int(lane.sum())))
            lane_x.append(wx[lane])
            if k == len(d['maps']) - 1:
                dist = np.min([np.hypot(np.maximum(np.maximum(r[0] - wx, wx - r[1]), 0),
                                        np.maximum(np.maximum(r[2] - wy, wy - r[3]), 0)) for r in RECTS], axis=0)
                out['final_map_occ'] = len(wx)
                out['final_map_on_static'] = int(np.sum(dist <= 0.10))
        tm = np.array([a for a, _ in ser]); n = np.array([b for _, b in ser])
        dt = np.diff(np.append(tm, tm[-1]))
        nz = np.nonzero(n)[0]
        out['ghost'] = dict(series=ser, lane_x=lane_x, nmaps=len(ser), dtmed=float(np.median(np.diff(tm))) if len(tm) > 1 else float('nan'),
                            peak=int(n.max()), gs=float(np.sum(n * dt)),
                            t_first=float(tm[nz[0]]) if len(nz) else float('nan'),
                            t_clear=(float(tm[nz[-1] + 1]) if nz[-1] + 1 < len(tm) else float('nan')) if len(nz) else float('nan'))
    return out


def report(name, o):
    lines = [f'{name}']
    if 'slam' in o:
        s = o['slam']
        lines.append(f'  SLAM ({o["child"]} chain) over {s["t_end"] - s["t0"]:.1f} s ({s["n"]} true-pose samples, {s["held"]} after the '
                     f'last SLAM stamp): RMS {s["rms"]:.4f} m, final {s["final"]:.4f} m, max {s["max"]:.4f} m | heading final '
                     f'{s["hfinal"]:+.3f} deg, max |.| {s["hmax"]:.3f} deg | t_stop {o["t_stop"]:.2f} s')
    else:
        lines.append('  SLAM: no slam_map transform')
    if 'ekf' in o:
        s = o['ekf']
        lines.append(f'  EKF  ({s["n"]} samples): RMS {s["rms"]:.4f} m, final {s["final"]:.4f} m, max {s["max"]:.4f} m | heading final '
                     f'{s["hfinal"]:+.3f} deg, max |.| {s["hmax"]:.3f} deg')
    lines.append(f'  scans processed by SLAM (/pose): {o["poses"]}' + (f'; /scan received {o["scans_rx"]}' if o['scans_rx'] is not None else ''))
    if 'ghost' in o:
        g = o['ghost']
        lines.append(f'  ghosts: {g["nmaps"]} maps (median interval {g["dtmed"]:.2f} s), peak {g["peak"]}, ghost-s {g["gs"]:.1f}, first '
                     f'{g["t_first"]:.2f} s, lane clear {g["t_clear"]:.2f} s | final map: {o["final_map_on_static"]}/{o["final_map_occ"]} '
                     f'occupied cells within 0.10 m of a static surface (world via A = ({o["A"][0]:+.4f}, {o["A"][1]:+.4f}, '
                     f'{math.degrees(o["A"][2]):+.3f} deg))')
        lines.append('    ' + (' '.join(f'{a:.1f}:{b}' for a, b in g['series'] if b) or '(no ghost cells in any map)'))
    return '\n'.join(lines)


if __name__ == '__main__':
    for src in sys.argv[1:]:
        print(report(src, score(load(src))))
