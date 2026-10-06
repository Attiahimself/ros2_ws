#!/usr/bin/env python3
"""Per-recording acceptance check for a Stage 2 recording (stage2_record_pass.sh output). Exit 0 = PASS.
Checks (each printed with its measured value; any FAIL fails the recording):
  place     : record.log has "PLACE OK"; suv: the requested start pose (x0 +-1 cm, y0 +-1 mm) appears in
              gt_pose.csv before the SUV moves; nosuv: crossing_vehicle leaves gt_pose.csv before the ego moves
  gt cover  : gt_pose.csv covers the /image_raw span (first pose <= first image + 0.2 s, last >= last image
              - 0.2 s) with no gap > 0.1 s, for the ego and (suv) the SUV
  stopped   : stage2_stop_watch.py reported "all vehicles stopped", and each moving vehicle's true pose moved
              < 1 mm over the last 2 s of the log
  clearance : wall clearance (footprint vs inner wall faces x = +-10.0) >= 0.60 m for both vehicles
              (contact would be <= 0; the dry runs measured 0.711 m at the fastest speeds); suv: footprint
              distance to every parked box and to the ego > 0
  band      : /scan returns put into world coordinates with the ego's true pose that fall in the lane band
              y 0.30..1.10, x -9.8..9.8; suv: > 0, nosuv: == 0. The band holds the SUV's ego-facing side at
              every y0 (y0 - 0.181 = 0.369..0.869). Its upper edge stays 0.15 m below the lowest static
              return: in the five drift no-SUV recordings n1-n5 the parked_box_1 face (y 1.35), seen from
              ~8.7 m, lands as low as y 1.252 after the merged scan's angular error; nothing static below.
Also reported: SUV lateral drift, odometry vs truth (as on the dry runs), returns on the SUV footprint.
Usage: stage2_check_run.py <run_dir>
"""
import bisect, json, math, os, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stage2_dryrun_check import BOXES, Quat, box_poly, corners, interp, poly_dist, wrap, yaw_of  # noqa: E402

BAND_Y, BAND_X = (0.30, 1.10), (-9.8, 9.8)
MIN_CLEAR = 0.60


def main():
    d = sys.argv[1]
    prm = json.load(open(f'{d}/params.json'))
    suv_run = prm['mode'] == 'suv'
    res = []

    def check(name, ok, msg):
        res.append(ok)
        print(f'{"PASS" if ok else "FAIL"}  {name:9s} {msg}')

    gt = {'crossing_vehicle': [], 'roboworks': []}
    for line in open(f'{d}/gt_pose.csv').readlines()[1:]:
        t, nm, x, y, z, qx, qy, qz, qw = line.strip().split(',')
        gt[nm].append((float(t), float(x), float(y), float(z), yaw_of(Quat(*map(float, (qx, qy, qz, qw))))))
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=f'{d}/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/image_raw', '/scan', '/crossing_vehicle/odom']))
    img_t, scans, so = [], [], []
    while rd.has_next():
        topic, data, t_ns = rd.read_next()
        if topic == '/image_raw':
            img_t.append(t_ns * 1e-9)  # recorder receive time, sim clock (--use-sim-time)
        elif topic == '/scan':
            scans.append(deserialize_message(data, LaserScan))
        else:
            m = deserialize_message(data, Odometry)
            so.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                       m.pose.pose.position.y, yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x))
    print(f'== {d}\nparams: {json.dumps(prm)}\nimages {len(img_t)} ({img_t[0]:.2f}..{img_t[-1]:.2f} s), scans {len(scans)}')
    ego = gt['roboworks']
    suv = gt['crossing_vehicle']
    ego_move = next(r[0] for r in ego if abs(r[1] - ego[0][1]) > 1e-3)

    # place
    log = open(f'{d}/record.log').read() if os.path.exists(f'{d}/record.log') else ''
    placed = 'PLACE OK' in log
    if suv_run:
        x0, y0 = prm['suv_x0'], prm['suv_y0']
        t_set = next((r[0] for r in suv if abs(r[1] - x0) < 0.01 and abs(r[2] - y0) < 1e-3), None)
        suv = [r for r in suv if t_set is not None and r[0] >= t_set]
        suv_move = next((r[0] for r in suv if abs(r[1] - suv[0][1]) > 1e-3), None) if suv else None
        check('place', placed and t_set is not None and suv_move is not None and t_set < suv_move,
              f'record.log PLACE OK {placed}; requested pose in gt at {t_set} s, SUV moves at {suv_move} s')
    else:
        last_suv = suv[-1][0] if suv else None
        check('place', placed and (last_suv is None or last_suv < ego_move),
              f'record.log PLACE OK {placed}; last crossing_vehicle pose {last_suv} s, ego moves at {ego_move:.3f} s')

    # gt cover
    def cover(rows, lo):
        ts = [r[0] for r in rows if lo <= r[0] <= img_t[-1]]
        gap = max((b - a for a, b in zip(ts, ts[1:])), default=float('inf'))
        return rows and rows[0][0] <= img_t[0] + 0.2 and rows[-1][0] >= img_t[-1] - 0.2 and gap <= 0.1, gap
    ok, gap = cover(ego, img_t[0])
    msg = f'ego {ego[0][0]:.3f}..{ego[-1][0]:.3f} s, max gap {gap * 1e3:.0f} ms'
    if suv_run:
        raw = gt['crossing_vehicle']
        ok2, gap2 = cover(raw, img_t[0])
        ok = ok and ok2
        msg += f'; SUV {raw[0][0]:.3f}..{raw[-1][0]:.3f} s, max gap {gap2 * 1e3:.0f} ms'
    check('gt cover', ok, msg + f' (images {img_t[0]:.3f}..{img_t[-1]:.3f} s)')

    # stopped
    sw = open(f'{d}/stop_watch.log').read()
    def still(rows):
        tail = [r for r in rows if r[0] >= rows[-1][0] - 2.0]
        return max(math.hypot(r[1] - tail[-1][1], r[2] - tail[-1][2]) for r in tail)
    mv = {'ego': still(ego)}
    if suv_run:
        mv['SUV'] = still(suv)
    check('stopped', 'all vehicles stopped' in sw and all(v < 1e-3 for v in mv.values()),
          'stop watch: ' + ('all vehicles stopped' if 'all vehicles stopped' in sw else 'NO STOP REPORTED')
          + '; motion over last 2 s: ' + ', '.join(f'{k} {v * 1e3:.3f} mm' for k, v in mv.items()))

    # clearance
    ce = 10.0 - max(max(c[0] for c in corners(x, y, w)) for _, x, y, _, w in ego)
    msg, ok = f'ego {ce:.3f} m', ce >= MIN_CLEAR
    if suv_run:
        cs = min(min(c[0] for c in corners(x, y, w)) for _, x, y, _, w in suv) + 10.0
        db = {nm: min(poly_dist(corners(x, y, w), box_poly(b)) for _, x, y, _, w in suv) for nm, b in BOXES.items()}
        et = [r[0] for r in ego]
        de = min(poly_dist(corners(x, y, w), corners(*ego[min(bisect.bisect_left(et, t), len(et) - 1)][1:3],
                                                     ego[min(bisect.bisect_left(et, t), len(et) - 1)][4]))
                 for t, x, y, _, w in suv)
        ok = ok and cs >= MIN_CLEAR and min(db.values()) > 0 and de > 0
        msg += f', SUV {cs:.3f} m; SUV-parked box min {min(db.values()):.3f} m, SUV-ego min {de:.3f} m'
    check('clearance', ok, msg + f' (wall threshold {MIN_CLEAR} m)')

    # band
    et = [r[0] for r in ego]
    n_band = n_scans = n_on_suv = 0
    st_ = [r[0] for r in suv]
    for s in scans:
        t = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
        k = min(bisect.bisect_left(et, t), len(et) - 1)
        ex, ey, eyaw = ego[k][1], ego[k][2], ego[k][4]
        poly = None
        if suv_run and st_ and st_[0] <= t <= st_[-1]:
            j = min(bisect.bisect_left(st_, t), len(st_) - 1)
            poly = corners(suv[j][1], suv[j][2], suv[j][4])
            cx = sum(p[0] for p in poly) / 4; cy = sum(p[1] for p in poly) / 4
        nb = 0
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < s.range_min or r > s.range_max:
                continue
            a = eyaw + s.angle_min + i * s.angle_increment
            wx, wy = ex + r * math.cos(a), ey + r * math.sin(a)
            if BAND_Y[0] <= wy <= BAND_Y[1] and BAND_X[0] < wx < BAND_X[1]:
                nb += 1
                if poly and abs(wx - cx) < 0.5 and poly_dist([(wx, wy)] * 1, poly) < 0.05:
                    n_on_suv += 1
        n_band += nb
        n_scans += nb > 0
    if suv_run:
        check('band', n_band > 0, f'{n_band} lane-band returns in {n_scans} scans ({n_on_suv} within 5 cm of the SUV footprint)')
    else:
        check('band', n_band == 0, f'{n_band} lane-band returns in {n_scans} scans (must be 0)')

    if suv_run:
        mvs = [r for r in suv if r[0] >= suv_move]
        print(f'info  SUV lateral drift max |y - y0| {max(abs(r[2] - y0) for r in mvs) * 1e3:.3f} mm,'
              f' max |yaw - 180| {max(abs(math.degrees(wrap(r[4] - math.pi))) for r in mvs):.3f} deg')
        ts = [r[0] for r in so]
        err = [(x0 - interp(so, ts, t)[0] - x, y0 - interp(so, ts, t)[1] - y) for t, x, y, _, _ in suv if ts[0] <= t <= ts[-1]]
        print(f'info  SUV odometry vs truth: max |dx| {max(abs(e[0]) for e in err) * 1e3:.3f} mm,'
              f' max |dy| {max(abs(e[1]) for e in err) * 1e3:.3f} mm over {len(err)} poses')
    verdict = all(res)
    print(f'RESULT {"PASS" if verdict else "FAIL"}')
    sys.exit(0 if verdict else 1)


if __name__ == '__main__':
    main()
