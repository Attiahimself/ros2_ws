#!/usr/bin/env python3
"""Per-scan check for SUV-related returns. Every finite /scan return is put into world coordinates
with the ego's true pose (/odom_combined, frame_id odom_combined only; laser frame = base_link
origin, identity rotation) and counted if it lies in the SUV lane band y in [0.5, 1.1],
x in (-9.8, 9.8). Nothing static exists in that band (parked_box_1/3 span y 1.35..1.65, north wall
face y 1.65, end-wall faces x = +-10.0), so a return there can only come from the SUV.
Control count: returns on parked_box_1 (x -6.3..-5.7, y 1.35..1.65) show the check does see an
object of similar size at the same lateral offset. Exits after the ego has stopped for <hold_s> of
sim time (default 3 s).
Usage: drift_scan_band_check.py <out_csv> [hold_s]
"""
import bisect, csv, math, sys
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

BAND_Y, BAND_X = (0.5, 1.1), (-9.8, 9.8)
BOX1_X, BOX1_Y = (-6.3, -5.7), (1.35, 1.65)


def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class Check(Node):
    def __init__(self, out, hold):
        super().__init__('scan_band_check', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.ts, self.poses = [], []
        self.suv_last = None
        self.rows = []
        self.band_pts = []
        self.fh = open(out, 'w', newline='')
        self.w = csv.writer(self.fh)
        self.w.writerow(['scan_stamp', 'ego_x', 'ego_y', 'ego_yaw', 'pose_dt', 'n_finite', 'n_band',
                         'band_min_range', 'n_box1'])
        self.hold = hold
        self.done = False
        self.stop_since = None
        self.create_subscription(Odometry, '/odom_combined', self.on_odom, 50)
        self.create_subscription(Odometry, '/crossing_vehicle/odom', self.on_suv, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 50)

    def on_suv(self, m):
        self.suv_last = (st(m.header), m.pose.pose.position.x)

    def on_odom(self, m):
        if m.header.frame_id != 'odom_combined':
            return
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = st(m.header)
        self.ts.append(t)
        self.poses.append((m.pose.pose.position.x, m.pose.pose.position.y, yaw, m.twist.twist.linear.x))
        x, v = self.poses[-1][0], self.poses[-1][3]
        if x > 7.0 and abs(v) < 1e-3:
            self.stop_since = self.stop_since if self.stop_since is not None else t
            if t - self.stop_since > self.hold:
                self.done = True
        else:
            self.stop_since = None

    def on_scan(self, s):
        if not self.ts:
            return
        t = st(s.header)
        k = bisect.bisect_left(self.ts, t)
        cands = [j for j in (k - 1, k) if 0 <= j < len(self.ts)]
        j = min(cands, key=lambda j: abs(self.ts[j] - t))
        ex, ey, eyaw, _ = self.poses[j]
        nf = nb = n1 = 0
        bmin = float('inf')
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < s.range_min or r > s.range_max:
                continue
            nf += 1
            a = eyaw + s.angle_min + i * s.angle_increment
            wx, wy = ex + r * math.cos(a), ey + r * math.sin(a)
            if BAND_Y[0] <= wy <= BAND_Y[1] and BAND_X[0] < wx < BAND_X[1]:
                nb += 1
                bmin = min(bmin, r)
                self.band_pts.append((t, wx, wy, r, i))
            if BOX1_X[0] <= wx <= BOX1_X[1] and BOX1_Y[0] <= wy <= BOX1_Y[1]:
                n1 += 1
        self.w.writerow([f'{t:.3f}', f'{ex:.4f}', f'{ey:.4f}', f'{eyaw:.5f}', f'{self.ts[j] - t:+.3f}',
                         nf, nb, f'{bmin:.3f}', n1])
        self.rows.append((t, ex, nb, n1, self.ts[j] - t))

    def summary(self):
        self.fh.close()
        r = self.rows
        print(f'scans checked: {len(r)}')
        if not r:
            return
        print(f'scan stamps  : {r[0][0]:.3f} .. {r[-1][0]:.3f} s sim ({r[-1][0] - r[0][0]:.2f} s)')
        print(f'ego x        : {r[0][1]:.3f} -> {r[-1][1]:.3f} m')
        print(f'max |pose dt|: {max(abs(x[4]) for x in r) * 1000:.1f} ms (nearest /odom_combined to scan stamp)')
        print(f'SUV-band returns (y in [0.5,1.1], x in (-9.8,9.8)): total {sum(x[2] for x in r)}, '
              f'scans with any {sum(1 for x in r if x[2])}')
        print(f'parked_box_1 control returns: total {sum(x[3] for x in r)}, scans with any '
              f'{sum(1 for x in r if x[3])}')
        for p in self.band_pts[:15]:
            print(f'  band return: t {p[0]:.3f} world ({p[1]:.3f}, {p[2]:.3f}) range {p[3]:.3f} idx {p[4]}')
        print(f'last /crossing_vehicle/odom seen: {self.suv_last}')


def main():
    rclpy.init()
    n = Check(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 3.0)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.1)
        print(f'ego stopped for {n.hold} s of sim time; exiting' if n.done else 'interrupted')
    except KeyboardInterrupt:
        print('interrupted (SIGINT)')
    n.summary()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
