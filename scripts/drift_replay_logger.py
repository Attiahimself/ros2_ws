#!/usr/bin/env python3
"""Logger for one drift-experiment replay; saves everything on SIGINT to <out.npz>.
use_sim_time is false so wall and sim are recorded separately.
  slam : every slam_map -> odom_combined on /tf: header stamp, /clock at receipt, x, y, yaw
  gt   : every /odom_combined with frame_id odom_combined: stamp, x, y, yaw, vx
  scan : header stamp of every /scan received (drop check against the bag)
  map  : the last /map (OccupancyGrid) plus the /clock and wall time of every /map received
Usage: drift_replay_logger.py <out.npz>
"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def st(s):
    return s.sec + s.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class L(Node):
    def __init__(self):
        super().__init__('drift_replay_logger')
        self.clock = float('nan')
        self.slam, self.gt, self.scan, self.map_rx = [], [], [], []
        self.map = None
        deep = QoSProfile(depth=5000, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Clock, '/clock', self.on_clock,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(TFMessage, '/tf', self.on_tf, deep)
        self.create_subscription(Odometry, '/odom_combined', self.on_odom, deep)
        self.create_subscription(LaserScan, '/scan', lambda m: self.scan.append(st(m.header.stamp)), deep)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)

    def on_clock(self, m):
        self.clock = st(m.clock)

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'slam_map' and t.child_frame_id == 'odom_combined':
                tr = t.transform
                self.slam.append((st(t.header.stamp), self.clock, tr.translation.x, tr.translation.y,
                                  yaw_of(tr.rotation)))

    def on_odom(self, m):
        if m.header.frame_id != 'odom_combined':
            return
        p = m.pose.pose
        self.gt.append((st(m.header.stamp), p.position.x, p.position.y, yaw_of(p.orientation),
                        m.twist.twist.linear.x))

    def on_map(self, m):
        self.map = m
        self.map_rx.append((self.clock, time.time(), st(m.header.stamp)))


def main():
    rclpy.init()
    n = L()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    m = n.map
    extra = {}
    if m is not None:
        extra = dict(map_data=np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width),
                     map_res=m.info.resolution, map_origin=np.array([m.info.origin.position.x,
                                                                     m.info.origin.position.y]))
    np.savez_compressed(sys.argv[1], slam=np.array(n.slam), gt=np.array(n.gt), scan=np.array(n.scan),
                        map_rx=np.array(n.map_rx), **extra)
    print(f'saved {sys.argv[1]}: slam tf {len(n.slam)}, gt {len(n.gt)}, scans {len(n.scan)}, '
          f'maps {len(n.map_rx)}' + (f' (last {m.info.width}x{m.info.height} @ {m.info.resolution})' if m else ''))
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
