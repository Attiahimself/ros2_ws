#!/usr/bin/env python3
"""Logger for one drift-experiment replay; saves everything on SIGINT to <out.npz>.
use_sim_time is false so wall and sim are recorded separately.
  slam : every slam_map -> odom_combined or slam_map -> odom on /tf: header stamp, /clock at receipt, x, y, yaw;
         slam_child records which child frame it was (generalised 2026-10-14: the realistic stack's SLAM publishes
         slam_map -> odom, the old perfect-odometry stack slam_map -> odom_combined)
  odom_bl: every odom -> base_link on /tf (the EKF's transform, replayed from the bag): stamp, x, y, yaw; with the
         realistic stack SLAM's estimate of base_link is slam -> odom_bl (empty for old bags)
  gt   : every /odom_combined with frame_id odom_combined: stamp, x, y, yaw, vx
  scan : header stamp of every /scan received (drop check against the bag)
  map  : the last /map (OccupancyGrid) plus the /clock and wall time of every /map received
  pose : header stamp of every /pose (PoseWithCovarianceStamped) SLAM Toolbox publishes, and the vertex count
         of every /slam_toolbox/graph_visualization (MarkerArray): SLAM's processed-scan count (added
         2026-10-07; both are empty if SLAM does not publish them)
  maps : with DRIFT_LOGGER_ALL_MAPS=1 in the environment, every /map received (flattened data, shape, origin,
         /clock), to see the map evolve during the run (added 2026-10-07; off by default)
Usage: drift_replay_logger.py <out.npz>
"""
import math, os, sys, time
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from visualization_msgs.msg import MarkerArray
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
        self.odom_bl, self.slam_child = [], set()
        self.pose, self.graph = [], []
        self.all_maps = []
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
        self.create_subscription(PoseWithCovarianceStamped, '/pose', lambda m: self.pose.append(st(m.header.stamp)), deep)
        self.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization',
                                 lambda m: self.graph.append((self.clock, len(m.markers),
                                                              sum(1 for k in m.markers if k.type == k.SPHERE))), deep)

    def on_clock(self, m):
        self.clock = st(m.clock)

    def on_tf(self, m):
        for t in m.transforms:
            tr = t.transform
            if t.header.frame_id == 'slam_map' and t.child_frame_id in ('odom_combined', 'odom'):
                self.slam_child.add(t.child_frame_id)
                self.slam.append((st(t.header.stamp), self.clock, tr.translation.x, tr.translation.y,
                                  yaw_of(tr.rotation)))
            elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                self.odom_bl.append((st(t.header.stamp), tr.translation.x, tr.translation.y, yaw_of(tr.rotation)))

    def on_odom(self, m):
        if m.header.frame_id != 'odom_combined':
            return
        p = m.pose.pose
        self.gt.append((st(m.header.stamp), p.position.x, p.position.y, yaw_of(p.orientation),
                        m.twist.twist.linear.x))

    def on_map(self, m):
        self.map = m
        if os.environ.get('DRIFT_LOGGER_ALL_MAPS') == '1':
            self.all_maps.append((self.clock, m.info.height, m.info.width, m.info.origin.position.x,
                                  m.info.origin.position.y, np.array(m.data, dtype=np.int8)))
        self.map_rx.append((self.clock, time.time(), st(m.header.stamp)))


def main():
    rclpy.init()
    n = L()
    # rclpy can raise "RuntimeError: Unable to convert call argument" while taking a message (seen at shutdown,
    # 2026-09-20 and 2026-10-07); skip that one message instead of losing the whole log
    take_errors = 0
    while rclpy.ok():
        try:
            rclpy.spin_once(n, timeout_sec=0.1)
        except (KeyboardInterrupt, ExternalShutdownException):  # which one SIGINT raises depends on timing
            break
        except RuntimeError as e:
            if not rclpy.ok():
                break
            take_errors += 1
            print(f'skipped a message: {e}', flush=True)
    if take_errors:
        print(f'{take_errors} message take errors skipped')
    m = n.map
    extra = {}
    if m is not None:
        extra = dict(map_data=np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width),
                     map_res=m.info.resolution, map_origin=np.array([m.info.origin.position.x,
                                                                     m.info.origin.position.y]))
    if n.all_maps:
        extra.update(maps_clock=np.array([a[0] for a in n.all_maps]), maps_shape=np.array([a[1:3] for a in n.all_maps]),
                     maps_origin=np.array([a[3:5] for a in n.all_maps]), maps_data=np.concatenate([a[5] for a in n.all_maps]))
    np.savez_compressed(sys.argv[1], slam=np.array(n.slam), gt=np.array(n.gt), scan=np.array(n.scan),
                        map_rx=np.array(n.map_rx), pose=np.array(n.pose), graph=np.array(n.graph),
                        odom_bl=np.array(n.odom_bl), slam_child=','.join(sorted(n.slam_child)), **extra)
    print(f'saved {sys.argv[1]}: slam tf {len(n.slam)} (child {sorted(n.slam_child)}), odom->base_link {len(n.odom_bl)}, '
          f'gt {len(n.gt)}, scans {len(n.scan)}, '
          f'maps {len(n.map_rx)}' + (f' (last {m.info.width}x{m.info.height} @ {m.info.resolution})' if m else '') +
          f'; /pose {len(n.pose)}; graph msgs {len(n.graph)}' + (f' (last: {n.graph[-1][1]} markers, {n.graph[-1][2]} spheres)' if n.graph else ''))
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
