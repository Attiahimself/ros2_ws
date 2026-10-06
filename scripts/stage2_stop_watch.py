#!/usr/bin/env python3
"""Stop trigger for stage2_record_pass.sh. Exits once every moving vehicle has moved at least 1 m
and then stood still (|v| < 1e-3 m/s) for <hold_s> of sim time: the ego from /odom_combined
(frame_id odom_combined only), the SUV from its wheel odometry /crossing_vehicle/odom (suv mode only).
Usage: stage2_stop_watch.py <suv|nosuv> [hold_s]
"""
import sys
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class Watch(Node):
    def __init__(self, mode, hold):
        super().__init__('stage2_stop_watch', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.hold = hold
        self.state = {'ego': [None, None, None]}  # first x, last x, still-since stamp
        if mode == 'suv':
            self.state['suv'] = [None, None, None]
            self.create_subscription(Odometry, '/crossing_vehicle/odom', lambda m: self.on(m, 'suv'), 50)
        self.create_subscription(Odometry, '/odom_combined', self.on_ego, 50)

    def on_ego(self, m):
        if m.header.frame_id == 'odom_combined':
            self.on(m, 'ego')

    def on(self, m, k):
        s = self.state[k]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        x = m.pose.pose.position.x
        if s[0] is None:
            s[0] = x
        s[1] = x
        if abs(x - s[0]) > 1.0 and abs(m.twist.twist.linear.x) < 1e-3:
            if s[2] is None:
                s[2] = t
                self.get_logger().info(f'{k} still at x = {x:.3f} (t = {t:.2f})')
        else:
            s[2] = None
        self.t = t

    def done(self):
        return all(s[2] is not None and self.t - s[2] > self.hold for s in self.state.values())


def main():
    rclpy.init()
    n = Watch(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 5.0)
    while rclpy.ok() and not n.done():
        rclpy.spin_once(n, timeout_sec=0.2)
    n.get_logger().info(f'all vehicles stopped for {n.hold} s of sim time: '
                        + ', '.join(f'{k} odom x {s[1]:.3f}' for k, s in n.state.items()))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
