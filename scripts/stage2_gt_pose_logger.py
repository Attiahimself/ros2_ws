#!/usr/bin/env python3
"""Logs the true world poses of the SUV (crossing_vehicle) and the ego (roboworks) from Gazebo's
/world/demo/dynamic_pose/info (gz.msgs.Pose_V, published by the SceneBroadcaster) to a CSV.
Read with gz-transport directly: ros_gz_bridge's Pose_V -> tf2_msgs/TFMessage conversion fills
frame ids from header data this topic does not set and leaves every stamp at 0 (checked on a
recording, 2026-10-06), so the names and sim stamps are lost on the ROS side.
Columns: stamp (sim time, s), name, x, y, z, qx, qy, qz, qw. Runs until SIGINT/SIGTERM.
Usage: stage2_gt_pose_logger.py <out_csv>
"""
import signal, sys, threading
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V

NAMES = ('crossing_vehicle', 'roboworks')


def main():
    fh = open(sys.argv[1], 'w', buffering=1)
    fh.write('stamp,name,x,y,z,qx,qy,qz,qw\n')
    lock, stop = threading.Lock(), threading.Event()
    count = [0]

    def cb(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with lock:
            for p in msg.pose:
                if p.name in NAMES:
                    fh.write(f'{t:.4f},{p.name},{p.position.x:.6f},{p.position.y:.6f},{p.position.z:.6f},'
                             f'{p.orientation.x:.6f},{p.orientation.y:.6f},{p.orientation.z:.6f},{p.orientation.w:.6f}\n')
            count[0] += 1

    node = Node()
    if not node.subscribe(Pose_V, '/world/demo/dynamic_pose/info', cb):
        print('subscribe failed', flush=True)
        sys.exit(1)
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    print('subscribed to /world/demo/dynamic_pose/info', flush=True)
    stop.wait()
    with lock:
        fh.close()
    print(f'{count[0]} Pose_V messages logged', flush=True)


if __name__ == '__main__':
    main()
