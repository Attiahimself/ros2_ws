#!/usr/bin/env python3
"""Live saver for scan-paired camera frames (raw image bags of two 1280 x 960 streams at 30 fps would be ~11 GB per
drive). ROS 2 Humble system Python (rclpy, cv2). use_sim_time; all stamps are message header stamps (sim time).
For every /scan and every camera in <cams>: the camera frame whose header stamp is nearest the scan stamp is saved as
a lossless PNG (BGR; rgb8 is flipped as in record_yolo_dataset.py) when |dt| <= 0.05 s (the cross-modal filter's
sync slop); the choice is made once a frame newer than scan + 0.05 s has arrived, or 1 s after the scan.
Writes <out>/frames_<cam>/<scan_index>.png, <out>/frames.csv (scan_index, scan_stamp, cam, img_stamp, dt, saved)
and <out>/frame_stamps_<cam>.csv (header stamp of EVERY frame received: rate and gap check).
Usage: paired_frame_saver.py <out_dir> <cam> [<cam> ...]     (cam = topic prefix, e.g. camera_front -> /camera_front/image_raw)
"""
import collections, csv, os, sys
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan

SLOP = 0.05


def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class Saver(Node):
    def __init__(self, out, cams):
        super().__init__('paired_frame_saver', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.out, self.cams = out, cams
        self.buf = {c: collections.deque(maxlen=20) for c in cams}
        self.pending = []  # (scan_index, scan_stamp, set of cams still to decide)
        self.n_scan = 0
        self.rows = []
        self.stamp_files = {}
        for c in cams:
            os.makedirs(os.path.join(out, f'frames_{c}'), exist_ok=True)
            self.stamp_files[c] = open(os.path.join(out, f'frame_stamps_{c}.csv'), 'w')
            self.stamp_files[c].write('img_stamp\n')
            self.create_subscription(Image, f'/{c}/image_raw', lambda m, c=c: self.on_img(c, m),
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, '/scan', self.on_scan, 50)
        self.create_timer(0.2, self.decide)

    def on_img(self, c, m):
        t = st(m.header)
        self.buf[c].append((t, m))
        self.stamp_files[c].write(f'{t:.6f}\n')
        self.decide()

    def on_scan(self, m):
        self.pending.append((self.n_scan, st(m.header), set(self.cams)))
        self.n_scan += 1

    def decide(self, final=False):
        keep = []
        for idx, ts, left in list(self.pending):
            for c in list(left):
                b = self.buf[c]
                newest = b[-1][0] if b else -1.0
                if not (final or newest > ts + SLOP or (b and newest - ts > 1.0)):
                    continue
                # the row is recorded before the camera leaves the pending set, so an interrupt (SIGINT at shutdown)
                # cannot drop a decision; close() decides whatever is still pending
                if not b:
                    self.rows.append((idx, ts, c, float('nan'), float('nan'), 0)); left.discard(c); continue
                t, m = min(b, key=lambda x: abs(x[0] - ts))
                ok = abs(t - ts) <= SLOP
                if ok:
                    arr = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, -1)
                    bgr = arr[:, :, ::-1] if m.encoding == 'rgb8' else arr
                    cv2.imwrite(os.path.join(self.out, f'frames_{c}', f'{idx:05d}.png'), bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                self.rows.append((idx, ts, c, t, t - ts, int(ok)))
                left.discard(c)
            if left:
                keep.append((idx, ts, left))
        self.pending = keep

    def close(self):
        self.decide(final=True)
        with open(os.path.join(self.out, 'frames.csv'), 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['scan_index', 'scan_stamp', 'cam', 'img_stamp', 'dt', 'saved'])
            w.writerows(sorted(self.rows))
        for f in self.stamp_files.values():
            f.close()
        saved = collections.Counter(r[2] for r in self.rows if r[5])
        print(f'scans {self.n_scan}; frames saved per camera {dict(saved)}; not paired '
              f'{dict(collections.Counter(r[2] for r in self.rows if not r[5]))}', flush=True)


def main():
    rclpy.init()
    n = Saver(sys.argv[1], sys.argv[2:])
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:  # SIGINT between two spin_once calls: the context is already shut down (2026-11-05 test drive)
        if rclpy.ok():
            raise
    n.close()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
