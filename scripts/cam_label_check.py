#!/usr/bin/env python3
"""Check the auto-label boxes of cam_autolabel.py against the SUV segmented at the bearing-check placements
(cam_bearing_capture.sh: frame with the SUV minus background frame, threshold 25, largest component = the body).
Both label geometries are evaluated: OLD = 2D bbox of the 3D box of the mesh extent (12 edges clipped at
x_c >= 0.05 m) clipped to the image, NEW = min / max of the 817 mesh vertices visible in the image (vertex_box).
Per placement and camera: d = measured - label for the left, top, right and bottom edges (edges at the image border
skipped). The measured bottom (and, at close range, the inner side edge) can include the SUV's ground shadow, so a
measured edge beyond the label there is not necessarily a label error. Width bias = (label width - measured width) /
label width, for boxes not touching a side border.
Usage: cam_label_check.py <cap_dir> [thr]
"""
import csv, math, os, re, sys
import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory

cap = sys.argv[1]
THR = int(sys.argv[2]) if len(sys.argv) > 2 else 25
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cam_autolabel.py')).read()
LAYOUT, MIN_SIDE, MIN_VIS = 'front_rear_120', 6.0, 0.25
exec(src[src.index('LAYOUTS = {'):src.index('r = rosbag2_py.SequentialReader()')])


def nums(s):
    b = re.findall(r'\[([^]]*)\]', s)
    return [float(v) for v in b[0].split()], [float(v) for v in b[1].split()]


f = lambda x: '    -  ' if x is None else f'{x:+7.1f}'
print(f'threshold {THR}; d = measured - label (px), order left, top, right, bottom; "-" = edge at the image border')
print('k cam   | range | measured [u1 v1 u2 v2]  | OLD label [u1 v1 u2 v2] d                      | NEW label [u1 v1 u2 v2] d')
stat = {'old': [[], [], [], []], 'new': [[], [], [], []]}
wb = {'old': [], 'new': []}
for r in csv.DictReader(open(os.path.join(cap, 'poses.csv'))):
    (ex, ey, _), (_, _, eyaw) = nums(r['ego_pose']); (sx, sy, _), (_, _, syaw) = nums(r['suv_pose'])
    for cam, mount in L['cams'].items():
        boxes = {}
        fb = full_box((sx, sy, syaw), (ex, ey, eyaw), mount)
        if fb:
            b = clip(fb)
            if b[2] > b[0] and b[3] > b[1]:
                boxes['old'] = b
        vb = vertex_box((sx, sy, syaw), (ex, ey, eyaw), mount)[1]
        if vb and vb[2] > vb[0] and vb[3] > vb[1]:
            boxes['new'] = vb
        if not boxes:
            continue
        img = cv2.imread(os.path.join(cap, f'p{r["k"]}_{cam}.png')).astype(int); bg = cv2.imread(os.path.join(cap, f'bg_{cam}.png')).astype(int)
        m = (np.abs(img - bg).max(axis=2) > THR).astype(np.uint8)
        n, lab, stt, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        i = 1 + int(np.argmax(stt[1:, cv2.CC_STAT_AREA]))
        mu1, mv1 = stt[i, cv2.CC_STAT_LEFT], stt[i, cv2.CC_STAT_TOP]
        mu2, mv2 = mu1 + stt[i, cv2.CC_STAT_WIDTH], mv1 + stt[i, cv2.CC_STAT_HEIGHT]
        cw = cam_world((ex, ey, eyaw), mount)
        line = f'{r["k"]:>2} {cam[7:]:5s} | {math.hypot(sx - cw[0], sy - cw[1]):5.2f} | [{mu1:4d} {mv1:4d} {mu2:4d} {mv2:4d}] |'
        for kind in ('old', 'new'):
            if kind not in boxes:
                line += ' none' + ' ' * 45 + '|'; continue
            b = boxes[kind]
            d = [mu1 - b[0] if b[0] > 0 else None, mv1 - b[1] if b[1] > 0 else None,
                 mu2 - b[2] if b[2] < W else None, mv2 - b[3] if b[3] < H else None]
            for j in range(4):
                if d[j] is not None:
                    stat[kind][j].append(d[j])
            if b[0] > 0 and b[2] < W:
                wb[kind].append(((b[2] - b[0]) - (mu2 - mu1)) / (b[2] - b[0]))
            line += f' [{b[0]:6.1f} {b[1]:6.1f} {b[2]:6.1f} {b[3]:6.1f}] {f(d[0])}{f(d[1])}{f(d[2])}{f(d[3])} |'
        print(line)
for kind in ('old', 'new'):
    s = stat[kind]
    print(f'{kind.upper()}: ' + ', '.join(f'{nm} n {len(v)} median {np.median(v):+.1f} max |.| {np.max(np.abs(v)):.1f}'
                                       for nm, v in zip(('left', 'top', 'right', 'bottom'), s)) +
          f' | width bias (label - measured) / label: median {100 * np.median(wb[kind]):+.1f} %, range '
          f'{100 * min(wb[kind]):+.1f} .. {100 * max(wb[kind]):+.1f} % (n {len(wb[kind])})')
