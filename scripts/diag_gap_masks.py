#!/usr/bin/env python3
"""Side-gap mask for the diagnosis (docs/thesis_diagnosis_2026-11-11.md, part D). No ROS (numpy).
yolo_gap = YOLO-2x120 mask (extract/masks_yolo_2x120.npz) OR (ORACLE-B truth (extract/masks.npz oracle_b) AND the return lies
outside both cameras' horizontal views). Camera geometry as cam_yolo_masks.py: returns into base_link with the laser pose, then
into each camera frame (front (0.37, 0) yaw 0, rear (-0.02, 0) yaw pi; x_c forward, y_c left); inside a camera's view if x_c > 0
and |atan2(y_c, x_c)| <= 60 deg (120 deg HFOV, 1280 px, fx 369.504: the image edge u = 0 / 1280 is exactly +-60 deg).
So the side gap gets perfect removal and everything inside the camera views keeps the real YOLO-2x120 mask.
Writes extract/masks_yolo_gap.npz (key yolo_gap, stamps) for drift_make_bags.py --masks, and prints the counts.
Usage: diag_gap_masks.py <run_dir>
"""
import math, os, sys
import numpy as np

run = sys.argv[1]
out = os.path.join(run, 'extract', 'masks_yolo_gap.npz')
if os.path.exists(out):
    sys.exit(f'{out} exists, refusing to overwrite')
z = np.load(os.path.join(run, 'extract', 'scans.npz'))
R = z['ranges']
LX, LY, LW = z['laser']
tr = np.load(os.path.join(run, 'extract', 'masks.npz'))['oracle_b']
yo = np.load(os.path.join(run, 'extract', 'masks_yolo_2x120.npz'))['yolo_2x120']
ang = z['angle_min'][:, None] + z['angle_inc'][:, None] * np.arange(R.shape[1])[None, :]
rr = np.where(np.isfinite(R), R, 0.0)
bx, by = LX + rr * np.cos(LW + ang), LY + rr * np.sin(LW + ang)
inview = np.zeros(R.shape, bool)
for mx, my, myaw in ((0.37, 0.0, 0.0), (-0.02, 0.0, math.pi)):
    xc = (bx - mx) * math.cos(myaw) + (by - my) * math.sin(myaw)
    yc = -(bx - mx) * math.sin(myaw) + (by - my) * math.cos(myaw)
    inview |= (xc > 0) & (np.abs(np.degrees(np.arctan2(yc, xc))) <= 60.0)
gap = tr & ~inview
m = yo | gap
np.savez_compressed(out, stamps=z['stamps'], yolo_gap=m)
print(f'{run}: SUV returns {int(tr.sum())}; in the side gap {int(gap.sum())}; YOLO masked {int(yo.sum())} (correct {int((yo & tr).sum())}); '
      f'yolo_gap masked {int(m.sum())} (correct {int((m & tr).sum())}); share masked YOLO {100 * (yo & tr).sum() / tr.sum():.2f} %, '
      f'yolo_gap {100 * (m & tr).sum() / tr.sum():.2f} %')
