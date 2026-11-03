#!/usr/bin/env python3
"""Where the SUV returns that YOLO-2x120 left unmasked lie, per speed setting (no ROS). SUV return = ORACLE-B truth (extract/
masks.npz: footprint + 0.15 m from the true pose); unmasked = truth and not extract/masks_yolo_2x120.npz. Each return goes to
base_link (laser mount from scans.npz) and is in a camera's view if its bearing from that camera is within +-60 deg: front
camera at x 0.37 facing +x, rear camera at x -0.02 facing -x (cameras:=front_rear_120). Everything else = side gap.
Approximation: bearing only (no image-border or vertical check).
Usage: speed_unmasked_sectors.py <root> <a5_root> <seed> [<seed> ...]
"""
import sys
import numpy as np

root, a5 = sys.argv[1:3]
seeds = [int(s) for s in sys.argv[3:]]
print('setting | SUV returns | unmasked by YOLO-2x120 | unmasked in the side gap | unmasked inside a camera view')
for st in ['S1', 'S2', 'S3', 'S4', 'REF']:
    tot = unm = gap = fov = 0
    for s in seeds:
        d = (f'{a5}/s{s}_suv' if st == 'REF' else f'{root}/{st}/s{s}_suv') + '/extract'
        z = np.load(d + '/scans.npz')
        tr = np.load(d + '/masks.npz')['oracle_b']; ym = np.load(d + '/masks_yolo_2x120.npz')['yolo_2x120']
        lx, ly, lyaw = z['laser']
        a = z['angle_min'][:, None] + np.arange(z['ranges'].shape[1])[None, :] * z['angle_inc'][:, None] + lyaw
        x = lx + z['ranges'] * np.cos(a); y = ly + z['ranges'] * np.sin(a)
        cam = (np.abs(np.degrees(np.arctan2(y, x - 0.37))) <= 60) | (np.abs(np.degrees(np.arctan2(y, -(x + 0.02)))) <= 60)
        u = tr & ~ym
        tot += tr.sum(); unm += u.sum(); gap += (u & ~cam).sum(); fov += (u & cam).sum()
    print(f'{st} | {tot} | {unm} ({100 * unm / tot:.1f} %) | {gap} ({100 * gap / tot:.1f} % of SUV returns) | {fov} ({100 * fov / tot:.1f} %)')
