#!/usr/bin/env python3
"""Camera bearing check, analysis part (frames from cam_bearing_capture.sh). System Python (numpy, cv2).
Measured: pixels where the frame with the SUV differs from the background frame (SUV removed, same ego pose) by more
than <thr> in any channel; connected components (8-neighbourhood); the largest is the SUV body, its column extent
[u_min, u_max] is the measured horizontal extent. Smaller components are listed (the SUV model's steering-link
markers, its shadow if separate).
Predicted: the SUV's visual-mesh footprint (x [-0.2036, 0.2147], y [-0.1057, 0.1113] in the SUV frame) from the TRUE
poses (poses.csv), put into the camera frame, clipped at x_c >= 0.05 m and projected with u = cx - fx y_c / x_c
(pinhole, the camera_info values), [min u, max u] clipped to the image: the oracle box of rs_layout_masks.py.
Per placement and camera: range and bearing of the SUV centre from the camera, measured vs predicted extent and the
differences; a camera that sees nothing must have no predicted box and no measured component (>= <minpx> pixels).
Writes overlays (measured component in red, predicted box edges in green) to <cap_dir>/check/.
Usage: cam_bearing_check.py <cap_dir> <layout> [thr] [minpx]     layout: front_rear_120
"""
import csv, math, os, re, sys
import cv2
import numpy as np

cap, layout = sys.argv[1], sys.argv[2]
THR = int(sys.argv[3]) if len(sys.argv) > 3 else 25
MINPX = int(sys.argv[4]) if len(sys.argv) > 4 else 30
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
CAMS = {'front_rear_120': {'camera_front': (0.37, 0.0, 0.0), 'camera_rear': (-0.02, 0.0, math.pi)}}[layout]
W, H, FX, CX = 1280, 960, 369.50416564941406, 640.0
os.makedirs(os.path.join(cap, 'check'), exist_ok=True)


def nums(s):
    b = re.findall(r'\[([^]]*)\]', s)
    return [float(v) for v in b[0].split()], [float(v) for v in b[1].split()]


def pred_box(suv, ego, cam):
    sx, sy, syaw = suv; ex, ey, eyaw = ego; mx, my, myaw = cam
    poly = []
    for fx_, fy_ in ((FOOT_X[0], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[1]), (FOOT_X[0], FOOT_Y[1])):
        wx = sx + fx_ * math.cos(syaw) - fy_ * math.sin(syaw); wy = sy + fx_ * math.sin(syaw) + fy_ * math.cos(syaw)
        dx, dy = wx - ex, wy - ey
        bx, by = dx * math.cos(eyaw) + dy * math.sin(eyaw), -dx * math.sin(eyaw) + dy * math.cos(eyaw)
        dx, dy = bx - mx, by - my
        poly.append((dx * math.cos(myaw) + dy * math.sin(myaw), -dx * math.sin(myaw) + dy * math.cos(myaw)))
    clipped = []
    for j in range(4):
        p, q = poly[j], poly[(j + 1) % 4]
        if p[0] >= 0.05:
            clipped.append(p)
        if (p[0] >= 0.05) != (q[0] >= 0.05):
            f = (0.05 - p[0]) / (q[0] - p[0]); clipped.append((0.05, p[1] + f * (q[1] - p[1])))
    if not clipped:
        return None, None
    us = [CX - FX * y / x for x, y in clipped]
    lo, hi = min(us), max(us)
    return (max(lo, 0.0), min(hi, W - 1.0)) if max(lo, 0) <= min(hi, W - 1) else None, (lo, hi)


rows = list(csv.DictReader(open(os.path.join(cap, 'poses.csv'))))
print(f'threshold {THR} (max channel |frame - background|), components >= {MINPX} px; fx {FX:.3f}, cx {CX}, {W}x{H}')
print('k cam | SUV centre from camera: range m, bearing deg | predicted u [x1, x2] (unclipped) | measured u [min, max] '
      '(px of the body) | diff left, right px | other components')
worst = 0.0
for r in rows:
    (ex, ey, _), (_, _, eyaw) = nums(r['ego_pose']); (sx, sy, _), (_, _, syaw) = nums(r['suv_pose'])
    for cam, mount in CAMS.items():
        img = cv2.imread(os.path.join(cap, f'p{r["k"]}_{cam}.png')).astype(int)
        bg = cv2.imread(os.path.join(cap, f'bg_{cam}.png')).astype(int)
        diff = (np.abs(img - bg).max(axis=2) > THR).astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(diff, connectivity=8)
        comps = sorted([(stats[i, cv2.CC_STAT_AREA], i) for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= MINPX], reverse=True)
        box, raw = pred_box((sx, sy, syaw), (ex, ey, eyaw), mount)
        # centre range / bearing
        dx, dy = sx - ex, sy - ey
        bx, by = dx * math.cos(eyaw) + dy * math.sin(eyaw), -dx * math.sin(eyaw) + dy * math.cos(eyaw)
        cx_, cy_ = bx - mount[0], by - mount[1]
        xc, yc = cx_ * math.cos(mount[2]) + cy_ * math.sin(mount[2]), -cx_ * math.sin(mount[2]) + cy_ * math.cos(mount[2])
        rng, brg = math.hypot(xc, yc), math.degrees(math.atan2(yc, xc))
        ov = cv2.imread(os.path.join(cap, f'p{r["k"]}_{cam}.png'))
        line = f'{r["k"]:>2} {cam[7:]:5s} | {rng:5.2f} m {brg:+7.1f} | '
        line += (f'[{box[0]:7.1f}, {box[1]:7.1f}] ({raw[0]:7.1f}, {raw[1]:7.1f})' if box else 'no box' + ' ' * 37) + ' | '
        if comps:
            i = comps[0][1]
            u0, u1 = stats[i, cv2.CC_STAT_LEFT], stats[i, cv2.CC_STAT_LEFT] + stats[i, cv2.CC_STAT_WIDTH] - 1
            ov[lab == i] = (0, 0, 255)
            line += f'[{u0:4d}, {u1:4d}] ({comps[0][0]:6d} px) | '
            if box:
                d0, d1 = u0 - box[0], u1 - box[1]
                worst = max(worst, abs(d0) if box[0] > 0 else 0, abs(d1) if box[1] < W - 1 else 0)
                line += f'{d0:+6.1f} {d1:+6.1f}'
            else:
                line += 'MEASURED WITHOUT A BOX'
            others = [f'{stats[j, cv2.CC_STAT_AREA]} px at u {stats[j, cv2.CC_STAT_LEFT]}..{stats[j, cv2.CC_STAT_LEFT] + stats[j, cv2.CC_STAT_WIDTH] - 1}' for _, j in comps[1:4]]
            line += ' | ' + ('; '.join(others) if others else '-')
        else:
            line += 'nothing measured' + (' | BOX WITHOUT A MEASUREMENT' if box else ' | (consistent)')
        if box:
            for u in box:
                cv2.line(ov, (int(round(u)), 0), (int(round(u)), H - 1), (0, 255, 0), 2)
        cv2.imwrite(os.path.join(cap, 'check', f'p{r["k"]}_{cam}.png'), ov)
        print(line)
print(f'largest |measured - predicted| at an edge not clipped by the image border: {worst:.1f} px')
