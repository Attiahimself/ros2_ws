#!/usr/bin/env python3
"""Oracle camera-layout masks on the realistic stack (single LiDAR, laser mount from the extract). ROS 2 Humble system
Python (numpy). Method unchanged from scripts/layout_masks.py (2026-10-08 layout study):
  perfect box from the SUV's TRUE pose (visual-mesh footprint x [-0.2036, 0.2147], y [-0.1057, 0.1113]), put into
  the camera frame, clipped at x_c >= 0.05 m, projected with u = cx - fx y_c / x_c; its [min u, max u] clipped to the
  image is the box. Returns in the same frame: inside = x_c > 0 and x1 <= u <= x2; nearest = min x_c inside; masked if
  x_c <= nearest + 0.6 (depth gate 0.6 m). A return is masked if ANY camera masks it. 90 deg camera: 960 x 720,
  fx 480 (hfov 90 deg). Truth = ORACLE-B (footprint + 0.15 m, true poses).
Change for the realistic stack: returns are put into base_link with the extract's laser pose (drift_extract.py);
truth uses the same world positions as drift_masks.py's ORACLE-B (identical mask, checked per run).
Mounts (base_link; the 2D method uses x, y, yaw only):
  realistic on-chassis (hardware profile 2026-10-08, owner option ii): F = (0.37, 0, z 0.12) yaw 0,
                                                                        R = (-0.02, 0, z 0.12) yaw 180
  old study (regression only): FRONT (0.57, 0) yaw 0, REAR (-0.2167, 0) yaw 180
Layouts: c1f 1 x 90 at F | c2fr 90 at F + 90 at R | c4 4 x 90 at F, yaw 0 / 90 / 180 / 270
         l1b, l2b, l3 the old study's 90 deg layouts at the old mounts (regression against the committed masks)
Misses are classified as in layout_masks.py: no FOV, no box, box edge, depth gate.
Usage: rs_layout_masks.py <layout> <run_dir> [<run_dir> ...]
Writes <run_dir>/extract/masks_<layout>.npz (key <layout>; refuses to overwrite) for drift_make_bags.py --masks.
"""
import math, os, sys
import numpy as np

TOL, CLIP_XC, B_MARGIN = 0.6, 0.05, 0.15
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
C90 = dict(fx=480.0, W=960)
F, R = (0.37, 0.0, 0.0), (-0.02, 0.0, 180.0)
OF, OR = (0.5700, 0.0, 0.0), (2 * 0.17635 - 0.5700, 0.0, 180.0)


def cam(mount, yaw_add):
    return dict(x=mount[0], y=mount[1], yaw=math.radians(mount[2] + yaw_add), **C90)


LAYOUTS = {
    'c1f': [cam(F, 0)],
    'c2fr': [cam(F, 0), cam(R, 0)],
    'c4': [cam(F, a) for a in (0, 90, 180, 270)],
    'l1b': [cam(OF, 0)],
    'l2b': [cam(OF, 0), cam(OR, 0)],
    'l3': [cam(OF, a) for a in (0, 90, 180, 270)],
}


def corners_base(suv, ego):
    sx, sy, syaw = suv; ex, ey, eyaw = ego
    pts = []
    for fx_, fy_ in ((FOOT_X[0], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[1]), (FOOT_X[0], FOOT_Y[1])):
        wx = sx + fx_ * np.cos(syaw) - fy_ * np.sin(syaw); wy = sy + fx_ * np.sin(syaw) + fy_ * np.cos(syaw)
        dx, dy = wx - ex, wy - ey
        pts.append((dx * np.cos(eyaw) + dy * np.sin(eyaw), -dx * np.sin(eyaw) + dy * np.cos(eyaw)))
    return pts


def to_cam(bx, by, c):
    dx, dy = bx - c['x'], by - c['y']
    return dx * np.cos(c['yaw']) + dy * np.sin(c['yaw']), -dx * np.sin(c['yaw']) + dy * np.cos(c['yaw'])


def pin_box(corners, c):
    poly = [to_cam(x, y, c) for x, y in corners]
    clipped = []
    for j in range(4):
        p, q = poly[j], poly[(j + 1) % 4]
        pin, qin = p[0] >= CLIP_XC, q[0] >= CLIP_XC
        if pin:
            clipped.append(p)
        if pin != qin:
            f = (CLIP_XC - p[0]) / (q[0] - p[0]); clipped.append((CLIP_XC, p[1] + f * (q[1] - p[1])))
    if not clipped:
        return None
    cx = c['W'] / 2.0
    us = [cx - c['fx'] * y / x for x, y in clipped]
    x1, x2 = max(min(us), 0.0), min(max(us), c['W'] - 1.0)
    return (x1, x2) if x1 <= x2 else None


def run(name, rd):
    L = LAYOUTS[name]
    z = np.load(os.path.join(rd, 'extract', 'scans.npz'))
    LX, LY, LW = z['laser'] if 'laser' in z.files else (0.0, 0.0, 0.0)
    Rg, ego, suv = z['ranges'], z['ego'], z['suv']
    N, M = Rg.shape
    mask = np.zeros((N, M), bool); truth_m = np.zeros((N, M), bool)
    tot = dict(nofov=0, nobox=0, edge=0, gate=0)
    for i in range(N):
        ang = z['angle_min'][i] + z['angle_inc'][i] * np.arange(M)
        finite = np.isfinite(Rg[i]); rr = np.where(finite, Rg[i], 0.0)
        bx, by = LX + rr * np.cos(LW + ang), LY + rr * np.sin(LW + ang)
        truth = np.zeros(M, bool)
        have = not np.isnan(suv[i, 0])
        if have:
            ew = ego[i, 2]
            wx = ego[i, 0] + bx * np.cos(ew) - by * np.sin(ew); wy = ego[i, 1] + bx * np.sin(ew) + by * np.cos(ew)
            dx, dy = wx - suv[i, 0], wy - suv[i, 1]
            lx = dx * np.cos(suv[i, 2]) + dy * np.sin(suv[i, 2]); ly = -dx * np.sin(suv[i, 2]) + dy * np.cos(suv[i, 2])
            truth = finite & (lx >= FOOT_X[0] - B_MARGIN) & (lx <= FOOT_X[1] + B_MARGIN) & \
                (ly >= FOOT_Y[0] - B_MARGIN) & (ly <= FOOT_Y[1] + B_MARGIN)
            cb = corners_base(suv[i], ego[i])
        m = np.zeros(M, bool); infov = np.zeros(M, bool); inbox = np.zeros(M, bool); fov_box_out = np.zeros(M, bool)
        for c in L:
            xc, yc = to_cam(bx, by, c)
            with np.errstate(divide='ignore', invalid='ignore'):
                u = np.where(xc > 0, c['W'] / 2.0 - c['fx'] * yc / np.where(xc > 0, xc, 1.0), np.nan)
            fov = finite & (xc > 0) & (u >= 0) & (u <= c['W'] - 1)
            infov |= fov
            b = pin_box(cb, c) if have else None
            if b is None:
                continue
            inside = finite & (xc > 0) & (u >= b[0]) & (u <= b[1])
            inbox |= inside; fov_box_out |= fov & ~inside
            if inside.any():
                m |= inside & (xc <= xc[inside].min() + TOL)
        mask[i] = m; truth_m[i] = truth
        miss = truth & ~m
        tot['gate'] += int((miss & inbox).sum()); tot['edge'] += int((miss & ~inbox & fov_box_out).sum())
        tot['nobox'] += int((miss & ~inbox & ~fov_box_out & infov).sum()); tot['nofov'] += int((miss & ~infov).sum())
    p = os.path.join(rd, 'extract', f'masks_{name}.npz')
    if os.path.exists(p):
        sys.exit(f'{p} exists, refusing to overwrite')
    np.savez_compressed(p, stamps=z['stamps'], **{name: mask})
    ob = os.path.join(rd, 'extract', 'masks.npz')
    same_b = np.array_equal(np.load(ob)['oracle_b'], truth_m) if os.path.exists(ob) else None
    tr, cor = int(truth_m.sum()), int((mask & truth_m).sum())
    print(f'{name} {rd}: laser ({LX:.2f}, {LY:.2f}); truth {tr}, masked {int(mask.sum())}, correct {cor}, wrong {int(mask.sum()) - cor}, '
          f'share of SUV returns masked {100 * cor / tr if tr else float("nan"):.2f} % | misses {tr - cor}: no FOV {tot["nofov"]}, '
          f'no box {tot["nobox"]}, box edge {tot["edge"]}, depth gate {tot["gate"]} | truth == ORACLE-B mask: {same_b}')


if __name__ == '__main__':
    name = sys.argv[1]
    print(f'{name}: ' + '; '.join(f'cam ({c["x"]:+.4f}, {c["y"]:+.4f}) yaw {math.degrees(c["yaw"]):.0f} deg, hfov '
                                   f'{math.degrees(2 * math.atan(c["W"] / 2 / c["fx"])):.1f} deg' for c in LAYOUTS[name]))
    for rd in sys.argv[2:]:
        run(name, rd)
