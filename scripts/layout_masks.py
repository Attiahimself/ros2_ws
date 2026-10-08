#!/usr/bin/env python3
"""Oracle masks for camera layouts (offline, s1-s5). ROS 2 Humble system Python (numpy).

Every layout uses the ORACLE method: a perfect box from the SUV's TRUE pose, depth gate 0.6 m, a return is masked if
ANY camera masks it. Truth = ORACLE-B (SUV footprint grown by 0.15 m, true poses), as in every earlier analysis.
Pinhole camera (as ORACLE-A, scripts/drift_masks.py): the SUV's visual-mesh footprint (x [-0.2036, 0.2147],
y [-0.1057, 0.1113] in the SUV frame) is put into the camera frame, clipped at x_c >= 0.05 m, projected with
u = cx - fx y_c / x_c, cx = width / 2, and its [min u, max u] clipped to the image is the box. Returns are put into
the same frame; inside = x_c > 0 and x1 <= u <= x2; nearest = min x_c inside; masked if x_c <= nearest + 0.6.
  60 deg camera: the verified forward camera, 640 x 480, fx = 554.3827128226441 (hfov 59.99 deg)
  90 deg camera: 960 x 720, fx = 480 (= 480 / tan 45 deg, hfov exactly 90 deg); same mount convention
Panoramic camera (L4): one 360 deg camera at a point. Box = the angular interval the footprint covers as seen from
that point (bearings of its corners, minimal arc); inside = bearing within the interval; nearest = min RANGE from
the point inside; masked if range <= nearest + 0.6. Differences to ORACLE-A360 (six 60 deg pinholes at the same
point): one box and one gate instead of six (no seams), and the gate is on range from the point instead of each
pinhole's forward depth x_c; there is no near-plane clip.
Mounts (z = 0.070 m, roll = pitch = 0 for all; positions in base_link):
  FRONT : (+0.5700, 0), yaw 0      the current camera_link mount
  REAR  : (-0.2167, 0), yaw 180    the front mount mirrored about the chassis centre (collision box centre x
          0.17635, length 0.3865: front face +0.3696, rear face -0.0169); the front camera sits 0.2004 m ahead of
          the front face, the rear one 0.2004 m behind the rear face. Same rear pose for L2a and L2b.
Layouts: l1a 1 x 60 front | l1b 1 x 90 front | l2a 60 front + 60 rear | l2b 90 front + 90 rear |
         l3 4 x 90 at FRONT, yaw 0/90/180/270 | l4 1 x 360 panoramic at FRONT |
         check_a360 6 x 60 at FRONT, yaw 0/60/../300 (regression against scripts/oracle_a360.py only)
Misses (SUV returns not masked) are classified: no FOV (in no camera's field of view), no box (in a camera's
view, but that camera has no SUV box), box edge (in view with a box, outside its u / bearing range), depth gate
(inside a box, beyond nearest + 0.6 in every such camera). Every miss also gets its bearing from base_link
(0 = ahead, + = left), binned |bearing| 0-30 / 30-60 / 60-90 / 90-120 / 120-150 / 150-180 deg.
Usage: layout_masks.py <drift_root> <out_dir> <layout> [<layout> ...]
Writes <out_dir>/<layout>/<run>/masks.npz (key mask, truth) and, except for check_a360,
<drift_root>/<run>/extract/masks_<layout>.npz (key <layout>) for drift_make_bags.py --masks.
"""
import math, os, sys
import numpy as np

root, out, layouts = sys.argv[1], sys.argv[2], sys.argv[3:]
TOL, CLIP_XC, B_MARGIN = 0.6, 0.05, 0.15
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
FRONT, REAR = (0.5700, 0.0, 0.0), (2 * 0.17635 - 0.5700, 0.0, 180.0)
C60 = dict(fx=554.3827128226441, W=640)
C90 = dict(fx=480.0, W=960)


def cam(mount, yaw_add, spec):
    return dict(x=mount[0], y=mount[1], yaw=math.radians(mount[2] + yaw_add), **spec)


LAYOUTS = {
    'l1a': [cam(FRONT, 0, C60)],
    'l1b': [cam(FRONT, 0, C90)],
    'l2a': [cam(FRONT, 0, C60), cam(REAR, 0, C60)],
    'l2b': [cam(FRONT, 0, C90), cam(REAR, 0, C90)],
    'l3': [cam(FRONT, a, C90) for a in (0, 90, 180, 270)],
    'l4': 'panoramic',
    'check_a360': [cam(FRONT, a, C60) for a in (0, 60, 120, 180, 240, 300)],
}
BINS = [(0, 30), (30, 60), (60, 90), (90, 120), (120, 150), (150, 181)]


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


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def run_layout(name):
    L = LAYOUTS[name]
    tot = dict(truth=0, masked=0, correct=0, nofov=0, nobox=0, edge=0, gate=0)
    tot_bins = np.zeros(len(BINS), int); truth_bins = np.zeros(len(BINS), int)
    for k in range(1, 6):
        run = f's{k}'
        z = np.load(os.path.join(root, run, 'extract', 'scans.npz'))
        R, ego, suv = z['ranges'], z['ego'], z['suv']
        N, M = R.shape
        mask = np.zeros((N, M), bool); truth_m = np.zeros((N, M), bool)
        for i in range(N):
            ang = z['angle_min'][i] + z['angle_inc'][i] * np.arange(M)
            finite = np.isfinite(R[i]); rr = np.where(finite, R[i], 0.0)
            bx, by = rr * np.cos(ang), rr * np.sin(ang)
            truth = np.zeros(M, bool)
            have = not np.isnan(suv[i, 0])
            if have:
                a = ego[i, 2] + ang
                wx, wy = ego[i, 0] + rr * np.cos(a), ego[i, 1] + rr * np.sin(a)
                dx, dy = wx - suv[i, 0], wy - suv[i, 1]
                lx = dx * np.cos(suv[i, 2]) + dy * np.sin(suv[i, 2]); ly = -dx * np.sin(suv[i, 2]) + dy * np.cos(suv[i, 2])
                truth = finite & (lx >= FOOT_X[0] - B_MARGIN) & (lx <= FOOT_X[1] + B_MARGIN) & \
                    (ly >= FOOT_Y[0] - B_MARGIN) & (ly <= FOOT_Y[1] + B_MARGIN)
                cb = corners_base(suv[i], ego[i])
            m = np.zeros(M, bool); infov = np.zeros(M, bool); fov_nobox = np.zeros(M, bool)
            inbox = np.zeros(M, bool); fov_box_out = np.zeros(M, bool)
            if L == 'panoramic':
                infov = finite.copy()
                if have:
                    phi = np.arctan2(by - FRONT[1], bx - FRONT[0]); rho = np.hypot(bx - FRONT[0], by - FRONT[1])
                    cphi = [math.atan2(y - FRONT[1], x - FRONT[0]) for x, y in cb]
                    d = [wrap(p - cphi[0]) for p in cphi]
                    lo, span = cphi[0] + min(d), max(d) - min(d)
                    inside = finite & (wrap(phi - lo) >= 0) & (wrap(phi - lo) <= span)
                    inbox = inside; fov_box_out = finite & ~inside
                    if inside.any():
                        m = inside & (rho <= rho[inside].min() + TOL)
                else:
                    fov_nobox = finite.copy()
            else:
                for c in L:
                    xc, yc = to_cam(bx, by, c)
                    with np.errstate(divide='ignore', invalid='ignore'):
                        u = np.where(xc > 0, c['W'] / 2.0 - c['fx'] * yc / np.where(xc > 0, xc, 1.0), np.nan)
                    fov = finite & (xc > 0) & (u >= 0) & (u <= c['W'] - 1)
                    infov |= fov
                    b = pin_box(cb, c) if have else None
                    if b is None:
                        fov_nobox |= fov; continue
                    inside = finite & (xc > 0) & (u >= b[0]) & (u <= b[1])
                    inbox |= inside; fov_box_out |= fov & ~inside
                    if inside.any():
                        m |= inside & (xc <= xc[inside].min() + TOL)
            mask[i] = m; truth_m[i] = truth
            miss = truth & ~m
            tot['truth'] += int(truth.sum()); tot['masked'] += int(m.sum()); tot['correct'] += int((m & truth).sum())
            tot['gate'] += int((miss & inbox).sum())
            tot['edge'] += int((miss & ~inbox & fov_box_out).sum())
            tot['nobox'] += int((miss & ~inbox & ~fov_box_out & infov).sum())
            tot['nofov'] += int((miss & ~infov).sum())
            bear = np.abs(np.degrees(ang))
            for bi, (lo_, hi_) in enumerate(BINS):
                sel = (bear >= lo_) & (bear < hi_)
                tot_bins[bi] += int((miss & sel).sum()); truth_bins[bi] += int((truth & sel).sum())
        od = os.path.join(out, name, run); os.makedirs(od, exist_ok=True)
        np.savez_compressed(os.path.join(od, 'masks.npz'), stamps=z['stamps'], mask=mask, truth=truth_m)
        if name != 'check_a360':
            p = os.path.join(root, run, 'extract', f'masks_{name}.npz')
            if os.path.exists(p):
                sys.exit(f'{p} exists, refusing to overwrite')
            np.savez_compressed(p, stamps=z['stamps'], **{name: mask})
        print(f'  {name} {run}: masked {int(mask.sum())}, correct {int((mask & truth_m).sum())}, truth {int(truth_m.sum())}')
    miss = tot['truth'] - tot['correct']
    print(f'{name}: truth {tot["truth"]}, masked {tot["masked"]}, correct {tot["correct"]}, wrong {tot["masked"] - tot["correct"]}, '
          f'precision {100 * tot["correct"] / max(tot["masked"], 1):.2f} %, share of SUV returns masked '
          f'{100 * tot["correct"] / tot["truth"]:.2f} % | misses {miss}: no FOV {tot["nofov"]}, no box {tot["nobox"]}, '
          f'box edge {tot["edge"]}, depth gate {tot["gate"]}')
    print(f'   misses / SUV returns by |bearing| from base_link: ' + ', '.join(
        f'{lo}-{min(hi, 180)} deg {tot_bins[b]}/{truth_bins[b]}' for b, (lo, hi) in enumerate(BINS)))


if __name__ == '__main__':
    for nm, L in LAYOUTS.items():
        if L != 'panoramic':
            print(f'{nm}: ' + '; '.join(f'cam at ({c["x"]:+.4f}, {c["y"]:+.4f}, 0.070) yaw {math.degrees(c["yaw"]):.0f} deg, '
                                       f'{c["W"]}x{int(c["W"] * 0.75)} fx {c["fx"]:.4f} hfov {math.degrees(2 * math.atan(c["W"] / 2 / c["fx"])):.2f} deg'
                                       for c in L))
        else:
            print(f'{nm}: one 360 deg panoramic camera at ({FRONT[0]:+.4f}, {FRONT[1]:+.4f}, 0.070); angular box, range gate')
    for nm in layouts:
        run_layout(nm)
