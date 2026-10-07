#!/usr/bin/env python3
"""ORACLE-A360: ORACLE-A applied through six virtual pinhole cameras around the ego (offline, masks only).
ROS 2 Humble system Python (numpy). Reads <drift_root>/sK/extract (scripts/drift_extract.py).

Cameras: the verified forward camera (fx 554.3827128226441, cx 320, 640 x 480, no distortion, so a horizontal
FOV of 2 atan(320 / fx) = 60.0 deg; camera_link = base_link + (0.570, 0, 0.070), identity rotation) copied five
times, yaw_k = 0, 60, 120, 180, 240, 300 deg.
  layout colocated (default, the owner's spec read literally): all six at the SAME offset base_link + (0.570, 0,
    0.070), optical axis along yaw_k. The six 60 deg fields tile 360 deg seamlessly about that one point.
  layout ring (--ring, sensitivity case): camera k at base_link + Rz(yaw_k) (0.570, 0, 0.070), looking outward.
    Neighbouring cameras' boundary rays at each seam are PARALLEL and 2 x 0.570 x sin 30 deg = 0.570 m apart, so
    every seam leaves a 0.57 m wide blind strip out to infinity.
Per scan and camera, exactly ORACLE-A (scripts/drift_masks.py / stage4_masks.py): the SUV's true footprint (visual
mesh extent x [-0.2036, 0.2147], y [-0.1057, 0.1113] in the SUV frame; for a 2D LiDAR only the horizontal extent
matters) is put into the camera frame with the true poses, clipped to x_c >= 0.05 m, projected with
u = cx - fx y_c / x_c, and the box [min u, max u] is clipped to the image. LiDAR returns are put into the same
camera frame; a return is inside the box when x_c > 0 and x1 <= u <= x2; nearest = min x_c inside; masked if
x_c <= nearest + tol. A return is masked by ORACLE-A360 if ANY camera masks it. tol = 0.6 m (owner decision
2026-10-07). Truth (ORACLE-B): return inside the SUV footprint grown by 0.15 m.
Misses (truth returns not masked) are classified per return:
  no FOV     : in no camera's field of view (x_c <= 0 or u outside 0..639 for all six): the near-body wedges
               between offset cameras
  no box     : in some camera's FOV, but that camera has no SUV box (the SUV's mesh box falls in another camera
               or behind the near plane)
  box edge   : in a camera's FOV with an SUV box, but u outside the box (beyond the projected mesh extent, i.e.
               in the 0.15 m truth margin, or a box clipped at a seam)
  depth gate : inside a camera's box in u, but x_c > nearest + tol in every such camera
  Each miss is also flagged "split" when the SUV's box appears in two or more cameras in that scan (seam).
  (Out of LiDAR range: none by construction, truth returns are LiDAR returns within 10 m.)
Usage: oracle_a360.py <drift_root> <out_dir> [tol] [--ring] [--only-forward]   (--only-forward: camera 0 only)
Writes <out_dir>/<run>/masks.npz (keys oracle_a360, oracle_b, per-camera cam<k>) and, without --only-forward,
<drift_root>/<run>/extract/masks_oracle_a360[_ring].npz (key oracle_a360[_ring]) for drift_make_bags.py --masks.
"""
import json, math, os, sys
import numpy as np

root, out = sys.argv[1], sys.argv[2]
args = [a for a in sys.argv[3:] if not a.startswith('--')]
TOL = float(args[0]) if args else 0.6
ONLY_FWD = '--only-forward' in sys.argv
RING = '--ring' in sys.argv
TAG = 'oracle_a360_ring' if RING else 'oracle_a360'
FX, CX, W = 554.3827128226441, 320.0, 640
MOUNT = (0.570, 0.0, 0.070)
YAWS = [0, 60, 120, 180, 240, 300] if not ONLY_FWD else [0]
FOOT_X, FOOT_Y = (-0.2036, 0.2147), (-0.1057, 0.1113)
B_MARGIN, CLIP_XC = 0.15, 0.05
CAMS = [(math.radians(y), MOUNT[0] * math.cos(math.radians(y)), MOUNT[0] * math.sin(math.radians(y))) if RING
        else (math.radians(y), MOUNT[0], MOUNT[1]) for y in YAWS]

print(f'ORACLE-A360 ({"ring" if RING else "colocated"} layout): {len(CAMS)} cameras, tol {TOL} m, '
      f'hfov {math.degrees(2 * math.atan(CX / FX)):.4f} deg')
for yd, (yaw, cx_, cy_) in zip(YAWS, CAMS):
    print(f'  cam{yd // 60}: yaw {yd:3d} deg, position in base_link (x, y, z) = ({cx_:+.4f}, {cy_:+.4f}, {MOUNT[2]:.3f}) m, '
          f'optical axis yaw {yd} deg, roll 0 pitch 0; covers bearing {yd - 30}..{yd + 30} deg about its own position')


def to_cam(bx, by, k):
    yaw, cx_, cy_ = CAMS[k]
    dx, dy = bx - cx_, by - cy_
    return dx * math.cos(yaw) + dy * math.sin(yaw) if np.isscalar(dx) else dx * np.cos(yaw) + dy * np.sin(yaw), \
        -dx * math.sin(yaw) + dy * math.cos(yaw) if np.isscalar(dx) else -dx * np.sin(yaw) + dy * np.cos(yaw)


def box(suv, ego, k):
    sx, sy, syaw = suv
    ex, ey, eyaw = ego
    poly = []
    for fx_, fy_ in ((FOOT_X[0], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[1]), (FOOT_X[0], FOOT_Y[1])):
        wx = sx + fx_ * np.cos(syaw) - fy_ * np.sin(syaw)
        wy = sy + fx_ * np.sin(syaw) + fy_ * np.cos(syaw)
        dx, dy = wx - ex, wy - ey
        bx = dx * np.cos(eyaw) + dy * np.sin(eyaw)
        by = -dx * np.sin(eyaw) + dy * np.cos(eyaw)
        poly.append(to_cam(bx, by, k))
    clipped = []
    for j in range(4):
        p, q = poly[j], poly[(j + 1) % 4]
        pin, qin = p[0] >= CLIP_XC, q[0] >= CLIP_XC
        if pin:
            clipped.append(p)
        if pin != qin:
            f = (CLIP_XC - p[0]) / (q[0] - p[0])
            clipped.append((CLIP_XC, p[1] + f * (q[1] - p[1])))
    if not clipped:
        return None
    us = [CX - FX * y / x for x, y in clipped]
    x1, x2 = max(min(us), 0.0), min(max(us), W - 1.0)
    return (x1, x2) if x1 <= x2 else None


tot = dict(truth=0, masked=0, correct=0, miss_nofov=0, miss_nobox=0, miss_edge=0, miss_gate=0, miss_split=0)
for k in range(1, 6):
    run = f's{k}'
    z = np.load(os.path.join(root, run, 'extract', 'scans.npz'))
    R, ego, suv = z['ranges'], z['ego'], z['suv']
    N, M = R.shape
    mask = np.zeros((N, M), bool); truth_m = np.zeros((N, M), bool)
    percam = {f'cam{YAWS[c] // 60}': np.zeros((N, M), bool) for c in range(len(CAMS))}
    cnt = dict(truth=0, masked=0, correct=0, miss_nofov=0, miss_nobox=0, miss_edge=0, miss_gate=0, miss_split=0, split_scans=0)
    for i in range(N):
        ang = z['angle_min'][i] + z['angle_inc'][i] * np.arange(M)
        finite = np.isfinite(R[i]); rr = np.where(finite, R[i], 0.0)
        bxp, byp = rr * np.cos(ang), rr * np.sin(ang)
        truth = np.zeros(M, bool)
        if not np.isnan(suv[i, 0]):
            a = ego[i, 2] + ang
            wx, wy = ego[i, 0] + rr * np.cos(a), ego[i, 1] + rr * np.sin(a)
            dx, dy = wx - suv[i, 0], wy - suv[i, 1]
            lx = dx * np.cos(suv[i, 2]) + dy * np.sin(suv[i, 2]); ly = -dx * np.sin(suv[i, 2]) + dy * np.cos(suv[i, 2])
            truth = finite & (lx >= FOOT_X[0] - B_MARGIN) & (lx <= FOOT_X[1] + B_MARGIN) & \
                (ly >= FOOT_Y[0] - B_MARGIN) & (ly <= FOOT_Y[1] + B_MARGIN)
        infov = np.zeros(M, bool); inbox_fov_nobox = np.zeros(M, bool); inbox_edge = np.zeros(M, bool); inbox_u = np.zeros(M, bool)
        nbox = 0
        m = np.zeros(M, bool)
        for c in range(len(CAMS)):
            xc, yc = to_cam(bxp, byp, c)
            with np.errstate(divide='ignore', invalid='ignore'):
                u = np.where(xc > 0, CX - FX * yc / np.where(xc > 0, xc, 1.0), np.nan)
            fov = finite & (xc > 0) & (u >= 0) & (u <= W - 1)
            infov |= fov
            b = None if np.isnan(suv[i, 0]) else box(suv[i], ego[i], c)
            if b is None:
                inbox_fov_nobox |= fov
                continue
            nbox += 1
            inside = finite & (xc > 0) & (u >= b[0]) & (u <= b[1])
            inbox_u |= inside
            inbox_edge |= fov & ~inside
            if inside.any():
                mc = inside & (xc <= xc[inside].min() + TOL)
                percam[f'cam{YAWS[c] // 60}'][i] = mc
                m |= mc
        mask[i] = m; truth_m[i] = truth
        miss = truth & ~m
        cnt['truth'] += int(truth.sum()); cnt['masked'] += int(m.sum()); cnt['correct'] += int((m & truth).sum())
        gate = miss & inbox_u
        edge = miss & ~inbox_u & inbox_edge
        nobox = miss & ~inbox_u & ~inbox_edge & infov
        nofov = miss & ~infov
        cnt['miss_gate'] += int(gate.sum()); cnt['miss_edge'] += int(edge.sum())
        cnt['miss_nobox'] += int(nobox.sum()); cnt['miss_nofov'] += int(nofov.sum())
        if nbox >= 2:
            cnt['split_scans'] += 1
            cnt['miss_split'] += int(miss.sum())
    od = os.path.join(out, run); os.makedirs(od, exist_ok=True)
    np.savez_compressed(os.path.join(od, 'masks.npz'), stamps=z['stamps'], oracle_a360=mask, oracle_b=truth_m, **percam)
    if not ONLY_FWD:
        p = os.path.join(root, run, 'extract', f'masks_{TAG}.npz')
        if os.path.exists(p):
            sys.exit(f'{p} exists, refusing to overwrite')
        np.savez_compressed(p, stamps=z['stamps'], **{TAG: mask})
    miss = cnt['truth'] - cnt['correct']
    print(f'{run}: {N} scans; truth {cnt["truth"]}; masked {cnt["masked"]}, correct {cnt["correct"]}, wrong '
          f'{cnt["masked"] - cnt["correct"]}; recall all {100 * cnt["correct"] / cnt["truth"]:.2f} %; misses {miss}: no FOV '
          f'{cnt["miss_nofov"]}, no box {cnt["miss_nobox"]}, box edge {cnt["miss_edge"]}, depth gate {cnt["miss_gate"]}; '
          f'scans with the SUV box in >= 2 cameras {cnt["split_scans"]} (misses in them {cnt["miss_split"]})')
    for kk in tot:
        tot[kk] += cnt[kk]
miss = tot['truth'] - tot['correct']
print(f'TOTAL s1-s5: truth {tot["truth"]}, masked {tot["masked"]}, correct {tot["correct"]}, wrong {tot["masked"] - tot["correct"]}; '
      f'precision {100 * tot["correct"] / max(tot["masked"], 1):.2f} %; recall all {100 * tot["correct"] / tot["truth"]:.2f} %; '
      f'misses {miss}: no FOV {tot["miss_nofov"]} ({100 * tot["miss_nofov"] / max(miss, 1):.1f} %), no box {tot["miss_nobox"]} '
      f'({100 * tot["miss_nobox"] / max(miss, 1):.1f} %), box edge {tot["miss_edge"]} ({100 * tot["miss_edge"] / max(miss, 1):.1f} %), '
      f'depth gate {tot["miss_gate"]} ({100 * tot["miss_gate"] / max(miss, 1):.1f} %); misses in seam-split scans {tot["miss_split"]}')
