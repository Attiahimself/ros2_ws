#!/usr/bin/env python3
"""Offline YOLOv8n detectability test on one recorded SUV pass.

Runs in the isolated venv ~/venvs/yolo_eval (no ROS imports, no system site-packages). Reads the
dataset written by scripts/record_yolo_dataset.py, computes the geometric ground truth for every
frame, runs YOLOv8n at conf 0.05 for each requested imgsz, and prints one raw report.

Ground truth, using the sign convention verified for this project (u = cx - fx*y_c/x_c):
  camera world position = ego spawn (-9.0, -0.8, 0.0625) + camera offset (0.57, 0, 0.07)
  the SUV's /crossing_vehicle/odom x is distance travelled in its OWN frame (it spawns at world
  x = 9 with yaw = pi and drives -X), so world_x = 9 - odom_x and world_y = 0.8 - odom_y
  x_cam = world_x - cam_x, y_cam = world_y - cam_y, range d = hypot(x_cam, y_cam)
  theta = atan2(y_cam, x_cam), u = cx - fx*tan(theta), width_px = fx * suv_width / d

A detection is a HIT if its box overlaps [u - width_px/2, u + width_px/2] horizontally. Hits are
counted as vehicle hits when the class is car/truck/bus/motorcycle; overlapping boxes of any other
class are reported separately (what the toy SUV gets called). Every box that does not overlap the
expected interval is a false positive.

MASKING MODE (--masking <imgsz> <conf>): instead of the detectability tables, replay the masking
that cross_modal_scan_filter.py would have done, per frame, using THIS frame's ego pose and THIS
frame's raw /scan, with YOLOv8n boxes of ANY class in place of the MOG2 contours. The projection and
the depth gate are copied from the node's current source (cross_modal_scan_filter.py lines 95-118):
  x_c = r*cos(angle) - camera_offset_x, y_c = r*sin(angle) - camera_offset_y, keep x_c > 0
  u = cx - fx*y_c/x_c, a return is inside a box when box_x1 <= u <= box_x2
  nearest = min(x_c) inside that box, mask every inside return with x_c <= nearest + depth_tolerance
Ground truth for "this return is the SUV" is the odometry box rule used since 2026-09-16: transform
the return to world with the ego pose, and accept it when it lies within 0.6 m in x and 0.25 m in y
of the SUV's odometry centre. Precision = correct/masked, recall = correct/ground truth, which is the
same pair of definitions behind the 97.2% parked-ego figure.

Flat script, no function definitions.
Usage: eval_yolov8n_offline.py <dataset_dir> <weights.pt> <out_csv_prefix> [imgsz ...]
       eval_yolov8n_offline.py <dataset_dir> <weights.pt> <out_csv_prefix> --masking <imgsz> <conf>
"""
import sys, os, csv, json, math, time, statistics, collections
import numpy as np
import torch
from ultralytics import YOLO

data_dir = sys.argv[1]
weights = sys.argv[2]
out_prefix = sys.argv[3]
masking_mode = '--masking' in sys.argv
if masking_mode:
    m_at = sys.argv.index('--masking')
    MASK_IMGSZ, MASK_CONF = int(sys.argv[m_at + 1]), float(sys.argv[m_at + 2])
    sizes = []
else:
    sizes = [int(a) for a in sys.argv[4:]] or [640, 1280]
# the node's own parameter defaults, read from cross_modal_scan_filter.py
CAM_OFF_X, CAM_OFF_Y, DEPTH_TOL = 0.57, 0.0, 0.8
GT_DX, GT_DY = 0.6, 0.25       # odometry box rule for "this scan return is the SUV"

FX = 554.3827   # fallback only: the 60 deg value, used when a dataset predates camera_info.json
CX = 320.0
SUV_WIDTH = 0.217          # measured from the mesh: 0.2170 m across
EGO = (-9.0, -0.8, 0.0625)  # world spawn pose, ego_move:=false
CAM_OFF = (0.57, 0.0, 0.07)
CAM_X = EGO[0] + CAM_OFF[0]
CAM_Y = EGO[1] + CAM_OFF[1]
SUV_SPAWN_X, SUV_SPAWN_Y = 9.0, 0.8
WALL_STOP_ODOM = 18.84      # odom x beyond which the SUV is against the west wall and its wheel
                            # odometry keeps integrating while the vehicle is stopped
VEHICLE = ('car', 'truck', 'bus', 'motorcycle')
BINS = ((18.0, 14.0), (14.0, 10.0), (10.0, 8.0), (8.0, 6.0), (6.0, 4.0), (4.0, 2.0), (2.0, 0.0))

cam_info_path = os.path.join(data_dir, 'camera_info.json')
if os.path.exists(cam_info_path):
    _ci = json.load(open(cam_info_path))
    FX, CX = float(_ci['fx']), float(_ci['cx'])
    CAM_SOURCE = (f'live /camera_info recorded with the dataset: fx {FX}, cx {CX}, '
                  f'{_ci["width"]}x{_ci["height"]}, distortion {_ci["distortion_model"]} {_ci["d"]}')
else:
    CAM_SOURCE = (f'NO camera_info.json in this dataset; falling back to the hardcoded 60 deg values '
                  f'fx {FX}, cx {CX}')
print(f'dataset   : {data_dir}')
print(f'intrinsics: {CAM_SOURCE}')
print(f'weights   : {weights}')
print(f'device    : {torch.cuda.get_device_name(0) if torch.cuda.is_available() else "CPU"}  '
      f'torch {torch.__version__}  cuda_available {torch.cuda.is_available()}')
print(f'constants : fx {FX}, cx {CX}, suv_width {SUV_WIDTH} m, camera world ({CAM_X}, {CAM_Y}), '
      f'conf 0.05, imgsz {sizes}')

rows = list(csv.DictReader(open(os.path.join(data_dir, 'frames.csv'))))
moving_ego = 'ego_x' in rows[0]
print(f'\nframes in frames.csv: {len(rows)}   ego pose per frame: {moving_ego}')

gt = []
gt_behind = []   # masking mode: frames where the SUV is behind the camera plane or beyond 18 m.
                 # They carry no detectable SUV, so anything masked there is a false removal.
n_behind = n_wall = 0
for r in rows:
    s = float(r['suv_x'])
    if not moving_ego and s > WALL_STOP_ODOM:
        n_wall += 1
        continue
    wx = SUV_SPAWN_X - s
    wy = SUV_SPAWN_Y - float(r['suv_y'])
    if moving_ego:
        ex, ey, ea = float(r['ego_x']), float(r['ego_y']), float(r['ego_yaw'])
        cam_x = ex + CAM_OFF[0] * math.cos(ea) - CAM_OFF[1] * math.sin(ea)
        cam_y = ey + CAM_OFF[0] * math.sin(ea) + CAM_OFF[1] * math.cos(ea)
        dx, dy = wx - cam_x, wy - cam_y
        xc = dx * math.cos(ea) + dy * math.sin(ea)
        yc = -dx * math.sin(ea) + dy * math.cos(ea)
    else:
        ex, ey, ea = EGO[0], EGO[1], 0.0
        xc = wx - CAM_X
        yc = wy - CAM_Y
    d = math.hypot(xc, yc)
    if xc <= 0.0 or d > 18.0:
        if xc <= 0.0:
            n_behind += 1
        if masking_mode and moving_ego:
            gt_behind.append({'png': r['png'], 'stamp': float(r['image_stamp_sim_s']), 'odom_x': s,
                              'world_x': wx, 'world_y': wy, 'ego': (ex, ey, ea), 'x_cam': xc,
                              'y_cam': yc, 'd': d, 'theta': math.atan2(yc, xc), 'u': float('nan'),
                              'w': float('nan'), 'scan_index': int(r['scan_index']),
                              'scan_dt': float(r['scan_minus_image_s'])})
        continue
    th = math.atan2(yc, xc)
    g = {'png': r['png'], 'stamp': float(r['image_stamp_sim_s']), 'odom_x': s,
         'world_x': wx, 'world_y': wy, 'ego': (ex, ey, ea), 'x_cam': xc, 'y_cam': yc,
         'd': d, 'theta': th, 'u': CX - FX * math.tan(th), 'w': FX * SUV_WIDTH / d}
    if moving_ego:
        g['scan_index'] = int(r['scan_index'])
        g['scan_dt'] = float(r['scan_minus_image_s'])
    gt.append(g)
print(f'usable frames: {len(gt)}   (excluded: {n_wall} with odom x > {WALL_STOP_ODOM} m, i.e. the SUV '
      f'stopped against the west wall while its wheel odometry kept integrating; '
      f'{n_behind} with the SUV behind the camera plane)')
if gt:
    print(f'range covered: {max(g["d"] for g in gt):.2f} m down to {min(g["d"] for g in gt):.2f} m  '
          f'(sim stamps {gt[0]["stamp"]:.2f} .. {gt[-1]["stamp"]:.2f} s)')
    print(f'first usable frame: {gt[0]["png"]} d {gt[0]["d"]:.2f} m u {gt[0]["u"]:.1f} px '
          f'w {gt[0]["w"]:.1f} px | last: {gt[-1]["png"]} d {gt[-1]["d"]:.2f} m u {gt[-1]["u"]:.1f} px '
          f'w {gt[-1]["w"]:.1f} px')



if masking_mode:
    scans = np.load(os.path.join(data_dir, 'scans.npz'))
    ranges_all = scans['ranges']
    a0, da = float(scans['angle_min']), float(scans['angle_increment'])
    print(f'\n{"="*104}\nMASKING REPLAY: YOLOv8n boxes (ANY class) through the node\'s projection + depth gate'
          f'\n{"="*104}')
    print(f'scans.npz: {ranges_all.shape[0]} scans x {ranges_all.shape[1]} beams, angle_min {a0:.6f}, '
          f'angle_increment {da:.6f}, frame {str(scans["frame_id"])}')
    print(f'imgsz {MASK_IMGSZ}, conf {MASK_CONF}, camera offset ({CAM_OFF_X}, {CAM_OFF_Y}), '
          f'depth_tolerance {DEPTH_TOL} m, ground-truth box +-{GT_DX} m in x, +-{GT_DY} m in y')
    model = YOLO(weights)
    per_frame = []
    _ = model.predict(os.path.join(data_dir, 'frames', gt[0]['png']), imgsz=MASK_IMGSZ,
                      conf=MASK_CONF, device=0, verbose=False)
    torch.cuda.synchronize()
    t_start = time.perf_counter()
    for g in gt + gt_behind:
        res = model.predict(os.path.join(data_dir, 'frames', g['png']), imgsz=MASK_IMGSZ,
                            conf=MASK_CONF, device=0, verbose=False)[0]
        boxes = [(float(b.xyxy[0][0]), float(b.xyxy[0][2])) for b in res.boxes]
        rr = ranges_all[g['scan_index']]
        ex, ey, ea = g['ego']
        ce, se = math.cos(ea), math.sin(ea)
        projected, truth = [], set()
        for i, r in enumerate(rr):
            if not math.isfinite(r):
                continue
            ang = a0 + i * da
            x_l, y_l = r * math.cos(ang), r * math.sin(ang)
            x_c = x_l - CAM_OFF_X
            y_c = y_l - CAM_OFF_Y
            if x_c > 0.0:
                projected.append((i, CX - FX * y_c / x_c, x_c))
            wx = ex + x_l * ce - y_l * se
            wy = ey + x_l * se + y_l * ce
            if abs(wx - g['world_x']) <= GT_DX and abs(wy - g['world_y']) <= GT_DY:
                truth.add(i)
        masked = set()
        for bx1, bx2 in boxes:
            inside = [(i, x_c) for i, u, x_c in projected if bx1 <= u <= bx2]
            if not inside:
                continue
            nearest = min(x_c for _, x_c in inside)
            masked.update(i for i, x_c in inside if x_c <= nearest + DEPTH_TOL)
        per_frame.append({'png': g['png'], 'd': g['d'], 'n_boxes': len(boxes),
                          'masked': masked, 'truth': truth,
                          'correct': masked & truth, 'wrong': masked - truth,
                          'missed': truth - masked, 'scan_dt': g.get('scan_dt', 0.0),
                          'behind': g['x_cam'] <= 0.0 or g['d'] > 18.0})
    torch.cuda.synchronize()
    print(f'{len(per_frame)} frames replayed in {time.perf_counter() - t_start:.1f} s '
          f'({len(gt)} with the SUV in front of the camera, {len(gt_behind)} with it behind or beyond 18 m)')
    ahead = [f for f in per_frame if not f['behind']]
    behind = [f for f in per_frame if f['behind']]
    per_frame = ahead
    tm = sum(len(f['masked']) for f in per_frame)
    tt = sum(len(f['truth']) for f in per_frame)
    tc = sum(len(f['correct']) for f in per_frame)
    tw = sum(len(f['wrong']) for f in per_frame)
    tmi = sum(len(f['missed']) for f in per_frame)
    print(f'\nTOTALS: masked {tm}, ground truth {tt}, correct {tc}, wrongly removed {tw}, missed {tmi}')
    print(f'  precision = correct/masked = {100.0*tc/tm:.1f}%   (parked-ego MOG2 baseline: 97.2%)'
          if tm else '  precision undefined: nothing was masked')
    print(f'  recall    = correct/truth  = {100.0*tc/tt:.1f}%' if tt else '  recall undefined')
    print(f'\n{"range bin":>12} {"frames":>7} {"masked":>8} {"truth":>7} {"correct":>8} {"wrong":>7} '
          f'{"missed":>7} {"precision":>10} {"recall":>8}   frames with any wrongly removed point')
    for hi_m, lo_m in BINS:
        sel = [f for f in per_frame if lo_m < f['d'] <= hi_m]
        if not sel:
            print(f'{f"{lo_m:.0f}-{hi_m:.0f} m":>12} {0:>7}   (no frames)')
            continue
        m_ = sum(len(f['masked']) for f in sel)
        t_ = sum(len(f['truth']) for f in sel)
        c_ = sum(len(f['correct']) for f in sel)
        w_ = sum(len(f['wrong']) for f in sel)
        mi = sum(len(f['missed']) for f in sel)
        nw = sum(1 for f in sel if f['wrong'])
        print(f'{f"{lo_m:.0f}-{hi_m:.0f} m":>12} {len(sel):>7} {m_:>8} {t_:>7} {c_:>8} {w_:>7} {mi:>7} '
              f'{(f"{100.0*c_/m_:.1f}%" if m_ else "-"):>10} {(f"{100.0*c_/t_:.1f}%" if t_ else "-"):>8}'
              f'   {nw}')
    bm = sum(len(f['masked']) for f in behind)
    bw = sum(len(f['wrong']) for f in behind)
    bt = sum(len(f['truth']) for f in behind)
    print(f'\nframes with the SUV BEHIND the camera plane or beyond 18 m ({len(behind)} frames, the rest '
          f'of the run):\n  masked {bm}, of which wrongly removed {bw}; ground-truth SUV returns present '
          f'{bt} (unmaskable: a forward camera cannot see them)')
    print(f'  frames with any masked point there: {sum(1 for f in behind if f["masked"])}')
    if bm:
        print(f'  combined precision over the WHOLE run: '
              f'{100.0*(tc + sum(len(f["correct"]) for f in behind))/(tm + bm):.1f}%')
    worst = sorted((f for f in per_frame + behind if f['wrong']), key=lambda f: -len(f['wrong']))[:12]
    print(f'\nframes with the most wrongly removed points (png, SUV range, boxes, masked, wrong, scan gap ms):')
    for f in worst:
        print(f'   {f["png"]}  d {f["d"]:5.2f} m  boxes {f["n_boxes"]:2d}  masked {len(f["masked"]):3d}  '
              f'wrong {len(f["wrong"]):3d}  scan gap {f["scan_dt"]*1000:+6.1f} ms')
    with open(f'{out_prefix}_masking_imgsz{MASK_IMGSZ}_conf{MASK_CONF}.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['png', 'suv_range_m', 'n_boxes', 'n_masked', 'n_truth', 'n_correct', 'n_wrong',
                    'n_missed', 'scan_minus_image_s'])
        for f in per_frame:
            w.writerow([f['png'], f'{f["d"]:.3f}', f['n_boxes'], len(f['masked']), len(f['truth']),
                        len(f['correct']), len(f['wrong']), len(f['missed']), f'{f["scan_dt"]:.3f}'])
    print(f'\nwrote {out_prefix}_masking_imgsz{MASK_IMGSZ}_conf{MASK_CONF}.csv')

model = YOLO(weights)
names = model.names
for imgsz in sizes:
    print(f'\n{"="*100}\nIMGSZ {imgsz}, conf 0.05\n{"="*100}')
    per_frame = []
    fp_rows = []
    hit_rows = []
    # warm up so the first frame does not carry CUDA/cuDNN initialisation
    _ = model.predict(os.path.join(data_dir, 'frames', gt[0]['png']), imgsz=imgsz, conf=0.05,
                      device=0, verbose=False)
    torch.cuda.synchronize()
    for g in gt:
        p = os.path.join(data_dir, 'frames', g['png'])
        t0 = time.perf_counter()
        res = model.predict(p, imgsz=imgsz, conf=0.05, device=0, verbose=False)[0]
        torch.cuda.synchronize()
        dt = (time.perf_counter() - t0) * 1000.0
        lo, hi = g['u'] - g['w'] / 2.0, g['u'] + g['w'] / 2.0
        veh_hit_conf, any_hit = None, []
        n_fp = 0
        for b in res.boxes:
            x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].tolist()]
            cls = names[int(b.cls[0])]
            cf = float(b.conf[0])
            overlap = (x1 <= hi) and (x2 >= lo)
            if overlap:
                any_hit.append((cls, cf, x1, x2))
                if cls in VEHICLE and (veh_hit_conf is None or cf > veh_hit_conf):
                    veh_hit_conf = cf
            else:
                n_fp += 1
                fp_rows.append((g['png'], f'{g["d"]:.2f}', cls, f'{cf:.3f}',
                                f'{x1:.0f}', f'{y1:.0f}', f'{x2:.0f}', f'{y2:.0f}',
                                f'{lo:.0f}', f'{hi:.0f}'))
        for cls, cf, x1, x2 in any_hit:
            hit_rows.append((g['png'], f'{g["d"]:.2f}', cls, f'{cf:.3f}', f'{x1:.0f}', f'{x2:.0f}',
                             f'{lo:.0f}', f'{hi:.0f}', 'vehicle' if cls in VEHICLE else 'other'))
        per_frame.append({'png': g['png'], 'd': g['d'], 'u': g['u'], 'w': g['w'], 'ms': dt,
                          'veh': veh_hit_conf, 'any': any_hit, 'nfp': n_fp,
                          'speed': res.speed})
    ms = [f['ms'] for f in per_frame]
    infer = [f['speed']['inference'] for f in per_frame]
    print(f'inference timing over {len(per_frame)} frames (GPU): '
          f'end-to-end predict() median {statistics.median(ms):.2f} ms, mean {statistics.mean(ms):.2f} ms, '
          f'min {min(ms):.2f}, max {max(ms):.2f}  | ultralytics-reported inference only: '
          f'median {statistics.median(infer):.2f} ms, mean {statistics.mean(infer):.2f} ms')
    print(f'\n{"range bin":>12} {"frames":>7} {"veh hits":>9} {"hit rate":>9} {"med conf":>9} '
          f'{"any-class hits":>15} {"FP/frame":>9}   class histogram of overlapping boxes')
    for hi_m, lo_m in BINS:
        sel = [f for f in per_frame if lo_m < f['d'] <= hi_m]
        if not sel:
            print(f'{f"{lo_m:.0f}-{hi_m:.0f} m":>12} {0:>7}   (no frames in this bin)')
            continue
        hits = [f for f in sel if f['veh'] is not None]
        anyh = [f for f in sel if f['any']]
        confs = [f['veh'] for f in hits]
        hist = collections.Counter(c for f in sel for c, _, _, _ in f['any'])
        fps = sum(f['nfp'] for f in sel) / len(sel)
        med = f'{statistics.median(confs):.3f}' if confs else '-'
        print(f'{f"{lo_m:.0f}-{hi_m:.0f} m":>12} {len(sel):>7} {len(hits):>9} '
              f'{100.0*len(hits)/len(sel):>8.1f}% {med:>9} {len(anyh):>15} {fps:>9.2f}   '
              f'{dict(hist.most_common())}')
    tot_hits = sum(1 for f in per_frame if f['veh'] is not None)
    tot_any = sum(1 for f in per_frame if f['any'])
    tot_fp = sum(f['nfp'] for f in per_frame)
    allhist = collections.Counter(c for f in per_frame for c, _, _, _ in f['any'])
    print(f'\nTOTAL: {len(per_frame)} frames, vehicle-class hits {tot_hits} ({100.0*tot_hits/len(per_frame):.1f}%), '
          f'any-class hits {tot_any} ({100.0*tot_any/len(per_frame):.1f}%), '
          f'false positives {tot_fp} ({tot_fp/len(per_frame):.2f} per frame)')
    print(f'class histogram of every box overlapping the expected SUV interval: {dict(allhist.most_common())}')
    fphist = collections.Counter(r[2] for r in fp_rows)
    print(f'class histogram of false positives: {dict(fphist.most_common())}')
    if hit_rows:
        print(f'\nfirst 15 overlapping boxes (png, d, class, conf, x1, x2, expected lo, hi, kind):')
        for r in hit_rows[:15]:
            print('   ', r)
        print(f'last 10 overlapping boxes:')
        for r in hit_rows[-10:]:
            print('   ', r)
    else:
        print('\nNO box ever overlapped the expected SUV interval, at any range, at this imgsz.')
    if fp_rows:
        print(f'\nfirst 15 false positives (png, d, class, conf, x1, y1, x2, y2, expected lo, hi):')
        for r in fp_rows[:15]:
            print('   ', r)
    with open(f'{out_prefix}_imgsz{imgsz}_frames.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['png', 'range_m', 'u_px', 'width_px', 'predict_ms', 'inference_ms',
                    'vehicle_hit_conf', 'n_overlapping_boxes', 'overlapping_classes', 'n_false_pos'])
        for f in per_frame:
            w.writerow([f['png'], f'{f["d"]:.3f}', f'{f["u"]:.1f}', f'{f["w"]:.1f}', f'{f["ms"]:.2f}',
                        f'{f["speed"]["inference"]:.2f}',
                        '' if f['veh'] is None else f'{f["veh"]:.3f}', len(f['any']),
                        '|'.join(c for c, _, _, _ in f['any']), f['nfp']])
    with open(f'{out_prefix}_imgsz{imgsz}_falsepos.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['png', 'range_m', 'class', 'conf', 'x1', 'y1', 'x2', 'y2', 'expected_lo', 'expected_hi'])
        w.writerows(fp_rows)
    print(f'\nwrote {out_prefix}_imgsz{imgsz}_frames.csv and {out_prefix}_imgsz{imgsz}_falsepos.csv')
