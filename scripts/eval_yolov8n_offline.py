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

Flat script, no function definitions.
Usage: eval_yolov8n_offline.py <dataset_dir> <weights.pt> <out_csv_prefix> [imgsz ...]
"""
import sys, os, csv, math, time, statistics, collections
import numpy as np
import torch
from ultralytics import YOLO

data_dir = sys.argv[1]
weights = sys.argv[2]
out_prefix = sys.argv[3]
sizes = [int(a) for a in sys.argv[4:]] or [640, 1280]

FX = 554.3827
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

print(f'dataset   : {data_dir}')
print(f'weights   : {weights}')
print(f'device    : {torch.cuda.get_device_name(0) if torch.cuda.is_available() else "CPU"}  '
      f'torch {torch.__version__}  cuda_available {torch.cuda.is_available()}')
print(f'constants : fx {FX}, cx {CX}, suv_width {SUV_WIDTH} m, camera world ({CAM_X}, {CAM_Y}), '
      f'conf 0.05, imgsz {sizes}')

rows = list(csv.DictReader(open(os.path.join(data_dir, 'frames.csv'))))
print(f'\nframes in frames.csv: {len(rows)}')

gt = []
n_behind = n_wall = 0
for r in rows:
    s = float(r['suv_x'])
    if s > WALL_STOP_ODOM:
        n_wall += 1
        continue
    wx = SUV_SPAWN_X - s
    wy = SUV_SPAWN_Y - float(r['suv_y'])
    xc = wx - CAM_X
    yc = wy - CAM_Y
    if xc <= 0.0:
        n_behind += 1
        continue
    d = math.hypot(xc, yc)
    if d > 18.0:
        continue
    th = math.atan2(yc, xc)
    gt.append({'png': r['png'], 'stamp': float(r['image_stamp_sim_s']), 'odom_x': s,
               'world_x': wx, 'x_cam': xc, 'y_cam': yc, 'd': d, 'theta': th,
               'u': CX - FX * math.tan(th), 'w': FX * SUV_WIDTH / d})
print(f'usable frames: {len(gt)}   (excluded: {n_wall} with odom x > {WALL_STOP_ODOM} m, i.e. the SUV '
      f'stopped against the west wall while its wheel odometry kept integrating; '
      f'{n_behind} with the SUV behind the camera plane)')
if gt:
    print(f'range covered: {max(g["d"] for g in gt):.2f} m down to {min(g["d"] for g in gt):.2f} m  '
          f'(sim stamps {gt[0]["stamp"]:.2f} .. {gt[-1]["stamp"]:.2f} s)')
    print(f'first usable frame: {gt[0]["png"]} d {gt[0]["d"]:.2f} m u {gt[0]["u"]:.1f} px '
          f'w {gt[0]["w"]:.1f} px | last: {gt[-1]["png"]} d {gt[-1]["d"]:.2f} m u {gt[-1]["u"]:.1f} px '
          f'w {gt[-1]["w"]:.1f} px')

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
