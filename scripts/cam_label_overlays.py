#!/usr/bin/env python3
"""Review overlays for the auto-labels of a camera layout (cam_autolabel.py output). System Python (cv2, numpy).
Picks frames by category across the labelled recordings (deterministic: the first matching recording in seed order
that has one, then the next recording for the next category), draws the label box (green; orange for an EXCLUDED
frame's would-be box: too_small / sliver; red, thin = the earlier 3D-box label from meta.csv old_* when present),
status, camera, range, vis_frac and box sizes, and writes one PNG per pick
plus a contact sheet (4 x 5, each tile 640 x 480).
Categories (front and rear camera each unless noted): far label (largest range), mid label (range nearest 4 m),
near label (smallest range, not truncated), truncated label (at the image edge), sliver (excluded), too_small
(excluded), out of view right after the last label (front: SUV crossed out of the image) / right before the first
(rear: SUV about to enter), no-SUV drive, and
the closest truncated label (the loosest box, 3D-box corners clipped at the 0.05 m near plane; rear only).
Usage: cam_label_overlays.py <labels_root> <out_dir> <run> [<run> ...]      (runs: e.g. s1_suv s2_suv ... s1_nosuv)
"""
import csv, os, sys
import cv2
import numpy as np

root, out, runs = sys.argv[1], sys.argv[2], sys.argv[3:]
os.makedirs(out, exist_ok=True)
CAMS = ('camera_front', 'camera_rear')


def load(run, cam):
    p = os.path.join(root, f'{run}_{cam}', 'meta.csv')
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def pick(cat, cam, used):
    for run in runs:
        rows = load(run, cam)
        lab =[r for r in rows if r['status'] == 'label']
        c = None
        if cat == 'far' and lab:
            c = max(lab, key=lambda r: float(r['range_m']))
        elif cat == 'mid' and lab:
            c = min(lab, key=lambda r: abs(float(r['range_m']) - 4.0))
        elif cat == 'near':
            l2 = [r for r in lab if r['truncated'] == '0']
            c = min(l2, key=lambda r: float(r['range_m'])) if l2 else None
        elif cat == 'truncated':
            l2 = [r for r in lab if r['truncated'] == '1']
            c = max(l2, key=lambda r: float(r['vis_frac'])) if l2 else None
        elif cat == 'closest_truncated':
            l2 = [r for r in lab if r['truncated'] == '1']
            c = min(l2, key=lambda r: float(r['range_m'])) if l2 else None
        elif cat in ('sliver', 'too_small'):
            l2 = [r for r in rows if r['status'] == cat]
            c = l2[len(l2) // 2] if l2 else None
        elif cat == 'left_view':
            for a, b in zip(rows, rows[1:]):
                if a['status'] in ('label', 'sliver') and b['status'] == 'not_in_view':
                    c = b; break
        elif cat == 'enter_view':
            for a, b in zip(rows, rows[1:]):
                if a['status'] == 'not_in_view' and b['status'] in ('label', 'sliver'):
                    c = a; break
        elif cat == 'no_suv':
            l2 = [r for r in rows if r['status'] == 'no_suv']
            c = l2[len(l2) // 2] if l2 else None
        if c is not None and (run, cam, c['name']) not in used:
            used.add((run, cam, c['name']))
            return run, c
    return None, None


plan = [(c, cam) for c in ('far', 'mid', 'near', 'truncated', 'sliver', 'too_small') for cam in CAMS] + \
       [('left_view', 'camera_front'), ('enter_view', 'camera_rear')] + \
       [('no_suv', 'camera_front'), ('no_suv', 'camera_rear'), ('closest_truncated', 'camera_front'), ('closest_truncated', 'camera_rear'),
        ('truncated', 'camera_rear'), ('far', 'camera_rear')]
used, tiles, lines = set(), [], []
for k, (cat, cam) in enumerate(plan[:20]):
    run, r = pick(cat, cam, used)
    if r is None:
        lines.append(f'{k:02d} {cat:17s} {cam:12s}: none found'); continue
    d = os.path.join(root, f'{run}_{cam}')
    img_p = os.path.join(d, 'images' if r['kept'] == '1' else 'excluded_images', r['name'] + '.png')
    im = cv2.imread(img_p)
    if r.get('old_x1'):  # earlier 3D-box label (meta.csv old_*), red, thin
        cv2.rectangle(im, (int(round(float(r['old_x1']))), int(round(float(r['old_y1'])))),
                      (int(round(float(r['old_x2']))), int(round(float(r['old_y2'])))), (0, 0, 255), 1)
    if r.get('x1'):
        col = (0, 200, 0) if r['status'] == 'label' else (0, 140, 255)
        cv2.rectangle(im, (int(round(float(r['x1']))), int(round(float(r['y1'])))), (int(round(float(r['x2']))), int(round(float(r['y2'])))), col, 2)
    txt = f'{k:02d} {cat} | {run} {cam[7:]} | {r["status"]} | t {r["stamp"]} s | range {r["range_m"] or "-"} m | vis {r["vis_frac"]}' + \
          (f' | box {float(r["w"]):.0f}x{float(r["h"]):.0f} px' if r.get('w') else '') + \
          (f' | old {r["old_status"]}' + (f' {float(r["old_x2"]) - float(r["old_x1"]):.0f}x{float(r["old_y2"]) - float(r["old_y1"]):.0f}' if r.get('old_x1') else '') if r.get('old_status') else '')
    cv2.rectangle(im, (0, 0), (im.shape[1], 34), (255, 255, 255), -1)
    cv2.putText(im, txt, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
    cv2.imwrite(os.path.join(out, f'{k:02d}_{cat}_{run}_{cam}.png'), im)
    tiles.append(cv2.resize(im, (640, 480)))
    lines.append(txt)
while len(tiles) < 20:
    tiles.append(np.full((480, 640, 3), 255, np.uint8))
sheet = np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, 20, 4)])
cv2.imwrite(os.path.join(out, 'contact_sheet.png'), sheet)
open(os.path.join(out, 'overlays.txt'), 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))
