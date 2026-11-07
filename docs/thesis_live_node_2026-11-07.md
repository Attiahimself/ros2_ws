# Live cross-modal scan filter node (YOLO-2x120), simulation

Date 2026-11-07. Raw logs under `~/thesis_data/live_node/`. VERIFIED = measured here; NOT VERIFIED = not established.

## Step 0 — what the offline pipeline does (read before writing)

Files read in full: `scripts/cam_yolo_masks.py` (90 lines), `scripts/paired_frame_saver.py` (111), `scripts/drift_make_bags.py`
(84), `scripts/paired_layout_offline.sh` (21); the relevant parts of `scripts/cam_autolabel.py`, `scripts/drift_masks.py`,
`scripts/drift_extract.py`, `scripts/paired_record.sh`; camera model `robotverseny_bringup/config/cameras_front_rear_120.sdf`
and bridge `…/cameras_front_rear_120_bridge.yaml` (package repo).

| item | offline behaviour | where |
|---|---|---|
| a) intrinsics | `W, H, FX, CX = 1280, 960, 369.50416564941406, 640.0` — constants, taken from the live `/camera_*/camera_info` (fx = fy, cx 640, cy 480, no distortion). Only fx and cx are used (only u matters). 369.504 = 640 / tan(60°): 120° horizontal FOV, 1280 px. | `cam_yolo_masks.py:31`; source of the values `cam_autolabel.py:7-10, 51-52`; FOV `cameras_front_rear_120.sdf:14-15` |
| a) extrinsics | Camera mounts in base_link, hard-coded: `camera_front (0.37, 0.0, yaw 0.0)`, `camera_rear (-0.02, 0.0, yaw pi)` (2-D; camera z 0.12 is ignored). Laser pose in base_link `LX, LY, LW` from `/tf_static` (walk from the scan frame up to base_link): (0.17, 0, yaw 0) for the LD19. | `cam_yolo_masks.py:32, 37`; `drift_extract.py:119-130`; SDF poses `cameras_front_rear_120.sdf:7, 26` (rear yaw 3.14159265) |
| a) pixel ↔ bearing | Every return → base_link: `bx = LX + r cos(LW + angle)`, `by = LY + r sin(LW + angle)` with `angle = angle_min + angle_increment * k`. → camera frame (x_c forward, y_c left): `x_c = (bx-mx) cos(yaw) + (by-my) sin(yaw)`, `y_c = -(bx-mx) sin(yaw) + (by-my) cos(yaw)`. Pixel column `u = CX - FX * y_c / x_c` for x_c > 0, else none. A return is inside a box when `x1 <= u <= x2` (box x1, x2 = YOLO xyxy columns; y1, y2 unused). The camera frame is the gz link frame (x forward, y left), not an optical frame. | `cam_yolo_masks.py:52-54, 71-76`; frame convention `cam_autolabel.py:9-10` |
| a) which returns | `finite = np.isfinite(r)` only: no range_min / range_max test. Ranges are the message's float32 values (`drift_extract.py:80, 176-179`). | `cam_yolo_masks.py:53, 76` |
| b) depth gate | Per box: `inside = finite & (x_c > 0) & (x1 <= u <= x2)`; `nearest = min(x_c[inside])` — the smallest **camera-forward depth** x_c among the returns inside that box (not the range, not the laser distance); masked: `inside & (x_c <= nearest + GATE)`, GATE 0.6 m. Per box, then union over all boxes of both cameras (`mask |= …`). | `cam_yolo_masks.py:75-78`; GATE `:28` |
| b) detector call | `model.predict(<png path>, imgsz=1280, conf=THR, device=0, verbose=False)`: one image per call, ultralytics defaults otherwise (FP32, NMS defaults, all classes); THR 0.458; weights `cam2x120/yolo/runs/c2x120_seedA/weights/best.pt`. | `cam_yolo_masks.py:62-63`; THR/weights in `speed_offline.sh` / `leadcar_offline.sh` |
| c) masked value | Masked returns are set to `float('inf')` in the derived bag's /scan; nothing else in the message changes (header, angles, intensities untouched). | `drift_make_bags.py:70-77`; called by `paired_layout_offline.sh:15` |
| d) frame ↔ scan pairing | Done LIVE by `paired_frame_saver.py` during recording, not offline: for each /scan and each camera, the frame whose **header stamp is nearest the scan stamp** — frames before AND after the scan — saved only if `|dt| <= SLOP = 0.05 s`; the choice is made once a frame newer than scan + 0.05 s has arrived (or 1 s after the scan). Offline, `cam_yolo_masks.py` joins scan and frame by scan stamp (rounded to 1 ms); a scan with no saved frame of a camera gets no box from that camera (passes unmasked there). | `paired_frame_saver.py:22, 63, 69-70`; `cam_yolo_masks.py:40-42, 56-58` |
| d) measured offsets | frames.csv, 5 drives: lead car s1, s12 and speed S2 s5: every paired frame has dt = 0 exactly (both cameras; camera 30 Hz phase-locked to the 10 Hz scan). REF (A5) s1, s5: dt = 0 on 6.4 %, frame AFTER the scan on 45.5–45.9 %, \|dt\| ≤ 16 ms. Camera period 33.0 ms in all. | `frames.csv`, `frame_stamps_<cam>.csv` of each drive |
| e) image topics in bags | **None.** The recorder's topic list has no image or camera_info topic; frames exist only as lossless PNGs from the frame saver (`frames_<cam>/<scan_index>.png`, BGR: rgb8 is flipped to BGR before writing), plus `frames.csv` (scan_index, scan_stamp, cam, img_stamp, dt, saved). `extract/camera_info.json` is `null` (no /camera_info in the bag). | `paired_record.sh:24`; `paired_frame_saver.py:72-74`; `drift_extract.py:27` |

Consequences for the live node (to copy exactly):
- Points: laser frame → camera frame with the TF transform, `u = cx - fx * y_c / x_c` in the camera link frame (x forward, y left),
  only `np.isfinite` returns, x_c > 0.
- Gate: per box, nearest = min camera-forward depth x_c inside the box; mask `x_c <= nearest + 0.6`; union over boxes and cameras.
- Masked value: `inf`, header unchanged.
- Images: rgb8 → BGR (channel flip) before YOLO, as the PNGs were written.
- The step 2 feeder must publish the PNG frames at their recorded `img_stamp` (bags have no images) and a camera_info with
  fx 369.50416564941406, cx 640, cy 480, D = 0 (the values the offline pipeline used; not in the bags).
