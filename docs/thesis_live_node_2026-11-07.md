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

Owner decisions on the two open points of step 0 (2026-11-07): the node **waits for the nearest frame** (a scan is held until
every camera has a frame stamped at or after it, so the nearest is final, or until a wall-clock timeout), and **max_frame_age
defaults to 0.05 s** (the frame saver's slop), not 0.1 s.

## Step 1 — the node (`~/ros2_ws/src/cross_modal_scan_filter`, own git repository, commit f0e458f; no remote)

- `scripts/scan_filter_node.py`: flat script; the only functions are the rclpy callbacks (`on_info`, `on_image`, `on_scan`,
  `on_tick`, `on_stats`). `config/scan_filter.yaml`, `launch/scan_filter.launch.py`.
- Runs in the YOLO venv (`~/venvs/yolo_eval`: ultralytics 8.4.160, torch 2.14.0+cu130, numpy 2.2.6) with ROS 2 Humble
  sourced; rclpy, sensor_msgs, tf2_ros and ultralytics import there (checked). The launch file starts the script with that python.
  No cv_bridge (built against numpy 1.21): images are read with `np.frombuffer`.
- Subscriptions with sensor-data QoS (as specified): /scan, /camera_{front,rear}/image_raw, /camera_{front,rear}/camera_info
  (names from `cameras_front_rear_120_bridge.yaml`). Publishes /scan_filtered (reliable, depth 10) and /scan_filter/stats
  (std_msgs/String, JSON) every 1 s; one CSV row per scan (stamp; per camera paired frame stamp, offset, stale flag, boxes;
  wait ms; YOLO ms; total ms scan received → published; masked returns; pending scans; every box x1, x2, conf).
- Pairing as decided above; frame buffer 10 frames per camera (0.33 s at 30 Hz; "~5" in the request — 10 because a scan waits
  for later frames and the single-threaded executor holds frames while YOLO runs). max_wait 0.2 s wall.
- YOLO: one batched `predict` call on the paired frames (rgb8 → BGR as the saved PNGs); seed A best.pt, conf 0.458, imgsz 1280,
  device 0, FP32 (no `half` argument passed, as offline; ultralytics 8.4 warns on every call when `half=` is given).
- Geometry from TF (`camera frame ← laser frame`, looked up once per camera) and camera_info (fx, cx). Parameter
  `camera_frame_convention`: `body` (gz link frames: x forward, y left; u = cx − fx·y/x, as offline) or `optical` (z forward,
  x right; u = cx + fx·x/z). The optical path is NOT VERIFIED (no optical frame in the sim).
- Distortion: plumb_bob / rational_polynomial / equidistant with nonzero D → the four box corners are undistorted
  (cv2.undistortPoints / cv2.fisheye.undistortPoints, P = K) before x1, x2. Sim cameras have D = 0: this path is NOT VERIFIED.
- Masked value `inf` (parameter: inf | nan | range_max); header, angles, intensities unchanged.
- Read back from the node log in every run (VERIFIED): camera_info fx = fy = 369.50416564941406, cx 640, cy 480, plumb_bob,
  D = 0; extrinsics camera_front_link ← laser t (−0.2000, 0, −0.0300) yaw 0°, camera_rear_link ← laser t (−0.1900, 0, −0.0300)
  yaw −180° — the offline constants (front 0.37 − 0.17, rear −0.02 − 0.17; rear yaw from TF 3.14159265 vs offline math.pi,
  3.6e-9 rad apart).
- Smoke test (30 scans, lead car s1, 0.25×): 30 / 30 scans identical to the offline masks (VERIFIED).

## Step 2 — equivalence with the offline masks (no SLAM, no Gazebo) — **FAIL by the agreed rule; stopped, nothing tuned**

Tools (`~/ros2_ws/scripts/`): `live_node_feeder.py` (plays /clock, /tf, /tf_static, /scan from the bag at the recorded times and
the saved PNG frames as rgb8 Images at their recorded img_stamp, with camera_info fx 369.504…, cx 640, cy 480, D = 0, frame
<cam>_link; records /scan_filtered), `live_node_equiv_run.sh` (node in its own process group, feeder, SIGINT, leftover check),
`live_node_compare.py` (return-by-return comparison and cause class of every differing scan; SLAM-processed = /pose stamps of the
offline YOLO-2x120 replay). Raw: `~/thesis_data/live_node/equiv/<drive>_r<rate>/` (node.log, node_stats.csv, feeder.log,
filtered.npz, compare.csv), batch log `~/thesis_data/live_node/equiv_batch.log`.

Feeder fixes made during the smoke tests (feeder, not node): `array.array` for Image.data (the rosidl setter checked 3.7 M bytes
one by one: 26 s for 44 frames); nothing queued past the last played scan; messages deserialised once before playing; frames decoded
ahead of their publish time; one all-black warm-up frame per camera stamped −1000 s before the drive (the first large message on
a new image topic arrived too late for scan 0 in the smoke test; a −1000 s frame can never be within 0.05 s of a scan).

| drive | rate | scans | published | identical | % identical | differing (returns) | causes | differing scans SLAM processed |
|---|---|---|---|---|---|---|---|---|
| lead car s1 | 0.25 | 480 | 480 | 477 | **99.38** | 3 (25) | stale frame 3 | 0 / 127 |
| lead car s1 | 1.0 | 480 | 478 | 465 | 96.88 | 15 (105) | stale frame 13, not published 2 | 4 / 127 |
| lead car s12 | 0.25 | 481 | 481 | 473 | **98.34** | 8 (60) | stale frame 8 | 1 / 106 |
| lead car s12 | 1.0 | 481 | 479 | 477 | 99.17 | 4 (14) | stale frame 2, not published 2 | 0 / 106 |
| REF s1 | 0.25 | 506 | 505 | 505 | 99.80 | 1 (0) | not published 1 | 0 / 138 |
| REF s1 | 1.0 | 506 | 504 | 502 | 99.21 | 4 (8) | stale frame 2, not published 2 | 0 / 138 |
| REF s5 | 0.25 | 502 | 502 | 501 | 99.80 | 1 (1) | stale frame 1 | 0 / 98 |
| REF s5 | 1.0 | 502 | 500 | 499 | 99.40 | 3 (3) | stale frame 1, not published 2 | 0 / 98 |
| speed S2 s5 | 0.25 | 401 | 401 | 401 | 100.00 | 0 | — | 0 / 118 |
| speed S2 s5 | 1.0 | 401 | 399 | 397 | 99.00 | 4 (5) | stale frame 2, not published 2 | 0 / 118 |

Result by the rule (≥ 99.5 % identical at 0.25×, every difference explained): REF s1, REF s5, speed S2 s5 pass; **lead car s1
(99.38 %) and s12 (98.34 %) fail**. Every difference is explained; **no difference of class projection/gate or YOLO in any of
the 10 runs** (4 740 scans; for REF the offline box file does not exist, so YOLO and projection/gate are one class there — it has
0 members as well). VERIFIED.

The two causes (VERIFIED):
1. **stale frame = image lost in transport.** In every mid-drive stale scan the node's buffer had the previous frame (0.1 s
   earlier) but never the frame stamped at the scan, which the feeder had published (node_stats.csv: wait = the 0.2 s timeout at
   0.25×, or until the next frame at 1×). Check without the node (`live_node_qos_count.py`, `~/thesis_data/live_node/qos_check/`):
   one process subscribing to both image topics twice while the feeder played 150 scans of lead car s12 at 0.25×: **reliable
   subscription 152 / 152 frames per camera; sensor-data (best effort) subscription 7 (front) and 3 (rear)**; nothing missed by
   the reliable one only. So 3.7 MB images on a best-effort subscription are lost on this machine's DDS (Fast DDS, default
   transports); in the node's own runs the loss was 1–3 % of frames per camera (stale counts 3–16 front, 4–6 rear per drive,
   end-of-drive scans without any saved frame included). Why the loss rate differs between the two processes is NOT VERIFIED.
2. **not published = last scans of a run.** The node's timeout check runs on a timer created with the node clock, which is
   sim time (use_sim_time): when the feeder stops /clock after the last scan, scans still waiting for a frame that never comes
   are never released (1–2 per run, all at the very end; at 1× the feeder plays only 0.2 s of /clock after the last scan). In a
   live sim /clock keeps running; the same freeze would happen during a pause.

Limits of this test (NOT VERIFIED here): only the scan-paired PNG frames exist, so the node chose among them — frame choice
among all 30 Hz frames is not tested; for REF (paired frames up to 16 ms after the scan) a scan whose paired frame is EARLIER
waits for the next scan's frame (0.1 s sim), which makes the callback times of this test (REF p50 90–110 ms, lead car / speed
26–28 ms; YOLO 15 ms p50 in all) not representative of live latency (step 3). Feeder publish lag vs schedule: p95 16–34 ms.

Not started (stop rule): steps 3 and 4.

## 2026-11-10 — owner decisions after the failed step 2 (spec changes, not tuning)

The 2026-11-07 results above stay as they are. Changes decided by the owner on 2026-11-10 and why:
1. The node's wait-timeout timer runs on a steady clock (it was on sim time and froze with /clock: "not published" scans).
2. The image subscription reliability is a parameter, `image_reliability` (reliable | best_effort, default reliable), because
   frames were lost on the best-effort (sensor-data) subscription. /scan and camera_info keep sensor-data QoS.
Nothing else changed: projection, gate, YOLO call, pairing rule, max_frame_age and thresholds are as on 2026-11-07.

### 1. Steady-clock timeout (package commit b287fda)
`node.create_timer(tick, on_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))`; the waiting time itself was already measured
with `time.perf_counter()` (monotonic); max_wait 0.2 s. Check (`~/thesis_data/live_node/2026-11-10/steady_clock_check/`, speed
S2 s5 at 1×, images still best effort): **401 / 401 scans published** (2026-11-07: 399 / 401); the last scans after /clock stopped
were released after 0.20 s with the stale flag (node_stats.csv: wait 201.6–204.2 ms), pending 0 at the end. VERIFIED.

### 2. `image_reliability` parameter (package commit 50b3864; runner c73f36a: IMAGE_RELIABILITY passed to the node)
Image QoS = sensor-data QoS (keep last, depth 5, volatile) with the chosen reliability. Logged at startup, written in every
node_stats.csv row (column `image_reliability`) and in the stats JSON. Stale flag and counter unchanged. Check with
`ros2 topic info -v` on the running node (`2026-11-10/qos_param_check/`): reliable → both image subscriptions RELIABLE;
best_effort → both BEST_EFFORT; /scan and /camera_front/camera_info BEST_EFFORT in both. VERIFIED.

### 3. Why frames were lost (no node; `scripts/live_node_qos_count.py` variants, `scripts/live_node_qos_variants.sh`)
One subscriber process per variant while `live_node_feeder.py` played 150 scans of lead car s12 at 0.25× (152 frames per camera
incl. the −1000 s warm-up frame). Raw: `~/thesis_data/live_node/2026-11-10/qos_variants/<variant>/` (counts.txt, udp_before/after,
shm_before/during), `system.txt`.

| variant | camera_front received | camera_rear received |
|---|---|---|
| a) best effort only | 142 / 152 | 149 / 152 |
| b) reliable only | 152 / 152 | 152 / 152 |
| c) both in one process (as 2026-11-07) | best effort 0, reliable 152 | best effort 29, reliable 152 |
| 2026-11-07, c) | best effort 7, reliable 152 | best effort 3, reliable 152 |
| node runs 2026-11-07 (best effort, no reliable reader) | loss ~1–3 % of frames | |

System: net.core.rmem_max 212992, rmem_default 212992 (wmem the same); RMW unset = Humble default rmw_fastrtps_cpp; Fast DDS
2.6.12; no FASTRTPS_DEFAULT_PROFILES_FILE (default transports: shared memory + UDPv4); ROS_LOCALHOST_ONLY 0.

What is VERIFIED:
- The images did **not** travel over UDP: per run the kernel counted ~940 UDP datagrams in (InDatagrams 2423 → 3361 → 4299 →
  5258), while 302 images × 3.7 MB ≈ 1.1 GB were delivered (≥ 17 000 datagrams of ≤ 64 KB over UDP); RcvbufErrors and InErrors 0
  throughout. Fast DDS shared-memory files were present during every run (`/dev/shm/fastrtps_*`: participant segments of
  549 408 bytes, port queues `fastrtps_port7411/7413/7415`). So these images are carried by Fast DDS's shared-memory transport,
  and the kernel's UDP receive buffer (rmem) is not where they are lost.
- Best effort alone loses frames (front 10 of 152 here, the node 1–3 %); reliable alone loses none; a best-effort reader next
  to a reliable reader of the same topic in the same process loses most frames (0–29 of 152 received).
- Each shared-memory segment is 549 408 bytes (Fast DDS default ~512 KB); one image is 3 686 400 bytes of data, about 7 × the
  segment, so every image crosses shared memory in fragments.
What is NOT VERIFIED:
- The mechanism inside Fast DDS. Consistent with the data: a best-effort sample is dropped when any of its fragments does not get
  through the 512 KB segment / port queue in time (reliable readers get the missing fragments re-sent); in variant c) the
  reliable reader's repair traffic shares the same participant's shared-memory port, which would explain why the best-effort
  reader then loses far more than alone (95–100 % vs 1–7 %). No Fast DDS internals were logged.
- Whether raising rmem_max would change anything: by the UDP counters it should not (no image datagrams, no receive-buffer
  errors); not tested (owner's decision pending).

Owner decision on rmem (2026-11-10): no sysctl change (the UDP counters show the images do not use UDP); variants a) and c) not
repeated with a larger rmem_max.

### 4. Step 2 repeated, steady-clock timeout, both image QoS values (2026-11-10 23:58 – 2026-11-11 00:46)
Same 5 drives, rates, feeder (`live_node_feeder.py`), compare script and pass rule. Batch `~/thesis_data/live_node/2026-11-10/
equiv_batch.sh`, log `equiv_batch.log`; runs in `2026-11-10/equiv_reliable/` and `2026-11-10/equiv_best_effort/` (the 2026-11-07
runs untouched). Stale = node stale flags per camera (front / rear); "of them with an offline frame" = stale scans where frames.csv
has a saved frame (every drive has 5 scans per camera with no saved frame offline: the first scan and the last scans after the
frame saver stopped — offline those scans got no box either, so they are not differences).

**image_reliability = reliable — PASS**

| drive | rate | scans | published | identical | % | differing (returns) | causes | stale F / R | of them with an offline frame F / R |
|---|---|---|---|---|---|---|---|---|---|
| lead car s1 | 0.25 | 480 | 480 | 480 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| lead car s1 | 1.0 | 480 | 480 | 480 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| lead car s12 | 0.25 | 481 | 481 | 481 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| lead car s12 | 1.0 | 481 | 481 | 481 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| REF s1 | 0.25 | 506 | 506 | 506 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| REF s1 | 1.0 | 506 | 506 | 506 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| REF s5 | 0.25 | 502 | 502 | 502 | 100.00 | 0 | — | 5 / 6 | 0 / 1 |
| REF s5 | 1.0 | 502 | 502 | 502 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| speed S2 s5 | 0.25 | 401 | 401 | 401 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |
| speed S2 s5 | 1.0 | 401 | 401 | 401 | 100.00 | 0 | — | 5 / 5 | 0 / 0 |

All 10 runs: every scan published (4 740 / 4 740), every mask identical to offline, return by return. VERIFIED.
The one extra stale flag (REF s5, 0.25×, rear camera, scan 6.400): the rear frame 6.402 reached the node after the 0.2 s wait
because the FEEDER published it 275 ms late (feeder.log: frame lag max 274.7 ms); the scan was processed without the rear frame,
which had no box, so the mask is identical. A late feeder publish, not a lost frame. VERIFIED.

**image_reliability = best_effort — FAIL (lead car s1, s12 and REF s5 below 99.5 % at 0.25×)**

| drive | rate | scans | published | identical | % | differing (returns) | causes | stale F / R | of them with an offline frame F / R | differing scans SLAM processed |
|---|---|---|---|---|---|---|---|---|---|---|
| lead car s1 | 0.25 | 480 | 480 | 476 | **99.17** | 4 (32) | stale frame 4 | 9 / 5 | 4 / 0 | 1 / 127 |
| lead car s1 | 1.0 | 480 | 480 | 480 | 100.00 | 0 | — | 5 / 7 | 0 / 2 | 0 |
| lead car s12 | 0.25 | 481 | 481 | 476 | **98.96** | 5 (39) | stale frame 5 | 10 / 5 | 5 / 0 | 2 / 106 |
| lead car s12 | 1.0 | 481 | 481 | 480 | 99.79 | 1 (7) | stale frame 1 | 6 / 8 | 1 / 3 | 1 / 106 |
| REF s1 | 0.25 | 506 | 506 | 505 | 99.80 | 1 (2) | stale frame 1 | 5 / 10 | 0 / 5 | 0 |
| REF s1 | 1.0 | 506 | 506 | 506 | 100.00 | 0 | — | 5 / 6 | 0 / 1 | 0 |
| REF s5 | 0.25 | 502 | 502 | 499 | **99.40** | 3 (11) | stale frame 3 | 12 / 8 | 7 / 3 | 1 / 98 |
| REF s5 | 1.0 | 502 | 502 | 499 | 99.40 | 3 (10) | stale frame 3 | 16 / 6 | 11 / 1 | 0 |
| speed S2 s5 | 0.25 | 401 | 401 | 400 | 99.75 | 1 (1) | stale frame 1 | 7 / 5 | 2 / 0 | 0 |
| speed S2 s5 | 1.0 | 401 | 401 | 401 | 100.00 | 0 | — | 12 / 6 | 7 / 1 | 0 |

Every best-effort difference is a stale frame (a frame published by the feeder but not received: section 3); no
projection/gate or YOLO difference; with the steady-clock timeout every scan is published (no "not published" any more).
VERIFIED. A lost frame changes the mask only when that camera sees the SUV, hence fewer differing scans than lost frames.

### 5. Offered QoS of the gz bridge (live sim, check only; `2026-11-10/bridge_qos/topic_info.txt`)
Sim started alone (`roboworks.launch.py rviz:=false slam:=false seed:=1 cameras:=front_rear_120`, no node, no recorder), read with
`ros2 topic info -v`, stopped by process group, no leftovers. Publisher `ros_gz_bridge` on /camera_front/image_raw,
/camera_rear/image_raw, /camera_front/camera_info, /camera_rear/camera_info and /scan: **Reliability RELIABLE, Durability VOLATILE**
(History reported UNKNOWN by the rmw). A reliable (or best-effort), volatile subscription is compatible with this offer; the node's
image subscription (reliable, volatile, keep last 5) matches. VERIFIED.
Found on the way: since package commit 8c7907b (2026-11-05) the PLAIN launch crashed ("launch configuration 'paused' does not
exist") when `paused:=` was not given; all recorded drives passed `paused:=true`, so no batch was affected. Fixed with a default
(package commit cac481c), the same fix as for `suv_pose` on 2026-11-03.

### Status
Step 2 (repeated) PASSES with image_reliability = reliable (all scans identical, 0.25× and 1×). Per the owner's rule: stopped here;
step 3 (latency and load in the live sim) waits for the owner's go. Reliable image delivery may add latency or block on a real
robot; that is what step 3 measures (NOT VERIFIED yet).

## 2026-11-11 — steps 3 and 4 (unattended run, owner asleep)

Everything below ran unattended under the owner's rules of 2026-11-11 (no change of method; conservative choice on anything
not covered; status in `docs/thesis_live_node_status_2026-11-11.txt`). Node configuration: image_reliability reliable, all
other parameters as in step 2 (seed A, conf 0.458, imgsz 1280, FP32, gate 0.6 m, max_frame_age 0.05 s, max_wait 0.2 s, mask inf).
Driver 595.99.02 before every drive.

### Part A — step 3: latency and load in the live sim — **PASS**

Runs (`~/thesis_data/live_node/2026-11-11/partA/<run>/`, runner `partA.sh`, report `partA/report.txt`): REF 0.5/0.5 seed 1 and
lead car seed 1, each with the node and without it (same seed), plus REF seed 1 with the node AND the frame saver. Each drive:
paired_record.sh (paused start; the node is started with the launch file as EXTRA_ADD and the world is unpaused only after its
"warmed up" line; /scan_filtered recorded), validity checks, tf_late_check.py; load sampler (`live_node_sampler.py`, 1 s) and
`gz topic -e -t /stats` in the background. Figures from `live_node_latency_report.py`. All 5 drives valid (counts, odom->base_link
max gap 0.035–0.050 s, 0 late deliveries).

| run | callback ms p50 / p95 / max | YOLO ms p50 / p95 / max | image delay ms (sim) front p50 / p95 / max | rear | mid-drive stale | dropped scans in the node window | CPU total % mean | node CPU % (1 core = 100) | gz server CPU % | GPU % mean | GPU MiB max | RTF /stats median | Δsim/Δreal |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| REF s1, node | 32.5 / 34.4 / 50.4 | 18.8 / 19.9 / 31.6 | 5 / 14 / 39 | 9 / 20 / 39 | 0 | 0 of 504 | 51.1 | 99.0 | 134.5 | 26.7 | 1392 | 1.000 | 0.949 |
| REF s1, no node | — | — | — | — | — | — | 43.0 | — | 140.1 | 36.1 | 1099 | 1.000 | 0.974 |
| lead car s1, node | 32.4 / 34.1 / 55.3 | 18.5 / 19.6 / 28.6 | 5 / 14 / 41 | 9 / 18 / 41 | 0 | 0 of 477 | 50.9 | 97.9 | 131.9 | 28.0 | 1383 | 1.000 | 0.949 |
| lead car s1, no node | — | — | — | — | — | — | 41.5 | — | 132.9 | 28.4 | 1051 | 1.000 | 0.978 |
| REF s1, node + frame saver | 31.2 / 39.3 / 50.4 | 17.2 / 18.7 / 33.2 | 6 / 16 / 41 | 10 / 34 / 41 | 0 | 0 of 504 | 52.0 | 96.8 | 131.0 | 18.0 | 1242 | 1.000 | 0.960 |

- Pass rule (p95 callback < 100 ms, 0 dropped scans, 0 mid-drive stale frames): met in both scenarios. VERIFIED.
- Image delivery: both cameras' frames arrive 5–10 ms (p50) after their stamp, ≤ 41 ms max; no gap in the frame stamps larger
  than 1.5 frame periods (1 513–1 514 frames per camera in 50 s, 30 Hz). The node never waited for a frame (wait p50 / p95 0 ms;
  the matching frame was already there when the scan arrived). VERIFIED.
- Dropped scans: inside the node's working window (first to last /scan_filtered) none. The bag has 11 more /scan than
  /scan_filtered in the REF runs and 10 in the lead-car run: the scan at sim 0.001 s of the paused start's single physics step
  (REF runs; the node subscribes after it), and the 10 scans recorded after the node was stopped (stage1_run.sh stops the EXTRA
  processes 1 s before the recorder). VERIFIED (stamps listed in report.txt).
- Load: the node keeps one CPU core busy (97–99 %; single-threaded executor receiving 2 × 30 frames/s of 3.7 MB plus YOLO);
  machine CPU +8–9 points; GPU memory +290–330 MiB; GPU utilisation is not higher with the node (26.7 vs 36.1 % REF, 28.0 vs
  28.4 % lead car: the gz rendering load dominates and varies). Real-time factor: gz /stats median 1.000 in all runs;
  Δsim/Δreal over the drive 0.949 with the node vs 0.974 / 0.978 without (−2.5 to −3 %). One drive per condition: NOT VERIFIED
  as a general effect size.
- Frame saver ON (REF): no stale frame, no drop; callback p95 39.3 vs 34.4 ms, rear image delay p95 34 vs 20 ms (both cameras
  are also written to disk by the saver). Within the pass rule.

### Part B — step 4: closed loop, SLAM Toolbox live on /scan_filtered — functional check passed

SLAM Toolbox with `paired/slam_params_mu1.yaml` except `scan_topic: /scan_filtered` (`partB/slam_params_mu1_scan_filtered.yaml`),
fed live by the node; lead car seeds 1–5 and REF seeds 1–5, frame saver off, paused-start recorder, all validity checks
(`partB.sh`, logs `partB.log`, `partB_run2.log`). During lead car s1, `ros2 topic info -v /scan_filtered` showed publisher
scan_filter (RELIABLE) and subscribers slam_toolbox (BEST_EFFORT) and rosbag2_recorder (`partB/scan_filtered_topic_info.txt`):
SLAM really used the filtered scans. VERIFIED.
Validity (VERIFIED): 10 / 10 drives pass paired_record.sh (counts, odom->base_link gap 0.040–0.045 s, paused start), the post-checks
(lead car: no contact, both at rest; REF: SUV present) and tf_late_check (0 late); live SLAM log warnings / errors 0 in all 10;
node: 0 dropped scans in its window, 0 mid-drive stale frames, callback p95 31.4–37.5 ms (`partB/node_checks.txt`); the 10 offline
replays of the recorded /scan_filtered received every scan, 0 SLAM warnings; no leftover process.
Scores (`live_node_closed_loop_report.py`, `partB/report.md`; loc_score.py as in the reports). **n = 5 per scenario: a
functional check, not a statistical result.**

| scenario | LIVE (closed loop) | REPLAY of the recorded /scan_filtered | offline YOLO-2x120 replay, original drive | RAW (original) | NO-SUV (original) |
|---|---|---|---|---|---|
| lead car, mean SLAM RMS m (s1–s5) | 0.0647 | 0.0647 | 0.0546 | 0.4110 | 0.0559 |
| lead car, mean along-track final m | −0.0362 | −0.0362 | −0.0246 | −0.6017 | −0.0164 |
| REF, mean SLAM RMS m | 0.0639 | 0.0639 | 0.0744 | 0.1067 | 0.0705 |
| REF, mean along-track final m | +0.0275 | +0.0275 | −0.0076 | +0.1136 | −0.0142 |

Per seed (SLAM RMS m, LIVE / YOLO-OFF / NO-SUV): lead car 0.071 / 0.022 / 0.031, 0.036 / 0.027 / 0.028, 0.148 / 0.155 / 0.145,
0.039 / 0.027 / 0.052, 0.030 / 0.042 / 0.024; REF 0.037 / 0.035 / 0.057, 0.053 / 0.022 / 0.021, 0.141 / 0.206 / 0.204,
0.054 / 0.061 / 0.044, 0.035 / 0.048 / 0.028.
- (a) LIVE − offline YOLO-2x120 of the original drive: lead car +0.010 m [−0.020, +0.040] (3 higher / 2 lower, Wilcoxon p 0.63);
  REF −0.011 m [−0.054, +0.033] (2 / 3, p 0.63). Within the spread of the seed-to-seed differences; a closed-loop drive is a new
  drive (new noise draws relative to the motion), so per seed it is not expected to equal the original.
- (b) LIVE − offline replay of the same drive's recorded /scan_filtered: **0.000000 on all 10 drives** (RMS and along-track): the
  live closed loop and its replay agree exactly. So the node's output, not a live-vs-replay SLAM difference, determines the result.
  VERIFIED.
- Against the expectation (not a pass rule): lead car LIVE 0.065 m vs NO-SUV 0.056 m (within ~0.01 m; RAW 0.41 m); REF 0.064 m
  (expected near 0.07). LIVE − NO-SUV: lead car +0.009 m [−0.016, +0.033], REF −0.007 m [−0.052, +0.039]. NOT a statistical result.

### DDS / QoS findings (for the thesis implementation chapter)
On this machine (ROS 2 Humble, Fast DDS 2.6.12, default transports) the 1280 × 960 rgb8 frames (3.7 MB) between processes on one
host travel over Fast DDS shared memory (VERIFIED: ~940 UDP datagrams per 150-scan run for ~1.1 GB of images, 0 UDP receive-buffer
errors; shared-memory segments of 549 408 bytes in /dev/shm). A **best-effort** subscription lost 1–7 % of these frames (the node in
the 2026-11-07 / 2026-11-10 replays: stale frames 3–16 per camera per drive; a counting subscriber: 10 of 152 front, 3 of 152 rear);
a **reliable** subscription lost none (152 / 152; equivalence 100 % on 4 740 scans; 0 mid-drive stale frames in 13 live drives with the node). A best-effort
reader next to a reliable reader of the same topic in one process lost **95–100 %** (0–29 of 152). The gz bridge offers RELIABLE /
VOLATILE, so a reliable subscription is compatible. The mechanism inside Fast DDS (a fragment of a 3.7 MB sample not passing the
~512 KB shared-memory segment / port queue in time, and the reliable reader's repair traffic competing for it) is **NOT VERIFIED**.
Consequence: the node subscribes to images with reliable QoS (parameter image_reliability); on a real robot with real cameras the
transport, image size and delivery have to be measured again.

### Decisions made unattended (2026-11-11)
1. Diagnostics added to the node (package commit cffdce7): an image arrival log (`image_log_csv`) and a `scan_recv_wall` column,
   needed for the image delivery delay and the stale-frame causes. No change to projection, gate, pairing, thresholds or QoS.
2. "Dropped scans" counted inside the node's working window (first to last /scan_filtered stamp); the 1 + 10 scans outside it are
   listed and explained (pause step before the node subscribed; recorded after the node was stopped). Conservative alternative
   (counting them as drops) would have failed a rule on a harness artefact, not on the node.
3. The load sampler did not stop on SIGINT (Part A runner); the leftover samplers were stopped with SIGTERM after each drive and
   the load figures use only the samples between the unpause and the first stop line of the drive. No effect on the drives.
4. Part B: at 01:23 the pre-drive leftover check matched a process (most likely my concurrent smoke test of a part C script) and
   skipped lead car s5 and REF s1–s5 without starting them; they were run afterwards (not counted as attempts). The check now
   names the matching process.
5. The real-time factor is given two ways (gz /stats median and Δsim/Δreal over the drive); they differ (1.000 vs 0.95–0.98).

### Launch command (copy-paste)
```
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
# node (YOLO venv python is set by the launch file); stats CSV optional
ros2 launch cross_modal_scan_filter scan_filter.launch.py stats_csv:=/tmp/scan_filter_stats.csv
# simulation with SLAM on the filtered scans (in a second terminal)
ros2 launch robotverseny_bringup roboworks.launch.py cameras:=front_rear_120 slam:=true \
  slam_params_file:=$HOME/thesis_data/live_node/2026-11-11/partB/slam_params_mu1_scan_filtered.yaml
```
For recorded runs as above use paired_record.sh with `EXTRA_ADD="ros2 launch cross_modal_scan_filter scan_filter.launch.py
stats_csv:=@D@/node_stats.csv" EXTRA_READY="warmed up" EXTRA_TOPICS=/scan_filtered` (the world is unpaused only after the node is ready).
