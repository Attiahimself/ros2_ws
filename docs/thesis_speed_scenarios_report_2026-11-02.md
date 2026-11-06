# Speed scenarios on the realistic stack with 2 x 120° cameras: full report

Date: 2026-11-02 (recordings) / 2026-11-03 (offline pass, scoring, report). Simulation only (Gazebo Harmonic, ROS 2 Humble).
Raw step-by-step evidence: `docs/thesis_speed_scenarios_2026-11-02.txt` (step 1 dry runs, step 2 recordings check).
Reference setting 0.5 / 0.5: Layout A step A5 (`docs/thesis_cam2x120_2026-10-14.txt`), its drives and replays re-scored with
this report's scorer; seeds 2 and 7 re-recorded (below).

**Updated 2026-11-06: 19 drives re-recorded.** A validity check added on 2026-11-05 (odom → base_link max gap on /tf < 0.1 s)
found 19 drives used here whose recording lost odom → base_link for 0.13–1.71 s at the start of the drive (17 speed drives,
2 REF drives). The cause was fixed in the recorder (world paused until the recorder and every node are up) and the 19 drives
were re-recorded with the same seeds and parameters, re-labelled, re-masked and re-replayed; every number in this report uses
the re-recorded drives. 54 of the 400 scored runs changed; no conclusion changed (largest change of a main RMS statistic
0.004 m). Details and the old-vs-new comparison: `docs/thesis_recorder_fix_rerecord_leadcar_2026-11-05.txt` (section 2).
The report before the update is in git history (commit 83deea8).

## 1. Setup

### Scenario

Head-on pass in the straight corridor (inner walls x = ±10.0 m, y = ±1.65 m; four parked boxes). Ego starts at world x −9,
y −0.8 and drives +x; the SUV starts at world x +9, y +0.8 and drives −x in the opposite lane. Both drivers are the launch
file's own (`ego_vehicle_driver`, `crossing_vehicle_driver`), acceleration limited to 0.1 m/s², braking at the stop point and
coasting to rest. Stop points follow the existing rule (`stage2_stop_points.py`: 0.75 m wall clearance, coast 5 v², reach
0.3812 m).

| Setting | ego speed (m/s) | SUV speed (m/s) | closing speed (m/s) | ego stop_x | SUV stop (odom / world x) |
|---|---|---|---|---|---|
| S1 | 0.8 | 0.3 | 1.1 | 5.669 | 17.419 / −8.419 |
| S2 | 0.8 | 0.8 | 1.6 | 5.669 | 14.669 / −5.669 |
| S3 | 0.3 | 0.3 | 0.6 | 8.419 | 17.419 / −8.419 |
| S4 | 0.3 | 0.8 | 1.1 | 8.419 | 14.669 / −5.669 |
| REF (A5) | 0.5 | 0.5 | 1.0 | 7.62 | 16.62 / −7.62 |

Seeds 1–20 in every setting. The seed (`seed:=N`) draws the wheel scale / steering errors and the gz IMU biases, so the SUV
drive and the NO-SUV drive of a seed share the same sensor errors. One NO-SUV drive per seed and ego speed: `nosuv_e08`
(ego 0.8, stop 5.669) pairs with S1 and S2, `nosuv_e03` (ego 0.3, stop 8.419) with S3 and S4. A drive ends 8 s after the ego
stops (`stage1_run.sh --until-stop`).

### Stack (unchanged from A5)

- Single LD19-class 2D LiDAR at base_link + (0.17, 0, 0.09): 450 beams, 12 m, 10 Hz.
- robot_localization EKF on wheel odometry + IMU (odom → base_link); SLAM Toolbox async (slam_map → odom).
- SLAM parameters (`~/thesis_data/paired/slam_params_mu1.yaml`, as A5): Ceres solver, resolution 0.05 m,
  max_laser_range 10.0 m, minimum_travel_distance 0.1 m, minimum_travel_heading 0.1 rad, minimum_time_interval 0.2 s,
  map_update_interval 1.0 s, transform_timeout 0.3 s, mode mapping, use_sim_time.
- Cameras `cameras:=front_rear_120`: front at base_link (0.37, 0, 0.12), rear at (−0.02, 0, 0.12) facing back; 120° HFOV,
  1280 × 960, fx 369.504, cx 640; one frame per camera paired with every scan (`paired_frame_saver.py`).
- Package `robotverseny_gazebo24` at de943be (launch arguments ego_speed, ego_stop_x, suv_speed, suv_stop_odom_x, seed).

### Conditions (all from the same recordings, replayed offline through the same SLAM)

| Condition | What SLAM receives |
|---|---|
| RAW | the recorded scans of the SUV drive, unchanged |
| YOLO-2x120 | the same scans with every return inside a YOLO box of either camera removed (rule below) |
| ORACLE-B | the same scans with every return inside the SUV footprint + 0.15 m (from the true SUV pose) removed |
| NO-SUV | the recorded scans of the paired drive without the SUV (same seed, ego speed and ego stop point) |

ORACLE-2x120 (perfect boxes) is dropped by owner decision: no masks, no replays. Ground truth is used for ORACLE-B, for
scoring, and for detector labels only, never inside YOLO-2x120.

### Detector settings (YOLO-2x120, as A5)

- Model: `~/thesis_data/cam2x120/yolo/runs/c2x120_seedA/weights/best.pt` (YOLOv8n fine-tuned, single class, epoch 60).
- Confidence threshold 0.458 (chosen on validation only), imgsz 1280, FP32, ultralytics predict defaults, run offline on the
  recorded scan-paired frames (`scripts/cam_yolo_masks.py`).
- Masking rule: each return → base_link → camera frame; masked if its image column u = cx − fx·y_c/x_c lies inside a box and
  its depth x_c ≤ (nearest return inside that box) + 0.6 m (depth gate 0.6 m; the node default 0.8 m is unchanged). Union over
  boxes and both cameras.
- Training range: ego 0.3–0.7 m/s, SUV 0.3–0.8 m/s. Ego 0.8 m/s (S1, S2) and closing speed 1.6 m/s (S2) are outside it.
  Not retrained (owner rule). The simulated cameras have no motion blur or rolling shutter, so this is a limitation of
  the test, not evidence of robustness to real motion blur.

### Metrics

Localization (`scripts/loc_score.py`): SLAM's base_link estimate E = C∘O (C slam_map → odom, O odom → base_link) is aligned
once to the true pose at the first SLAM transform and compared with the true pose G (`/odom_combined`, scoring only) at every
true-pose sample in the window from the first SLAM transform to ego stop + 5 s.

- RMS (main metric), final (last sample) and max of the position error |xy(E′) − xy(G)|, in m.
- Heading error final, wrap(yaw(E′) − yaw(G)), in degrees. Differences between conditions of one drive often come in
  steps of exactly 0.2°. This matches SLAM Toolbox's fine angular search step (fine_search_angle_offset 0.00349 rad = 0.2° in
  the package's shipped configs; not set in our params file, so the node default applies, value NOT VERIFIED), so small
  heading differences are quantised.
- Signed along-track error: (xy(E′) − xy(G)) projected on the true heading, + = the estimate is ahead of the truth; final
  value and mean over the window, in m.
- Scans processed by SLAM: `/pose` messages SLAM Toolbox published in the replay (one per processed scan). "In range": the
  same count restricted to times when the SUV's nearest footprint point was within 12 m of the laser.

Ghost cells (`loc_score.py`, `scripts/speed_analyze.py`): for every 1 s map, occupied cells (≥ 65) mapped to world
coordinates with the same alignment and counted in the SUV lane y 0.5–1.1 m, −9.8 < x < 9.8 m.

- The SUV's stop time t_suv_stop is the first time after which the SUV stays below 1 mm/s until the recording ends (true
  pose). A map before t_suv_stop belongs to the **moving phase**; at or after it, to the **parked phase**. If the SUV is still
  moving in the last 0.2 s of the recording there is no parked phase (S1 by design: its SUV parks ~24 s after the
  recording ends). NO-SUV uses the t_suv_stop of its paired SUV drive.
- **Ghost-seconds (moving)** = Σ over moving-phase maps of (lane cells × time to the next map), in cell·s. Only this figure
  is called ghosts.
- Peak ghost cells = highest lane count in a moving-phase map.
- Parked phase (a parked car is a real static object, not a ghost): lane cell·s, peak and final count in the parked phase,
  split into cells within 0.5 m of the SUV's rest x (the car) and elsewhere (trail).
- Lane cells in the last map of the replay regardless of phase (`lane_final`).

Detector (`scripts/speed_detector_eval.py`): every saved frame is labelled from the true SUV pose by projecting the SUV
model's vertices (`scripts/cam_autolabel.py`). Positive frame (status `label`): hit if a detection has IoU ≥ 0.5 with the
label (the highest-confidence such detection is the match); every other detection on it is a false positive. Negative frame
(SUV not in view): every detection is a false positive. Excluded frames (SUV under 6 px, sliver, occluded, cut by the image
border, no SUV pose) count neither as hit, miss nor false positive. Range = distance SUV to camera, bins 0–2.5, 2.5–4, 4–6,
6–8, 8–10, > 10 m. Only detections at or above the threshold exist in the output, so every correct confidence is ≥ 0.458 by
construction. Masking share and precision come from the LiDAR mask:
share = masked SUV returns / SUV returns (SUV return = inside the true footprint + 0.15 m), precision = masked SUV returns /
all masked returns. Wrong masked returns are assigned to the nearest structure (side walls, end walls, parked boxes, near the
SUV, other).

### Statistics

Per scenario, 20 seeds, paired by seed. Differences a − b per seed; count of seeds where a is better (lower) / worse; mean
difference with t-based 95 % CI; two-sided paired t-test; exact two-sided Wilcoxon signed-rank test (zero differences
dropped). At n = 20 with no ties the smallest possible Wilcoxon p is 2/2²⁰ = 1.9 × 10⁻⁶. Share of ORACLE-B's recovery kept by
YOLO-2x120 = (RAW − YOLO) / (RAW − ORACLE-B) of the means, 95 % range from 10 000 bootstrap resamples of the seeds
(numpy rng seed 0). Cross-scenario: per-seed 2 × 2 contrasts of the harm over S1–S4 (ego-speed effect, SUV-speed effect,
interaction) and exploratory 5-point fits including REF; with five settings these fits are descriptive only.

### Versions and commits

- NVIDIA GeForce RTX 4060, driver 595.99.02 on all 120 drives (`driver.txt`); NVIDIA and kernel packages held.
- Scripts in `~/ros2_ws` (this repository): de8ab75 (batch recorder, per-drive check, along-track error, detections CSV),
  c111515 (step 2 recordings check), b64f26a (offline pipeline, detector evaluation, scoring), 9f4bf90 (report generator,
  final-map lane cells), 6e0d9d6 (unmasked returns by camera coverage, report generator fixes), 9c3b2ea (step 3 offline and
  scoring check). This report and its plots are committed after them.
- Package `robotverseny_gazebo24` de943be (not pushed; its origin is upstream).

## 2. Run log

### Recordings (2026-11-02, 19:05–21:24, unattended; `scripts/speed_batch_record.sh`, log `speed/run/batch.log`)

- 120 / 120 valid drives: 80 SUV drives (S1–S4 × seeds 1–20) and 40 NO-SUV drives (20 at ego 0.8, 20 at ego 0.3).
- Checks on every drive (`paired_record.sh` validity + `scripts/speed_drive_check.py`): no gz segfault; ego stop seen;
  message minimums scaled to drive length (`MIN_DRIVE_S` 33 s at ego 0.8, 60 s at ego 0.3: /tf ≥ 500 × that, /scan ≥ 10 ×,
  /imu ≥ 200 ×, /odom_combined and /odometry/filtered ≥ 50 ×, /pose ≥ 50, /map ≥ 2–3); camera frames saved for ≥ 98 % of scans
  per camera; SUV removal confirmed on NO-SUV drives; commanded speeds and stop points in launch.log; SUV-band returns from the
  extracted scans (0 on NO-SUV, ≥ 100 on SUV drives); bit-identical leading IMU samples between each SUV drive and its NO-SUV
  pair; equal drawn wheel errors in each pair.
- 3 failed attempts in total (limit 3, not exceeded), each re-recorded once automatically and passed; failed attempts kept:

| Drive | Failed check | Cause |
|---|---|---|
| S1 seed 8 SUV (`S1/s8_suv_failed1`) | /tf 1335 messages (needed 16 500; normal ~44 000) | the recorder lost /tf, other topics complete; same failure as cam2x120 s12_suv (2026-10-26); cause inside the recorder NOT VERIFIED |
| S1 seed 11 SUV (`S1/s11_suv_failed1`) | frames.csv missing | `paired_frame_saver.py` died mid-drive in rclpy take_message ("RuntimeError: Unable to convert call argument to Python object"); bag complete |
| NO-SUV ego 0.3 seed 19 (`nosuv_e03/s19_nosuv_failed1`) | frames.csv missing | same RuntimeError; bag complete |

- Ranges over the valid drives:

| Group | /tf min..max | /scan min..max | required /tf, /scan |
|---|---|---|---|
| nosuv_e08 | 43188..43883 | 398..403 | 16500, 330 |
| nosuv_e03 | 78263..80374 | 718..738 | 30000, 600 |
| S1 | 42693..44660 | 392..410 | 16500, 330 |
| S2 | 43188..44714 | 397..411 | 16500, 330 |
| S3 | 78362..80455 | 719..739 | 30000, 600 |
| S4 | 77948..79430 | 716..729 | 30000, 600 |

- Leading bit-identical IMU samples over the 80 SUV / NO-SUV pairs: 10..125, median 21. Drawn wheel errors equal in all 80
  pairs. SUV-band returns 0 on all 40 NO-SUV drives.
- Driver 595.99.02 (RTX 4060) on every drive. No leftover process after the batch.
- Disclosed changes to the checks: (1) the SUV-band count was taken from the extracted scans instead of the live
  band_check.log before the batch started (the live count ignores the laser mount and counts the end wall: A5 s1_nosuv 92
  live, 0 extracted); (2) the IMU pass mark was lowered from ≥ 10 to ≥ 1 leading identical sample after seed 1, with no drive
  failed (one sample of six identical doubles already proves equal biases; 10 was an arbitrary figure; no drive had fewer
  than 10, so no result changed).

### Offline pass (2026-11-02 21:23:56 – 2026-11-03 04:38:44, unattended; `scripts/speed_offline.sh`, log `speed/run/offline.log`)

- Vertex labels for all 80 SUV drives × 2 cameras (160 label sets; 0 errors in the four autolabel logs).
- YOLO-2x120 masks for all 80 SUV drives (detections CSV written per drive).
- 280 / 280 replays completed: RAW, ORACLE-B and YOLO-2x120 for each of the 80 SUV drives, RAW for each of the 40 NO-SUV
  drives. SLAM log warnings/errors 0 in all 280. Every replay received exactly the recorded number of scans (/scan in the
  replay = /scan in the bag, 280 / 280). SLAM processed 100–144 scans per replay (/pose).
- No leftover processes after the pass (checked by command line: no ros2 / slam / gz / rosbag process; only the idle
  ros2cli daemon).

### Scoring (2026-11-03)

- `scripts/speed_analyze.py` on seeds 1–20 of S1–S4 and REF (A5 replays re-scored); `scripts/speed_detector_eval.py`
  on all 80 SUV drives; `scripts/speed_report.py` for sections 3–8 and the plots.

### Re-recording of 19 drives (2026-11-05 / 06; `docs/thesis_recorder_fix_rerecord_leadcar_2026-11-05.txt`)

- Drives that failed the new odom → base_link gap check (gap 0.13–1.71 s, all starting 0.24–0.61 s into the drive):
  S1 s16, s19; S2 s1, s10, s11, s19; S3 s7, s13, s15, s19; S4 s8, s10, s13, s17 (SUV drives); NO-SUV ego 0.8 s9, s13; NO-SUV
  ego 0.3 s4; REF s2, s7 (SUV drives). Old drives kept as `<dir>_tfgap_old`, their labels in `labels/replaced_tfgap_2026-11-05/`.
- Re-recorded 2026-11-05 23:08–23:40 with the paused-start recorder (same seeds, launch arguments and checks as the batch, plus
  the gap check and a late-delivery check): 19 / 19 valid, max gap 0.040–0.045 s, 0 late deliveries; 1 failed attempt (S3 s13,
  frame-saver crash, re-recorded). All 22 pairs with a re-recorded drive (20 speed, 2 REF) have ≥ 21 leading bit-identical IMU samples
  (equal per-run biases), including the 6 SUV drives kept from the batch whose NO-SUV partner was re-recorded.
- The NO-SUV drives' SUV is now removed before the first sim step (was ~2.8–3.2 s; it is 18 m from the ego, outside the LiDAR
  range, in both cases). The drivers start at sim 0.6 s (first ego motion 0.82–0.86 s; batch median 0.82 s).
- Offline (2026-11-06 03:43–05:06): labels, YOLO-2x120 masks and 51 replays redone; every replay received all scans, 0 SLAM
  warnings. Re-scored with the unchanged scripts; the pre-update analysis is kept in `speed/analysis_before_rerecord_2026-11-05/`.

## 3. Per-seed tables

One 20-row table per condition within each scenario, then the YOLO table. Heading = signed final heading error, deg. Along = signed along-track error at the end of the scoring window, m (+ = SLAM ahead of the truth). Ghost-s = moving phase only. Parked cell-s and parked peak = parked phase, not ghosts. Peak = moving-phase peak. Scans = scans processed by SLAM.

### S1 (0.8, 0.3)

**RAW**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1633 | 0.2502 | 0.2503 | +0.518 | +0.2473 | 277.4 | 31 | 0.0 | 0 | 119 |
| 2 | 0.1233 | 0.1808 | 0.2047 | +0.432 | +0.1732 | 229.0 | 30 | 0.0 | 0 | 120 |
| 3 | 0.1755 | 0.2691 | 0.2712 | -1.211 | +0.2315 | 273.6 | 30 | 0.0 | 0 | 120 |
| 4 | 0.1311 | 0.1947 | 0.2107 | +0.560 | +0.1912 | 276.6 | 30 | 0.0 | 0 | 118 |
| 5 | 0.1382 | 0.2136 | 0.2155 | +0.439 | +0.2135 | 213.4 | 30 | 0.0 | 0 | 118 |
| 6 | 0.1260 | 0.1888 | 0.1988 | +0.074 | +0.1883 | 265.7 | 33 | 0.0 | 0 | 119 |
| 7 | 0.1555 | 0.2359 | 0.2505 | -1.094 | +0.1716 | 269.9 | 33 | 0.0 | 0 | 119 |
| 8 | 0.1195 | 0.1800 | 0.1903 | +0.316 | +0.1749 | 269.0 | 35 | 0.0 | 0 | 117 |
| 9 | 0.1268 | 0.1779 | 0.2104 | -1.253 | +0.1426 | 200.7 | 31 | 0.0 | 0 | 119 |
| 10 | 0.1110 | 0.1590 | 0.1767 | +0.282 | +0.1576 | 203.4 | 35 | 0.0 | 0 | 118 |
| 11 | 0.1552 | 0.2431 | 0.2451 | -0.172 | +0.2417 | 210.1 | 31 | 0.0 | 0 | 118 |
| 12 | 0.1503 | 0.2356 | 0.2360 | -1.313 | +0.1719 | 207.2 | 31 | 0.0 | 0 | 119 |
| 13 | 0.1501 | 0.2268 | 0.2361 | -1.249 | +0.1817 | 274.8 | 31 | 0.0 | 0 | 120 |
| 14 | 0.1704 | 0.2512 | 0.2633 | -0.260 | +0.2488 | 205.4 | 31 | 0.0 | 0 | 119 |
| 15 | 0.1411 | 0.2255 | 0.2257 | +0.159 | +0.2243 | 251.0 | 29 | 0.0 | 0 | 118 |
| 16 | 0.1705 | 0.2657 | 0.2679 | -1.188 | +0.2292 | 225.6 | 30 | 0.0 | 0 | 118 |
| 17 | 0.1625 | 0.2569 | 0.2627 | -1.256 | +0.2040 | 217.1 | 31 | 0.0 | 0 | 118 |
| 18 | 0.1325 | 0.2019 | 0.2137 | -0.015 | +0.2019 | 270.8 | 32 | 0.0 | 0 | 118 |
| 19 | 0.1771 | 0.2736 | 0.2759 | -1.115 | +0.2028 | 240.1 | 32 | 0.0 | 0 | 119 |
| 20 | 0.1322 | 0.2069 | 0.2130 | -1.125 | +0.1634 | 223.8 | 30 | 0.0 | 0 | 117 |

**YOLO-2x120**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1003 | 0.1423 | 0.1573 | +0.518 | +0.1373 | 73.0 | 9 | 0.0 | 0 | 119 |
| 2 | 0.0747 | 0.1071 | 0.1277 | +0.432 | +0.0932 | 75.5 | 8 | 0.0 | 0 | 120 |
| 3 | 0.1408 | 0.2163 | 0.2186 | -1.611 | +0.1513 | 110.8 | 8 | 0.0 | 0 | 120 |
| 4 | 0.0390 | 0.0514 | 0.0767 | +0.360 | +0.0513 | 35.0 | 7 | 0.0 | 0 | 118 |
| 5 | 0.0862 | 0.1286 | 0.1467 | +0.639 | +0.1201 | 113.1 | 7 | 0.0 | 0 | 118 |
| 6 | 0.0950 | 0.1489 | 0.1504 | +0.074 | +0.1483 | 84.8 | 7 | 0.0 | 0 | 119 |
| 7 | 0.1204 | 0.1833 | 0.1951 | -1.294 | +0.0914 | 105.9 | 9 | 0.0 | 0 | 119 |
| 8 | 0.0766 | 0.1132 | 0.1164 | +0.316 | +0.1049 | 107.6 | 9 | 0.0 | 0 | 117 |
| 9 | 0.1294 | 0.2005 | 0.2059 | -1.653 | +0.0918 | 54.0 | 8 | 0.0 | 0 | 119 |
| 10 | 0.0787 | 0.1162 | 0.1251 | +0.082 | +0.1076 | 110.8 | 10 | 0.0 | 0 | 118 |
| 11 | 0.0970 | 0.1426 | 0.1446 | -0.172 | +0.1417 | 52.6 | 6 | 0.0 | 0 | 118 |
| 12 | 0.1224 | 0.1948 | 0.1950 | -1.712 | +0.0818 | 58.6 | 9 | 0.0 | 0 | 119 |
| 13 | 0.1179 | 0.1772 | 0.1892 | -1.249 | +0.1117 | 76.5 | 8 | 0.0 | 0 | 120 |
| 14 | 0.1011 | 0.1433 | 0.1630 | -0.260 | +0.1388 | 39.6 | 7 | 0.0 | 0 | 119 |
| 15 | 0.0681 | 0.1110 | 0.1111 | +0.159 | +0.1093 | 88.7 | 7 | 0.0 | 0 | 118 |
| 16 | 0.1016 | 0.1619 | 0.1639 | -1.188 | +0.0892 | 65.4 | 6 | 0.0 | 0 | 118 |
| 17 | 0.1226 | 0.1992 | 0.2000 | -1.456 | +0.1139 | 60.0 | 6 | 0.0 | 0 | 118 |
| 18 | 0.0574 | 0.0819 | 0.0960 | -0.015 | +0.0819 | 120.6 | 9 | 0.0 | 0 | 118 |
| 19 | 0.1426 | 0.2223 | 0.2278 | -1.315 | +0.1228 | 67.9 | 7 | 0.0 | 0 | 119 |
| 20 | 0.1122 | 0.1796 | 0.1835 | -1.325 | +0.1134 | 112.5 | 10 | 0.0 | 0 | 117 |

**ORACLE-B**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1000 | 0.1425 | 0.1574 | +0.518 | +0.1373 | 0.0 | 0 | 0.0 | 0 | 119 |
| 2 | 0.0674 | 0.0986 | 0.1092 | +0.432 | +0.0832 | 5.0 | 1 | 0.0 | 0 | 120 |
| 3 | 0.1327 | 0.2059 | 0.2085 | -1.411 | +0.1414 | 0.0 | 0 | 0.0 | 0 | 120 |
| 4 | 0.0331 | 0.0413 | 0.0668 | +0.360 | +0.0413 | 0.0 | 0 | 0.0 | 0 | 118 |
| 5 | 0.0794 | 0.1235 | 0.1254 | +0.439 | +0.1235 | 0.0 | 0 | 0.0 | 0 | 118 |
| 6 | 0.0831 | 0.1290 | 0.1305 | +0.074 | +0.1283 | 0.0 | 0 | 0.0 | 0 | 119 |
| 7 | 0.1160 | 0.1843 | 0.1905 | -1.494 | +0.0714 | 0.0 | 0 | 0.0 | 0 | 119 |
| 8 | 0.0747 | 0.1132 | 0.1182 | +0.316 | +0.1049 | 0.0 | 0 | 0.0 | 0 | 117 |
| 9 | 0.1231 | 0.1921 | 0.1959 | -1.653 | +0.0718 | 0.0 | 0 | 0.0 | 0 | 119 |
| 10 | 0.0750 | 0.1056 | 0.1228 | +0.082 | +0.0976 | 0.0 | 0 | 0.0 | 0 | 118 |
| 11 | 0.0982 | 0.1426 | 0.1511 | -0.172 | +0.1417 | 0.0 | 0 | 0.0 | 0 | 118 |
| 12 | 0.1172 | 0.1852 | 0.1854 | -1.512 | +0.0719 | 3.0 | 1 | 0.0 | 0 | 119 |
| 13 | 0.1112 | 0.1669 | 0.1745 | -1.249 | +0.1017 | 0.0 | 0 | 0.0 | 0 | 120 |
| 14 | 0.0737 | 0.0953 | 0.1236 | -0.260 | +0.0888 | 0.0 | 0 | 0.0 | 0 | 119 |
| 15 | 0.0527 | 0.0813 | 0.0847 | -0.041 | +0.0793 | 0.0 | 0 | 0.0 | 0 | 118 |
| 16 | 0.0994 | 0.1617 | 0.1631 | -1.188 | +0.0892 | 0.0 | 0 | 0.0 | 0 | 118 |
| 17 | 0.1204 | 0.1931 | 0.1939 | -1.456 | +0.1039 | 0.0 | 0 | 0.0 | 0 | 118 |
| 18 | 0.0474 | 0.0645 | 0.0949 | +0.185 | +0.0619 | 0.0 | 0 | 0.0 | 0 | 118 |
| 19 | 0.1416 | 0.2170 | 0.2220 | -1.315 | +0.1128 | 0.0 | 0 | 0.0 | 0 | 119 |
| 20 | 0.1029 | 0.1671 | 0.1680 | -1.125 | +0.0934 | 0.0 | 0 | 0.0 | 0 | 117 |

**NO-SUV**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1022 | 0.1554 | 0.1555 | +0.430 | +0.1470 | 0.0 | 0 | 0.0 | 0 | 119 |
| 2 | 0.1007 | 0.1457 | 0.1588 | +0.416 | +0.1351 | 0.0 | 0 | 0.0 | 0 | 119 |
| 3 | 0.1115 | 0.1763 | 0.1781 | -1.152 | +0.1112 | 0.0 | 0 | 0.0 | 0 | 120 |
| 4 | 0.0677 | 0.1061 | 0.1085 | +0.622 | +0.1010 | 0.0 | 0 | 0.0 | 0 | 118 |
| 5 | 0.0678 | 0.1009 | 0.1024 | +0.445 | +0.0831 | 0.0 | 0 | 0.0 | 0 | 117 |
| 6 | 0.1126 | 0.1530 | 0.1714 | +0.319 | +0.1485 | 0.0 | 0 | 0.0 | 0 | 119 |
| 7 | 0.1407 | 0.2201 | 0.2212 | -1.377 | +0.1109 | 0.0 | 0 | 0.0 | 0 | 119 |
| 8 | 0.0566 | 0.0843 | 0.0899 | +0.443 | +0.0642 | 0.0 | 0 | 0.0 | 0 | 117 |
| 9 | 0.0966 | 0.1487 | 0.1580 | -1.454 | +0.0774 | 0.0 | 0 | 0.0 | 0 | 119 |
| 10 | 0.0675 | 0.0979 | 0.1065 | +0.234 | +0.0727 | 0.0 | 0 | 0.0 | 0 | 118 |
| 11 | 0.1081 | 0.1567 | 0.1627 | -0.486 | +0.1214 | 0.0 | 0 | 0.0 | 0 | 118 |
| 12 | 0.1097 | 0.1743 | 0.1743 | -1.619 | +0.1027 | 0.0 | 0 | 0.0 | 0 | 119 |
| 13 | 0.1242 | 0.1963 | 0.2010 | -1.546 | +0.0917 | 0.0 | 0 | 0.0 | 0 | 120 |
| 14 | 0.0774 | 0.1081 | 0.1246 | -0.289 | +0.0992 | 0.0 | 0 | 0.0 | 0 | 119 |
| 15 | 0.0809 | 0.1231 | 0.1239 | +0.039 | +0.1190 | 0.0 | 0 | 0.0 | 0 | 116 |
| 16 | 0.1075 | 0.1726 | 0.1736 | -1.231 | +0.0996 | 0.0 | 0 | 0.0 | 0 | 119 |
| 17 | 0.0995 | 0.1458 | 0.1525 | -0.822 | +0.1140 | 0.0 | 0 | 0.0 | 0 | 119 |
| 18 | 0.0722 | 0.1026 | 0.1197 | +0.172 | +0.1019 | 0.0 | 0 | 0.0 | 0 | 118 |
| 19 | 0.1051 | 0.1609 | 0.1629 | -1.166 | +0.1034 | 0.0 | 0 | 0.0 | 0 | 119 |
| 20 | 0.1323 | 0.2143 | 0.2150 | -1.417 | +0.0558 | 0.0 | 0 | 0.0 | 0 | 117 |

**YOLO-2x120 masks and detector, per seed**

| seed | SUV points masked % | precision % | SUV points | masked | wrong | hits | hit rate % | FP | frames | lowest correct conf |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 71.14 | 97.06 | 1251 | 917 | 27 | 281/281 | 100.00 | 0 | 694 | 0.894 |
| 2 | 72.06 | 97.12 | 1217 | 903 | 26 | 274/274 | 100.00 | 0 | 674 | 0.885 |
| 3 | 71.90 | 97.38 | 1242 | 917 | 24 | 280/280 | 100.00 | 0 | 698 | 0.889 |
| 4 | 72.25 | 96.39 | 1218 | 913 | 33 | 277/277 | 100.00 | 0 | 685 | 0.902 |
| 5 | 71.78 | 97.35 | 1226 | 904 | 24 | 278/278 | 100.00 | 0 | 687 | 0.898 |
| 6 | 71.80 | 97.23 | 1220 | 901 | 25 | 277/277 | 100.00 | 0 | 685 | 0.902 |
| 7 | 72.26 | 96.48 | 1215 | 910 | 32 | 278/278 | 100.00 | 0 | 688 | 0.901 |
| 8 | 72.24 | 96.48 | 1214 | 909 | 32 | 277/277 | 100.00 | 0 | 687 | 0.902 |
| 9 | 71.61 | 97.14 | 1233 | 909 | 26 | 277/277 | 100.00 | 0 | 684 | 0.889 |
| 10 | 71.99 | 96.70 | 1221 | 909 | 30 | 279/279 | 100.00 | 0 | 690 | 0.902 |
| 11 | 73.36 | 96.96 | 1216 | 920 | 28 | 274/274 | 100.00 | 0 | 683 | 0.902 |
| 12 | 71.92 | 96.92 | 1225 | 909 | 28 | 275/275 | 100.00 | 0 | 683 | 0.896 |
| 13 | 71.26 | 97.45 | 1235 | 903 | 23 | 278/278 | 100.00 | 0 | 686 | 0.888 |
| 14 | 71.96 | 97.01 | 1216 | 902 | 27 | 277/277 | 100.00 | 0 | 685 | 0.902 |
| 15 | 72.84 | 96.72 | 1215 | 915 | 30 | 272/272 | 100.00 | 0 | 681 | 0.902 |
| 16 | 71.72 | 96.60 | 1227 | 911 | 31 | 279/279 | 100.00 | 0 | 689 | 0.902 |
| 17 | 71.73 | 97.25 | 1231 | 908 | 25 | 276/276 | 100.00 | 0 | 685 | 0.896 |
| 18 | 73.36 | 96.61 | 1205 | 915 | 31 | 274/274 | 100.00 | 0 | 683 | 0.901 |
| 19 | 71.71 | 96.39 | 1230 | 915 | 33 | 281/281 | 100.00 | 0 | 693 | 0.901 |
| 20 | 71.71 | 97.46 | 1230 | 905 | 23 | 276/276 | 100.00 | 0 | 685 | 0.894 |

### S2 (0.8, 0.8)

**RAW**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1541 | 0.2282 | 0.2282 | +0.433 | +0.2274 | 89.0 | 30 | 0.0 | 0 | 119 |
| 2 | 0.1504 | 0.2162 | 0.2251 | +0.106 | +0.2143 | 82.0 | 31 | 0.0 | 0 | 120 |
| 3 | 0.1554 | 0.2208 | 0.2272 | -1.410 | +0.1914 | 90.0 | 30 | 0.0 | 0 | 121 |
| 4 | 0.1471 | 0.2060 | 0.2143 | +0.404 | +0.2060 | 93.0 | 30 | 0.0 | 0 | 118 |
| 5 | 0.1390 | 0.1941 | 0.2167 | +0.526 | +0.1935 | 83.0 | 31 | 0.0 | 0 | 118 |
| 6 | 0.1597 | 0.1992 | 0.2365 | +0.285 | +0.1883 | 85.3 | 29 | 0.0 | 0 | 119 |
| 7 | 0.1871 | 0.2709 | 0.2874 | -1.160 | +0.2216 | 94.0 | 36 | 0.0 | 0 | 119 |
| 8 | 0.1344 | 0.1864 | 0.2000 | +0.078 | +0.1842 | 87.0 | 34 | 0.0 | 0 | 117 |
| 9 | 0.1785 | 0.2492 | 0.2667 | -1.165 | +0.2272 | 81.0 | 34 | 0.0 | 0 | 118 |
| 10 | 0.1282 | 0.1682 | 0.2042 | +0.641 | +0.1681 | 95.0 | 30 | 0.0 | 0 | 118 |
| 11 | 0.1497 | 0.2145 | 0.2225 | -0.319 | +0.2014 | 90.0 | 31 | 0.0 | 0 | 119 |
| 12 | 0.1326 | 0.1985 | 0.1989 | -1.299 | +0.1628 | 93.0 | 29 | 0.0 | 0 | 119 |
| 13 | 0.2000 | 0.2835 | 0.2914 | -1.353 | +0.2320 | 82.0 | 32 | 0.0 | 0 | 120 |
| 14 | 0.1483 | 0.2019 | 0.2178 | -0.328 | +0.1993 | 90.0 | 30 | 0.0 | 0 | 119 |
| 15 | 0.1237 | 0.1792 | 0.1824 | +0.008 | +0.1787 | 85.0 | 30 | 0.0 | 0 | 117 |
| 16 | 0.1810 | 0.2677 | 0.2768 | -1.164 | +0.2088 | 85.0 | 28 | 0.0 | 0 | 117 |
| 17 | 0.1681 | 0.2413 | 0.2571 | -1.220 | +0.1840 | 83.0 | 33 | 0.0 | 0 | 119 |
| 18 | 0.1579 | 0.2239 | 0.2363 | +0.161 | +0.2229 | 87.1 | 32 | 0.0 | 0 | 118 |
| 19 | 0.1292 | 0.1929 | 0.1943 | -1.302 | +0.1445 | 84.0 | 30 | 0.0 | 0 | 118 |
| 20 | 0.1822 | 0.2560 | 0.2632 | -1.208 | +0.2126 | 84.3 | 31 | 0.0 | 0 | 118 |

**YOLO-2x120**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1170 | 0.1784 | 0.1785 | +0.433 | +0.1774 | 5.0 | 2 | 0.0 | 0 | 119 |
| 2 | 0.0923 | 0.1365 | 0.1473 | +0.106 | +0.1343 | 3.0 | 1 | 0.0 | 0 | 120 |
| 3 | 0.1153 | 0.1773 | 0.1795 | -1.210 | +0.1415 | 4.0 | 1 | 0.0 | 0 | 121 |
| 4 | 0.0988 | 0.1429 | 0.1546 | +0.204 | +0.1410 | 4.0 | 1 | 0.0 | 0 | 118 |
| 5 | 0.0796 | 0.1137 | 0.1273 | +0.126 | +0.1136 | 8.0 | 3 | 0.0 | 0 | 118 |
| 6 | 0.1192 | 0.1525 | 0.1882 | +0.285 | +0.1383 | 3.0 | 1 | 0.0 | 0 | 119 |
| 7 | 0.1252 | 0.1916 | 0.2025 | -1.160 | +0.1116 | 6.0 | 2 | 0.0 | 0 | 119 |
| 8 | 0.0702 | 0.1080 | 0.1089 | +0.078 | +0.1042 | 7.0 | 3 | 0.0 | 0 | 117 |
| 9 | 0.1178 | 0.1696 | 0.1821 | -1.365 | +0.1171 | 13.0 | 4 | 0.0 | 0 | 118 |
| 10 | 0.0931 | 0.1379 | 0.1471 | +0.241 | +0.1180 | 6.0 | 2 | 0.0 | 0 | 118 |
| 11 | 0.1072 | 0.1595 | 0.1635 | -0.319 | +0.1414 | 3.0 | 1 | 0.0 | 0 | 119 |
| 12 | 0.1008 | 0.1652 | 0.1655 | -1.499 | +0.0824 | 2.0 | 1 | 0.0 | 0 | 119 |
| 13 | 0.1541 | 0.2275 | 0.2344 | -1.353 | +0.1722 | 3.0 | 1 | 0.0 | 0 | 120 |
| 14 | 0.1054 | 0.1430 | 0.1584 | -0.328 | +0.1393 | 3.0 | 2 | 0.0 | 0 | 119 |
| 15 | 0.0729 | 0.1021 | 0.1205 | -0.192 | +0.0986 | 3.0 | 1 | 0.0 | 0 | 117 |
| 16 | 0.1354 | 0.2150 | 0.2163 | -1.364 | +0.1186 | 10.0 | 3 | 0.0 | 0 | 117 |
| 17 | 0.1190 | 0.1836 | 0.1874 | -1.220 | +0.0940 | 11.0 | 4 | 0.0 | 0 | 119 |
| 18 | 0.0871 | 0.1246 | 0.1376 | +0.161 | +0.1229 | 2.0 | 1 | 0.0 | 0 | 118 |
| 19 | 0.0986 | 0.1459 | 0.1593 | -1.102 | +0.0845 | 3.0 | 1 | 0.0 | 0 | 118 |
| 20 | 0.1098 | 0.1700 | 0.1740 | -1.208 | +0.0926 | 3.0 | 1 | 0.0 | 0 | 118 |

**ORACLE-B**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1169 | 0.1784 | 0.1785 | +0.433 | +0.1774 | 0.0 | 0 | 0.0 | 0 | 119 |
| 2 | 0.0856 | 0.1267 | 0.1442 | +0.106 | +0.1243 | 0.0 | 0 | 0.0 | 0 | 120 |
| 3 | 0.0913 | 0.1432 | 0.1449 | -1.410 | +0.0914 | 0.0 | 0 | 0.0 | 0 | 121 |
| 4 | 0.0859 | 0.1255 | 0.1333 | +0.204 | +0.1210 | 2.0 | 1 | 0.0 | 0 | 118 |
| 5 | 0.0642 | 0.0946 | 0.1071 | +0.526 | +0.0935 | 0.0 | 0 | 0.0 | 0 | 118 |
| 6 | 0.0958 | 0.1260 | 0.1502 | +0.285 | +0.1083 | 0.0 | 0 | 0.0 | 0 | 119 |
| 7 | 0.1232 | 0.1916 | 0.2025 | -1.160 | +0.1116 | 0.0 | 0 | 0.0 | 0 | 119 |
| 8 | 0.0547 | 0.0795 | 0.0813 | +0.078 | +0.0742 | 0.0 | 0 | 0.0 | 0 | 117 |
| 9 | 0.1235 | 0.1922 | 0.1961 | -1.565 | +0.1167 | 0.0 | 0 | 0.0 | 0 | 118 |
| 10 | 0.0930 | 0.1431 | 0.1494 | +0.041 | +0.1078 | 0.0 | 0 | 0.0 | 0 | 118 |
| 11 | 0.0889 | 0.1336 | 0.1365 | -0.319 | +0.1114 | 0.0 | 0 | 0.0 | 0 | 119 |
| 12 | 0.0906 | 0.1542 | 0.1544 | -1.499 | +0.0425 | 5.0 | 2 | 0.0 | 0 | 119 |
| 13 | 0.1422 | 0.2132 | 0.2188 | -1.353 | +0.1521 | 0.0 | 0 | 0.0 | 0 | 120 |
| 14 | 0.0874 | 0.1236 | 0.1289 | -0.328 | +0.1193 | 2.0 | 1 | 0.0 | 0 | 119 |
| 15 | 0.0401 | 0.0600 | 0.0730 | +0.008 | +0.0587 | 0.0 | 0 | 0.0 | 0 | 117 |
| 16 | 0.1241 | 0.1997 | 0.2007 | -1.364 | +0.0886 | 0.0 | 0 | 0.0 | 0 | 117 |
| 17 | 0.1163 | 0.1810 | 0.1836 | -1.220 | +0.0840 | 0.0 | 0 | 0.0 | 0 | 119 |
| 18 | 0.0839 | 0.1247 | 0.1369 | +0.161 | +0.1229 | 0.0 | 0 | 0.0 | 0 | 118 |
| 19 | 0.0978 | 0.1533 | 0.1543 | -1.302 | +0.0845 | 0.0 | 0 | 0.0 | 0 | 118 |
| 20 | 0.0963 | 0.1557 | 0.1582 | -1.208 | +0.0626 | 0.0 | 0 | 0.0 | 0 | 118 |

**NO-SUV**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1022 | 0.1554 | 0.1555 | +0.430 | +0.1470 | 0.0 | 0 | 0.0 | 0 | 119 |
| 2 | 0.1007 | 0.1457 | 0.1588 | +0.416 | +0.1351 | 0.0 | 0 | 0.0 | 0 | 119 |
| 3 | 0.1115 | 0.1763 | 0.1781 | -1.152 | +0.1112 | 0.0 | 0 | 0.0 | 0 | 120 |
| 4 | 0.0677 | 0.1061 | 0.1085 | +0.622 | +0.1010 | 0.0 | 0 | 0.0 | 0 | 118 |
| 5 | 0.0678 | 0.1009 | 0.1024 | +0.445 | +0.0831 | 0.0 | 0 | 0.0 | 0 | 117 |
| 6 | 0.1126 | 0.1530 | 0.1714 | +0.319 | +0.1485 | 0.0 | 0 | 0.0 | 0 | 119 |
| 7 | 0.1407 | 0.2201 | 0.2212 | -1.377 | +0.1109 | 0.0 | 0 | 0.0 | 0 | 119 |
| 8 | 0.0566 | 0.0843 | 0.0899 | +0.443 | +0.0642 | 0.0 | 0 | 0.0 | 0 | 117 |
| 9 | 0.0966 | 0.1487 | 0.1580 | -1.454 | +0.0774 | 0.0 | 0 | 0.0 | 0 | 119 |
| 10 | 0.0675 | 0.0979 | 0.1065 | +0.234 | +0.0727 | 0.0 | 0 | 0.0 | 0 | 118 |
| 11 | 0.1081 | 0.1567 | 0.1627 | -0.486 | +0.1214 | 0.0 | 0 | 0.0 | 0 | 118 |
| 12 | 0.1097 | 0.1743 | 0.1743 | -1.619 | +0.1027 | 0.0 | 0 | 0.0 | 0 | 119 |
| 13 | 0.1242 | 0.1963 | 0.2010 | -1.546 | +0.0917 | 0.0 | 0 | 0.0 | 0 | 120 |
| 14 | 0.0774 | 0.1081 | 0.1246 | -0.289 | +0.0992 | 0.0 | 0 | 0.0 | 0 | 119 |
| 15 | 0.0809 | 0.1231 | 0.1239 | +0.039 | +0.1190 | 0.0 | 0 | 0.0 | 0 | 116 |
| 16 | 0.1075 | 0.1726 | 0.1736 | -1.231 | +0.0996 | 0.0 | 0 | 0.0 | 0 | 119 |
| 17 | 0.0995 | 0.1458 | 0.1525 | -0.822 | +0.1140 | 0.0 | 0 | 0.0 | 0 | 119 |
| 18 | 0.0722 | 0.1026 | 0.1197 | +0.172 | +0.1019 | 0.0 | 0 | 0.0 | 0 | 118 |
| 19 | 0.1051 | 0.1609 | 0.1629 | -1.166 | +0.1034 | 0.0 | 0 | 0.0 | 0 | 119 |
| 20 | 0.1323 | 0.2143 | 0.2150 | -1.417 | +0.0558 | 0.0 | 0 | 0.0 | 0 | 117 |

**YOLO-2x120 masks and detector, per seed**

| seed | SUV points masked % | precision % | SUV points | masked | wrong | hits | hit rate % | FP | frames | lowest correct conf |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 70.91 | 97.52 | 722 | 525 | 13 | 128/128 | 100.00 | 0 | 534 | 0.906 |
| 2 | 70.35 | 97.10 | 715 | 518 | 15 | 129/129 | 100.00 | 0 | 530 | 0.903 |
| 3 | 70.95 | 97.53 | 723 | 526 | 13 | 128/128 | 100.00 | 0 | 533 | 0.907 |
| 4 | 70.04 | 97.12 | 721 | 520 | 15 | 130/130 | 100.00 | 0 | 535 | 0.895 |
| 5 | 70.71 | 97.31 | 717 | 521 | 14 | 130/130 | 100.00 | 0 | 535 | 0.887 |
| 6 | 70.15 | 96.73 | 717 | 520 | 17 | 130/130 | 100.00 | 0 | 535 | 0.885 |
| 7 | 70.78 | 97.33 | 722 | 525 | 14 | 129/129 | 100.00 | 0 | 533 | 0.904 |
| 8 | 71.21 | 97.55 | 726 | 530 | 13 | 128/128 | 100.00 | 0 | 532 | 0.904 |
| 9 | 70.10 | 96.92 | 719 | 520 | 16 | 129/129 | 100.00 | 0 | 533 | 0.900 |
| 10 | 70.41 | 97.48 | 713 | 515 | 13 | 128/128 | 100.00 | 0 | 536 | 0.906 |
| 11 | 70.91 | 97.52 | 722 | 525 | 13 | 128/128 | 100.00 | 0 | 536 | 0.906 |
| 12 | 69.76 | 97.10 | 721 | 518 | 15 | 130/130 | 100.00 | 0 | 544 | 0.895 |
| 13 | 71.19 | 97.72 | 722 | 526 | 12 | 128/128 | 100.00 | 0 | 531 | 0.904 |
| 14 | 71.70 | 97.75 | 728 | 534 | 12 | 128/128 | 100.00 | 0 | 531 | 0.902 |
| 15 | 69.67 | 97.10 | 722 | 518 | 15 | 130/130 | 100.00 | 0 | 534 | 0.895 |
| 16 | 70.08 | 97.31 | 722 | 520 | 14 | 130/130 | 100.00 | 0 | 534 | 0.882 |
| 17 | 70.43 | 96.93 | 717 | 521 | 16 | 130/130 | 100.00 | 0 | 534 | 0.885 |
| 18 | 71.05 | 97.71 | 722 | 525 | 12 | 128/128 | 100.00 | 0 | 532 | 0.905 |
| 19 | 70.65 | 97.69 | 719 | 520 | 12 | 128/128 | 100.00 | 0 | 536 | 0.906 |
| 20 | 70.47 | 97.68 | 718 | 518 | 12 | 128/128 | 100.00 | 0 | 531 | 0.906 |

### S3 (0.3, 0.3)

**RAW**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.1147 | 0.1661 | 0.1773 | -0.177 | +0.1635 | 223.0 | 33 | 0.0 | 0 | 110 |
| 2 | 0.1151 | 0.1777 | 0.1944 | -0.133 | +0.1597 | 244.0 | 34 | 0.0 | 0 | 104 |
| 3 | 0.1037 | 0.1776 | 0.1779 | -0.910 | +0.1529 | 226.0 | 31 | 0.0 | 0 | 101 |
| 4 | 0.0873 | 0.1397 | 0.1514 | -0.170 | +0.1231 | 237.3 | 31 | 0.0 | 0 | 117 |
| 5 | 0.1277 | 0.1781 | 0.1988 | +0.404 | +0.1763 | 251.2 | 35 | 0.0 | 0 | 131 |
| 6 | 0.0961 | 0.1394 | 0.1627 | -0.067 | +0.1306 | 243.1 | 31 | 0.0 | 0 | 101 |
| 7 | 0.1239 | 0.1863 | 0.2044 | -0.744 | +0.1637 | 231.0 | 32 | 0.0 | 0 | 112 |
| 8 | 0.0682 | 0.1070 | 0.1272 | +0.599 | +0.0975 | 189.0 | 30 | 0.0 | 0 | 144 |
| 9 | 0.1184 | 0.1952 | 0.1960 | -0.872 | +0.1690 | 205.0 | 34 | 0.0 | 0 | 122 |
| 10 | 0.0784 | 0.1227 | 0.1335 | +0.129 | +0.1072 | 198.0 | 31 | 0.0 | 0 | 135 |
| 11 | 0.1057 | 0.1617 | 0.1800 | -0.585 | +0.1489 | 230.2 | 30 | 0.0 | 0 | 106 |
| 12 | 0.0755 | 0.1305 | 0.1343 | -1.080 | +0.0970 | 251.0 | 35 | 0.0 | 0 | 108 |
| 13 | 0.0814 | 0.1265 | 0.1334 | -0.800 | +0.1137 | 231.0 | 32 | 0.0 | 0 | 102 |
| 14 | 0.1214 | 0.1956 | 0.2050 | -0.856 | +0.1430 | 205.0 | 31 | 0.0 | 0 | 102 |
| 15 | 0.0602 | 0.0921 | 0.1086 | +0.219 | +0.0881 | 202.0 | 32 | 0.0 | 0 | 137 |
| 16 | 0.0863 | 0.1281 | 0.1429 | -0.476 | +0.1244 | 239.0 | 35 | 0.0 | 0 | 128 |
| 17 | 0.1122 | 0.1817 | 0.1834 | -0.615 | +0.1709 | 241.1 | 34 | 0.0 | 0 | 101 |
| 18 | 0.0954 | 0.1484 | 0.1683 | +0.028 | +0.1482 | 200.0 | 31 | 0.0 | 0 | 120 |
| 19 | 0.0930 | 0.1516 | 0.1552 | -0.767 | +0.1182 | 248.0 | 34 | 0.0 | 0 | 112 |
| 20 | 0.1169 | 0.1941 | 0.2079 | -1.210 | +0.0717 | 245.3 | 32 | 0.0 | 0 | 115 |

**YOLO-2x120**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0279 | 0.0452 | 0.0653 | +0.023 | +0.0436 | 11.0 | 2 | 0.0 | 0 | 110 |
| 2 | 0.0463 | 0.0727 | 0.0903 | +0.067 | +0.0599 | 9.0 | 2 | 0.0 | 0 | 104 |
| 3 | 0.0573 | 0.1094 | 0.1096 | -0.910 | +0.0731 | 18.0 | 2 | 0.0 | 0 | 101 |
| 4 | 0.0493 | 0.0950 | 0.0976 | -0.170 | +0.0429 | 11.0 | 2 | 0.0 | 0 | 117 |
| 5 | 0.0320 | 0.0573 | 0.0625 | +0.404 | +0.0513 | 16.0 | 3 | 0.0 | 0 | 131 |
| 6 | 0.0414 | 0.0701 | 0.0756 | -0.067 | +0.0506 | 0.0 | 0 | 0.0 | 0 | 101 |
| 7 | 0.0626 | 0.1151 | 0.1177 | -0.944 | +0.0285 | 19.0 | 2 | 0.0 | 0 | 112 |
| 8 | 0.0327 | 0.0511 | 0.0603 | +0.399 | -0.0425 | 15.0 | 2 | 0.0 | 0 | 144 |
| 9 | 0.0656 | 0.1212 | 0.1212 | -1.072 | +0.0590 | 10.0 | 1 | 0.0 | 0 | 122 |
| 10 | 0.0401 | 0.0695 | 0.0713 | +0.129 | -0.0029 | 27.0 | 3 | 0.0 | 0 | 135 |
| 11 | 0.0494 | 0.0866 | 0.0975 | -0.585 | +0.0589 | 15.0 | 2 | 0.0 | 0 | 106 |
| 12 | 0.0514 | 0.0985 | 0.0986 | -1.080 | +0.0370 | 33.0 | 4 | 0.0 | 0 | 108 |
| 13 | 0.0509 | 0.0912 | 0.0956 | -1.000 | +0.0335 | 14.0 | 2 | 0.0 | 0 | 102 |
| 14 | 0.0761 | 0.1303 | 0.1333 | -0.656 | +0.0431 | 25.0 | 3 | 0.0 | 0 | 102 |
| 15 | 0.0276 | 0.0378 | 0.0639 | -0.181 | -0.0119 | 7.0 | 1 | 0.0 | 0 | 137 |
| 16 | 0.0249 | 0.0469 | 0.0484 | -0.676 | +0.0143 | 27.0 | 3 | 0.0 | 0 | 128 |
| 17 | 0.0487 | 0.0888 | 0.0965 | -0.815 | +0.0608 | 23.0 | 3 | 0.0 | 0 | 101 |
| 18 | 0.0169 | 0.0210 | 0.0389 | +0.228 | +0.0182 | 10.0 | 1 | 0.0 | 0 | 120 |
| 19 | 0.0663 | 0.1249 | 0.1249 | -0.967 | +0.0379 | 2.0 | 1 | 0.0 | 0 | 112 |
| 20 | 0.1028 | 0.1789 | 0.1844 | -1.210 | -0.0382 | 13.0 | 2 | 0.0 | 0 | 115 |

**ORACLE-B**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0114 | 0.0038 | 0.0308 | +0.023 | +0.0036 | 0.0 | 0 | 0.0 | 0 | 110 |
| 2 | 0.0304 | 0.0458 | 0.0513 | +0.067 | +0.0199 | 0.0 | 0 | 0.0 | 0 | 104 |
| 3 | 0.0557 | 0.1066 | 0.1070 | -0.910 | +0.0630 | 0.0 | 0 | 0.0 | 0 | 101 |
| 4 | 0.0448 | 0.0729 | 0.0849 | -0.170 | -0.0071 | 0.0 | 0 | 0.0 | 0 | 117 |
| 5 | 0.0292 | 0.0424 | 0.0686 | +0.204 | +0.0313 | 6.0 | 1 | 0.0 | 0 | 131 |
| 6 | 0.0359 | 0.0579 | 0.0620 | -0.067 | +0.0306 | 0.0 | 0 | 0.0 | 0 | 101 |
| 7 | 0.0498 | 0.0862 | 0.0952 | -0.744 | +0.0186 | 0.0 | 0 | 0.0 | 0 | 112 |
| 8 | 0.0455 | 0.0589 | 0.0875 | +0.399 | -0.0525 | 0.0 | 0 | 0.0 | 0 | 144 |
| 9 | 0.0648 | 0.1252 | 0.1252 | -1.072 | +0.0288 | 0.0 | 0 | 0.0 | 0 | 122 |
| 10 | 0.0475 | 0.0722 | 0.0780 | +0.129 | -0.0129 | 0.0 | 0 | 0.0 | 0 | 135 |
| 11 | 0.0416 | 0.0801 | 0.0813 | -0.585 | +0.0489 | 0.0 | 0 | 0.0 | 0 | 106 |
| 12 | 0.0452 | 0.0804 | 0.0874 | -0.880 | +0.0270 | 0.0 | 0 | 0.0 | 0 | 108 |
| 13 | 0.0391 | 0.0666 | 0.0766 | -0.800 | -0.0064 | 0.0 | 0 | 0.0 | 0 | 102 |
| 14 | 0.0705 | 0.1230 | 0.1230 | -0.656 | +0.0031 | 0.0 | 0 | 0.0 | 0 | 102 |
| 15 | 0.0308 | 0.0367 | 0.0639 | -0.181 | -0.0119 | 0.0 | 0 | 0.0 | 0 | 137 |
| 16 | 0.0307 | 0.0567 | 0.0567 | -0.676 | -0.0057 | 0.0 | 0 | 0.0 | 0 | 128 |
| 17 | 0.0392 | 0.0742 | 0.0833 | -0.815 | +0.0308 | 0.0 | 0 | 0.0 | 0 | 101 |
| 18 | 0.0187 | 0.0302 | 0.0489 | +0.228 | +0.0282 | 0.0 | 0 | 0.0 | 0 | 120 |
| 19 | 0.0651 | 0.1222 | 0.1222 | -0.967 | +0.0279 | 0.0 | 0 | 0.0 | 0 | 112 |
| 20 | 0.1215 | 0.2160 | 0.2160 | -1.410 | -0.0685 | 0.0 | 0 | 0.0 | 0 | 115 |

**NO-SUV**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0513 | 0.0771 | 0.1007 | -0.140 | +0.0737 | 0.0 | 0 | 0.0 | 0 | 102 |
| 2 | 0.0271 | 0.0405 | 0.0560 | -0.006 | +0.0257 | 0.0 | 0 | 0.0 | 0 | 103 |
| 3 | 0.0291 | 0.0562 | 0.0562 | -0.710 | +0.0435 | 0.0 | 0 | 0.0 | 0 | 100 |
| 4 | 0.0414 | 0.0723 | 0.0728 | -0.043 | +0.0128 | 0.0 | 0 | 0.0 | 0 | 117 |
| 5 | 0.0251 | 0.0404 | 0.0563 | +0.053 | +0.0312 | 0.0 | 0 | 0.0 | 0 | 125 |
| 6 | 0.0403 | 0.0705 | 0.0740 | +0.149 | +0.0604 | 0.0 | 0 | 0.0 | 0 | 100 |
| 7 | 0.0591 | 0.1135 | 0.1144 | -0.823 | +0.0484 | 0.0 | 0 | 0.0 | 0 | 110 |
| 8 | 0.0276 | 0.0333 | 0.0560 | +0.131 | -0.0315 | 0.0 | 0 | 0.0 | 0 | 144 |
| 9 | 0.0616 | 0.1141 | 0.1144 | -1.336 | -0.0217 | 0.0 | 0 | 0.0 | 0 | 125 |
| 10 | 0.0655 | 0.0963 | 0.1019 | -0.117 | -0.0430 | 0.0 | 0 | 0.0 | 0 | 135 |
| 11 | 0.0828 | 0.1451 | 0.1460 | -0.519 | +0.0692 | 0.0 | 0 | 0.0 | 0 | 105 |
| 12 | 0.0371 | 0.0699 | 0.0734 | -1.029 | +0.0421 | 0.0 | 0 | 0.0 | 0 | 111 |
| 13 | 0.0419 | 0.0744 | 0.0829 | -0.826 | +0.0134 | 0.0 | 0 | 0.0 | 0 | 101 |
| 14 | 0.0780 | 0.1423 | 0.1423 | -0.796 | -0.0064 | 0.0 | 0 | 0.0 | 0 | 101 |
| 15 | 0.0168 | 0.0069 | 0.0558 | -0.067 | -0.0026 | 0.0 | 0 | 0.0 | 0 | 138 |
| 16 | 0.0509 | 0.0953 | 0.1013 | -1.002 | +0.0147 | 0.0 | 0 | 0.0 | 0 | 124 |
| 17 | 0.0632 | 0.1104 | 0.1208 | -0.906 | -0.0246 | 0.0 | 0 | 0.0 | 0 | 100 |
| 18 | 0.0269 | 0.0299 | 0.0534 | +0.468 | -0.0119 | 0.0 | 0 | 0.0 | 0 | 121 |
| 19 | 0.0925 | 0.1717 | 0.1718 | -1.271 | -0.0125 | 0.0 | 0 | 0.0 | 0 | 112 |
| 20 | 0.0632 | 0.1152 | 0.1153 | -0.949 | +0.0126 | 0.0 | 0 | 0.0 | 0 | 115 |

**YOLO-2x120 masks and detector, per seed**

| seed | SUV points masked % | precision % | SUV points | masked | wrong | hits | hit rate % | FP | frames | lowest correct conf |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 70.72 | 97.08 | 1926 | 1403 | 41 | 343/343 | 100.00 | 0 | 1095 | 0.895 |
| 2 | 70.29 | 97.61 | 1915 | 1379 | 33 | 344/344 | 100.00 | 0 | 1086 | 0.883 |
| 3 | 70.35 | 97.39 | 1912 | 1381 | 36 | 345/345 | 100.00 | 0 | 1095 | 0.883 |
| 4 | 70.45 | 97.41 | 1919 | 1388 | 36 | 344/344 | 100.00 | 0 | 1093 | 0.901 |
| 5 | 70.45 | 97.26 | 1912 | 1385 | 38 | 344/344 | 100.00 | 0 | 1103 | 0.885 |
| 6 | 70.71 | 97.42 | 1922 | 1395 | 36 | 344/344 | 100.00 | 0 | 1093 | 0.888 |
| 7 | 70.53 | 97.47 | 1914 | 1385 | 35 | 344/344 | 100.00 | 0 | 1088 | 0.886 |
| 8 | 70.28 | 97.53 | 1911 | 1377 | 34 | 344/344 | 100.00 | 0 | 1084 | 0.882 |
| 9 | 70.69 | 97.28 | 1921 | 1396 | 38 | 344/344 | 100.00 | 0 | 1083 | 0.892 |
| 10 | 70.46 | 97.19 | 1916 | 1389 | 39 | 344/344 | 100.00 | 0 | 1084 | 0.901 |
| 11 | 70.86 | 97.29 | 1925 | 1402 | 38 | 343/343 | 100.00 | 0 | 1091 | 0.894 |
| 12 | 70.32 | 97.61 | 1914 | 1379 | 33 | 344/344 | 100.00 | 0 | 1094 | 0.902 |
| 13 | 70.42 | 97.47 | 1917 | 1385 | 35 | 344/344 | 100.00 | 0 | 1088 | 0.901 |
| 14 | 70.51 | 97.55 | 1916 | 1385 | 34 | 344/344 | 100.00 | 0 | 1093 | 0.901 |
| 15 | 70.24 | 97.46 | 1912 | 1378 | 35 | 344/344 | 100.00 | 0 | 1089 | 0.882 |
| 16 | 70.42 | 97.41 | 1920 | 1388 | 36 | 344/344 | 100.00 | 0 | 1093 | 0.901 |
| 17 | 70.52 | 97.61 | 1910 | 1380 | 33 | 344/344 | 100.00 | 0 | 1093 | 0.884 |
| 18 | 70.58 | 97.35 | 1927 | 1397 | 37 | 343/343 | 100.00 | 0 | 1101 | 0.895 |
| 19 | 70.34 | 97.47 | 1915 | 1382 | 35 | 344/344 | 100.00 | 0 | 1091 | 0.883 |
| 20 | 70.48 | 97.48 | 1924 | 1391 | 35 | 343/343 | 100.00 | 0 | 1089 | 0.901 |

### S4 (0.3, 0.8)

**RAW**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0585 | 0.0792 | 0.0951 | +0.297 | +0.0736 | 92.0 | 13 | 0.0 | 0 | 106 |
| 2 | 0.0592 | 0.0880 | 0.1043 | -0.083 | +0.0649 | 133.0 | 18 | 0.0 | 0 | 105 |
| 3 | 0.0769 | 0.1208 | 0.1331 | -0.599 | +0.1136 | 105.0 | 16 | 0.0 | 0 | 101 |
| 4 | 0.0692 | 0.1197 | 0.1239 | -0.069 | +0.0927 | 132.0 | 23 | 0.0 | 0 | 118 |
| 5 | 0.0283 | 0.0353 | 0.0539 | +0.017 | +0.0312 | 117.0 | 15 | 0.0 | 0 | 122 |
| 6 | 0.0372 | 0.0482 | 0.0744 | +0.231 | +0.0407 | 93.0 | 14 | 0.0 | 0 | 101 |
| 7 | 0.0376 | 0.0683 | 0.0706 | -0.530 | +0.0189 | 112.0 | 16 | 7.0 | 1 | 110 |
| 8 | 0.0344 | 0.0528 | 0.0534 | -0.184 | +0.0067 | 111.0 | 18 | 0.0 | 0 | 144 |
| 9 | 0.0630 | 0.1156 | 0.1156 | -0.882 | +0.0490 | 136.0 | 20 | 0.0 | 0 | 122 |
| 10 | 0.0385 | 0.0676 | 0.0677 | -0.103 | +0.0172 | 131.0 | 19 | 0.0 | 0 | 136 |
| 11 | 0.0644 | 0.0896 | 0.1031 | -0.036 | +0.0891 | 96.0 | 16 | 0.0 | 0 | 105 |
| 12 | 0.0824 | 0.1518 | 0.1523 | -1.120 | +0.0862 | 110.1 | 19 | 0.0 | 0 | 111 |
| 13 | 0.0701 | 0.1167 | 0.1282 | -0.534 | +0.1039 | 117.0 | 16 | 0.0 | 0 | 101 |
| 14 | 0.0571 | 0.1025 | 0.1070 | -0.559 | +0.0433 | 113.0 | 16 | 0.0 | 0 | 100 |
| 15 | 0.0341 | 0.0383 | 0.0723 | +0.310 | +0.0073 | 109.0 | 18 | 0.0 | 0 | 138 |
| 16 | 0.0409 | 0.0754 | 0.0760 | -0.849 | +0.0146 | 111.0 | 17 | 0.0 | 0 | 128 |
| 17 | 0.0678 | 0.1344 | 0.1345 | -1.252 | +0.0393 | 108.0 | 17 | 0.0 | 0 | 102 |
| 18 | 0.0649 | 0.0887 | 0.1044 | +0.294 | +0.0781 | 97.0 | 15 | 0.0 | 0 | 121 |
| 19 | 0.0633 | 0.1206 | 0.1227 | -0.897 | +0.0580 | 102.0 | 16 | 0.0 | 0 | 115 |
| 20 | 0.0703 | 0.1329 | 0.1332 | -1.141 | +0.0324 | 99.0 | 15 | 0.0 | 0 | 116 |

**YOLO-2x120**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0313 | 0.0549 | 0.0566 | -0.103 | +0.0436 | 11.0 | 2 | 0.0 | 0 | 106 |
| 2 | 0.0379 | 0.0670 | 0.0752 | +0.117 | +0.0650 | 15.0 | 2 | 0.0 | 0 | 105 |
| 3 | 0.0617 | 0.0843 | 0.1077 | -0.599 | +0.0736 | 0.0 | 0 | 0.0 | 0 | 101 |
| 4 | 0.0442 | 0.0762 | 0.0820 | -0.069 | +0.0429 | 14.0 | 2 | 0.0 | 0 | 118 |
| 5 | 0.0458 | 0.0771 | 0.0772 | -0.183 | -0.0090 | 0.0 | 0 | 0.0 | 0 | 122 |
| 6 | 0.0475 | 0.0753 | 0.0970 | +0.231 | +0.0707 | 15.0 | 2 | 0.0 | 0 | 101 |
| 7 | 0.0378 | 0.0727 | 0.0728 | -0.930 | -0.0111 | 23.0 | 3 | 0.0 | 0 | 110 |
| 8 | 0.0368 | 0.0575 | 0.0600 | -0.184 | -0.0300 | 20.0 | 3 | 0.0 | 0 | 144 |
| 9 | 0.0630 | 0.1137 | 0.1155 | -0.882 | +0.0190 | 0.0 | 0 | 0.0 | 0 | 122 |
| 10 | 0.0447 | 0.0666 | 0.0745 | +0.097 | -0.0328 | 0.0 | 0 | 0.0 | 0 | 136 |
| 11 | 0.0183 | 0.0215 | 0.0447 | -0.036 | +0.0191 | 0.0 | 0 | 0.0 | 0 | 105 |
| 12 | 0.0826 | 0.1574 | 0.1579 | -1.320 | +0.0860 | 12.0 | 2 | 0.0 | 0 | 111 |
| 13 | 0.0631 | 0.1062 | 0.1124 | -0.934 | +0.0636 | 8.0 | 1 | 0.0 | 0 | 101 |
| 14 | 0.0555 | 0.0944 | 0.0948 | -0.559 | -0.0167 | 0.0 | 0 | 0.0 | 0 | 100 |
| 15 | 0.0361 | 0.0571 | 0.0609 | +0.310 | -0.0427 | 0.0 | 0 | 0.0 | 0 | 138 |
| 16 | 0.0415 | 0.0768 | 0.0774 | -0.849 | +0.0146 | 18.0 | 2 | 0.0 | 0 | 128 |
| 17 | 0.0631 | 0.1205 | 0.1227 | -1.052 | +0.0245 | 8.0 | 1 | 0.0 | 0 | 102 |
| 18 | 0.0441 | 0.0639 | 0.0767 | +0.294 | +0.0481 | 6.0 | 1 | 0.0 | 0 | 121 |
| 19 | 0.0540 | 0.1083 | 0.1083 | -0.897 | +0.0280 | 19.0 | 2 | 0.0 | 0 | 115 |
| 20 | 0.0615 | 0.1226 | 0.1228 | -1.141 | +0.0224 | 0.0 | 0 | 0.0 | 0 | 116 |

**ORACLE-B**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0313 | 0.0549 | 0.0566 | -0.103 | +0.0436 | 0.0 | 0 | 0.0 | 0 | 106 |
| 2 | 0.0278 | 0.0454 | 0.0572 | +0.317 | +0.0450 | 0.0 | 0 | 0.0 | 0 | 105 |
| 3 | 0.0530 | 0.0797 | 0.0919 | -0.599 | +0.0636 | 0.0 | 0 | 0.0 | 0 | 101 |
| 4 | 0.0442 | 0.0762 | 0.0820 | -0.069 | +0.0429 | 0.0 | 0 | 0.0 | 0 | 118 |
| 5 | 0.0494 | 0.0823 | 0.0826 | -0.183 | -0.0290 | 0.0 | 0 | 0.0 | 0 | 122 |
| 6 | 0.0263 | 0.0401 | 0.0600 | +0.231 | +0.0307 | 0.0 | 0 | 0.0 | 0 | 101 |
| 7 | 0.0365 | 0.0712 | 0.0712 | -0.930 | -0.0011 | 0.0 | 0 | 0.0 | 0 | 110 |
| 8 | 0.0437 | 0.0621 | 0.0779 | -0.184 | -0.0333 | 0.0 | 0 | 0.0 | 0 | 144 |
| 9 | 0.0752 | 0.1429 | 0.1442 | -1.282 | +0.0186 | 0.0 | 0 | 0.0 | 0 | 122 |
| 10 | 0.0428 | 0.0569 | 0.0700 | +0.097 | -0.0128 | 0.0 | 0 | 0.0 | 0 | 136 |
| 11 | 0.0259 | 0.0307 | 0.0546 | -0.036 | +0.0291 | 0.0 | 0 | 0.0 | 0 | 105 |
| 12 | 0.0785 | 0.1510 | 0.1510 | -1.320 | +0.0059 | 0.0 | 0 | 0.0 | 0 | 111 |
| 13 | 0.0609 | 0.1071 | 0.1141 | -0.934 | +0.0738 | 0.0 | 0 | 0.0 | 0 | 101 |
| 14 | 0.0535 | 0.0932 | 0.0933 | -0.559 | -0.0067 | 0.0 | 0 | 0.0 | 0 | 100 |
| 15 | 0.0545 | 0.0729 | 0.0839 | +0.310 | -0.0627 | 0.0 | 0 | 0.0 | 0 | 138 |
| 16 | 0.0420 | 0.0775 | 0.0781 | -0.849 | +0.0146 | 0.0 | 0 | 0.0 | 0 | 128 |
| 17 | 0.0584 | 0.1180 | 0.1181 | -1.052 | +0.0646 | 0.0 | 0 | 0.0 | 0 | 102 |
| 18 | 0.0416 | 0.0717 | 0.0801 | +0.294 | +0.0581 | 0.0 | 0 | 0.0 | 0 | 121 |
| 19 | 0.0479 | 0.0878 | 0.0879 | -0.697 | -0.0018 | 0.0 | 0 | 0.0 | 0 | 115 |
| 20 | 0.0659 | 0.1268 | 0.1268 | -1.141 | -0.0076 | 0.0 | 0 | 0.0 | 0 | 116 |

**NO-SUV**

| seed | RMS m | final m | max m | heading deg | along m | ghost-s | peak | parked cell-s | parked peak | scans |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0513 | 0.0771 | 0.1007 | -0.140 | +0.0737 | 0.0 | 0 | 0.0 | 0 | 102 |
| 2 | 0.0271 | 0.0405 | 0.0560 | -0.006 | +0.0257 | 0.0 | 0 | 0.0 | 0 | 103 |
| 3 | 0.0291 | 0.0562 | 0.0562 | -0.710 | +0.0435 | 0.0 | 0 | 0.0 | 0 | 100 |
| 4 | 0.0414 | 0.0723 | 0.0728 | -0.043 | +0.0128 | 0.0 | 0 | 0.0 | 0 | 117 |
| 5 | 0.0251 | 0.0404 | 0.0563 | +0.053 | +0.0312 | 0.0 | 0 | 0.0 | 0 | 125 |
| 6 | 0.0403 | 0.0705 | 0.0740 | +0.149 | +0.0604 | 0.0 | 0 | 0.0 | 0 | 100 |
| 7 | 0.0591 | 0.1135 | 0.1144 | -0.823 | +0.0484 | 0.0 | 0 | 0.0 | 0 | 110 |
| 8 | 0.0276 | 0.0333 | 0.0560 | +0.131 | -0.0315 | 0.0 | 0 | 0.0 | 0 | 144 |
| 9 | 0.0616 | 0.1141 | 0.1144 | -1.336 | -0.0217 | 0.0 | 0 | 0.0 | 0 | 125 |
| 10 | 0.0655 | 0.0963 | 0.1019 | -0.117 | -0.0430 | 0.0 | 0 | 0.0 | 0 | 135 |
| 11 | 0.0828 | 0.1451 | 0.1460 | -0.519 | +0.0692 | 0.0 | 0 | 0.0 | 0 | 105 |
| 12 | 0.0371 | 0.0699 | 0.0734 | -1.029 | +0.0421 | 0.0 | 0 | 0.0 | 0 | 111 |
| 13 | 0.0419 | 0.0744 | 0.0829 | -0.826 | +0.0134 | 0.0 | 0 | 0.0 | 0 | 101 |
| 14 | 0.0780 | 0.1423 | 0.1423 | -0.796 | -0.0064 | 0.0 | 0 | 0.0 | 0 | 101 |
| 15 | 0.0168 | 0.0069 | 0.0558 | -0.067 | -0.0026 | 0.0 | 0 | 0.0 | 0 | 138 |
| 16 | 0.0509 | 0.0953 | 0.1013 | -1.002 | +0.0147 | 0.0 | 0 | 0.0 | 0 | 124 |
| 17 | 0.0632 | 0.1104 | 0.1208 | -0.906 | -0.0246 | 0.0 | 0 | 0.0 | 0 | 100 |
| 18 | 0.0269 | 0.0299 | 0.0534 | +0.468 | -0.0119 | 0.0 | 0 | 0.0 | 0 | 121 |
| 19 | 0.0925 | 0.1717 | 0.1718 | -1.271 | -0.0125 | 0.0 | 0 | 0.0 | 0 | 112 |
| 20 | 0.0632 | 0.1152 | 0.1153 | -0.949 | +0.0126 | 0.0 | 0 | 0.0 | 0 | 115 |

**YOLO-2x120 masks and detector, per seed**

| seed | SUV points masked % | precision % | SUV points | masked | wrong | hits | hit rate % | FP | frames | lowest correct conf |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 72.12 | 97.87 | 1277 | 941 | 20 | 281/281 | 100.00 | 0 | 1005 | 0.905 |
| 2 | 72.10 | 97.88 | 1283 | 945 | 20 | 282/282 | 100.00 | 0 | 1016 | 0.882 |
| 3 | 72.18 | 97.87 | 1276 | 941 | 20 | 281/281 | 100.00 | 0 | 1018 | 0.905 |
| 4 | 71.98 | 97.67 | 1281 | 944 | 22 | 281/281 | 100.00 | 0 | 1017 | 0.895 |
| 5 | 72.27 | 97.55 | 1266 | 938 | 23 | 281/281 | 100.00 | 0 | 1007 | 0.903 |
| 6 | 72.15 | 98.09 | 1282 | 943 | 18 | 282/282 | 100.00 | 0 | 1018 | 0.887 |
| 7 | 71.96 | 97.78 | 1284 | 945 | 21 | 282/282 | 100.00 | 0 | 1017 | 0.893 |
| 8 | 72.02 | 97.99 | 1283 | 943 | 19 | 280/280 | 100.00 | 0 | 1008 | 0.895 |
| 9 | 72.25 | 97.77 | 1272 | 940 | 21 | 282/282 | 100.00 | 0 | 1016 | 0.902 |
| 10 | 72.17 | 97.96 | 1265 | 932 | 19 | 280/280 | 100.00 | 0 | 1016 | 0.902 |
| 11 | 72.01 | 97.45 | 1272 | 940 | 24 | 280/280 | 100.00 | 0 | 1008 | 0.904 |
| 12 | 72.23 | 98.20 | 1282 | 943 | 17 | 281/281 | 100.00 | 0 | 1017 | 0.882 |
| 13 | 72.01 | 97.76 | 1272 | 937 | 21 | 280/280 | 100.00 | 0 | 1010 | 0.898 |
| 14 | 71.83 | 97.97 | 1278 | 937 | 19 | 279/279 | 100.00 | 0 | 1015 | 0.888 |
| 15 | 72.37 | 97.57 | 1274 | 945 | 23 | 282/282 | 100.00 | 0 | 1020 | 0.905 |
| 16 | 71.96 | 97.88 | 1284 | 944 | 20 | 281/281 | 100.00 | 0 | 1017 | 0.895 |
| 17 | 72.12 | 97.86 | 1266 | 933 | 20 | 280/280 | 100.00 | 0 | 1012 | 0.902 |
| 18 | 72.07 | 98.09 | 1282 | 942 | 18 | 280/280 | 100.00 | 0 | 1007 | 0.905 |
| 19 | 71.81 | 97.67 | 1284 | 944 | 22 | 281/281 | 100.00 | 0 | 1018 | 0.896 |
| 20 | 71.91 | 97.96 | 1271 | 933 | 19 | 278/278 | 100.00 | 0 | 1011 | 0.884 |

## 4. Per-scenario summary tables

Mean, sd (ddof 1), median, min, max over the 20 seeds.

### S1 (0.8, 0.3)

| metric | condition | mean | sd | median | min | max |
|---|---|---|---|---|---|---|
| SLAM RMS m | RAW | 0.1456 | 0.0201 | 0.1456 | 0.1110 | 0.1771 |
| SLAM RMS m | YOLO-2x120 | 0.0992 | 0.0278 | 0.1007 | 0.0390 | 0.1426 |
| SLAM RMS m | ORACLE-B | 0.0925 | 0.0295 | 0.0988 | 0.0331 | 0.1416 |
| SLAM RMS m | NO-SUV | 0.0971 | 0.0233 | 0.1015 | 0.0566 | 0.1407 |
| final m | RAW | 0.2219 | 0.0344 | 0.2262 | 0.1590 | 0.2736 |
| final m | YOLO-2x120 | 0.1511 | 0.0460 | 0.1461 | 0.0514 | 0.2223 |
| final m | ORACLE-B | 0.1405 | 0.0496 | 0.1425 | 0.0413 | 0.2170 |
| final m | NO-SUV | 0.1472 | 0.0392 | 0.1508 | 0.0843 | 0.2201 |
| max m | RAW | 0.2309 | 0.0291 | 0.2308 | 0.1767 | 0.2759 |
| max m | YOLO-2x120 | 0.1597 | 0.0421 | 0.1601 | 0.0767 | 0.2278 |
| max m | ORACLE-B | 0.1493 | 0.0435 | 0.1542 | 0.0668 | 0.2220 |
| max m | NO-SUV | 0.1530 | 0.0372 | 0.1584 | 0.0899 | 0.2212 |
| |final heading| deg | RAW | 0.702 | 0.483 | 0.539 | 0.015 | 1.313 |
| |final heading| deg | YOLO-2x120 | 0.792 | 0.616 | 0.579 | 0.015 | 1.712 |
| |final heading| deg | ORACLE-B | 0.764 | 0.593 | 0.479 | 0.041 | 1.653 |
| |final heading| deg | NO-SUV | 0.784 | 0.526 | 0.554 | 0.039 | 1.619 |
| max |heading| deg | RAW | 0.718 | 0.466 | 0.540 | 0.093 | 1.316 |
| max |heading| deg | YOLO-2x120 | 0.821 | 0.586 | 0.579 | 0.093 | 1.716 |
| max |heading| deg | ORACLE-B | 0.794 | 0.564 | 0.500 | 0.093 | 1.653 |
| max |heading| deg | NO-SUV | 0.801 | 0.508 | 0.557 | 0.172 | 1.619 |
| along-track final m | RAW | 0.1981 | 0.0315 | 0.1965 | 0.1426 | 0.2488 |
| along-track final m | YOLO-2x120 | 0.1101 | 0.0257 | 0.1105 | 0.0513 | 0.1513 |
| along-track final m | ORACLE-B | 0.0973 | 0.0277 | 0.0955 | 0.0413 | 0.1417 |
| along-track final m | NO-SUV | 0.1030 | 0.0249 | 0.1023 | 0.0558 | 0.1485 |
| along-track mean m | RAW | 0.0988 | 0.0163 | 0.0980 | 0.0788 | 0.1300 |
| along-track mean m | YOLO-2x120 | 0.0570 | 0.0155 | 0.0539 | 0.0257 | 0.0835 |
| along-track mean m | ORACLE-B | 0.0511 | 0.0164 | 0.0492 | 0.0213 | 0.0802 |
| along-track mean m | NO-SUV | 0.0546 | 0.0162 | 0.0567 | 0.0245 | 0.0894 |
| ghost-s (moving) | RAW | 240.2 | 29.4 | 234.5 | 200.7 | 277.4 |
| ghost-s (moving) | YOLO-2x120 | 80.6 | 26.7 | 76.0 | 35.0 | 120.6 |
| ghost-s (moving) | ORACLE-B | 0.4 | 1.3 | 0.0 | 0.0 | 5.0 |
| ghost-s (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| peak ghost cells (moving) | RAW | 31.3 | 1.6 | 31.0 | 29.0 | 35.0 |
| peak ghost cells (moving) | YOLO-2x120 | 7.8 | 1.3 | 8.0 | 6.0 | 10.0 |
| peak ghost cells (moving) | ORACLE-B | 0.1 | 0.3 | 0.0 | 0.0 | 1.0 |
| peak ghost cells (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | RAW | 2.7 | 1.5 | 3.0 | 0.0 | 5.0 |
| lane cells in the final map | YOLO-2x120 | 2.5 | 1.7 | 2.5 | 0.0 | 5.0 |
| lane cells in the final map | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| scans processed | RAW | 118.5 | 0.9 | 118.5 | 117.0 | 120.0 |
| scans processed | YOLO-2x120 | 118.5 | 0.9 | 118.5 | 117.0 | 120.0 |
| scans processed | ORACLE-B | 118.5 | 0.9 | 118.5 | 117.0 | 120.0 |
| scans processed | NO-SUV | 118.5 | 1.1 | 119.0 | 116.0 | 120.0 |
| EKF RMS m | RAW | 0.2446 | 0.1438 | 0.2158 | 0.0217 | 0.5506 |
| EKF RMS m | YOLO-2x120 | 0.2446 | 0.1438 | 0.2158 | 0.0217 | 0.5506 |
| EKF RMS m | ORACLE-B | 0.2446 | 0.1438 | 0.2158 | 0.0217 | 0.5506 |
| EKF RMS m | NO-SUV | 0.2459 | 0.1432 | 0.2138 | 0.0270 | 0.5442 |

| drive fact | mean | min | max |
|---|---|---|---|
| SUV stop s | n/a | n/a | n/a |
| SUV in LiDAR range s | 31.036 | 30.585 | 31.604 |
| first in range s | 9.050 | 8.440 | 9.660 |
| last in range s | 40.081 | 39.200 | 40.980 |
| recording end s | 40.081 | 39.200 | 40.980 |
| wall clearance ego m | 0.723 | 0.697 | 0.742 |
| wall clearance SUV m | 7.273 | 7.081 | 7.563 |
| min gap ego-SUV m | 1.238 | 1.238 | 1.238 |
| scans processed with the SUV in range (RAW) | 92.7 | 91 | 94 |
| pass complete to first brake s | 2.52 | 2.30 | 2.62 |

### S2 (0.8, 0.8)

| metric | condition | mean | sd | median | min | max |
|---|---|---|---|---|---|---|
| SLAM RMS m | RAW | 0.1553 | 0.0217 | 0.1523 | 0.1237 | 0.2000 |
| SLAM RMS m | YOLO-2x120 | 0.1059 | 0.0207 | 0.1063 | 0.0702 | 0.1541 |
| SLAM RMS m | ORACLE-B | 0.0951 | 0.0248 | 0.0921 | 0.0401 | 0.1422 |
| SLAM RMS m | NO-SUV | 0.0971 | 0.0233 | 0.1015 | 0.0566 | 0.1407 |
| final m | RAW | 0.2199 | 0.0324 | 0.2153 | 0.1682 | 0.2835 |
| final m | YOLO-2x120 | 0.1572 | 0.0334 | 0.1560 | 0.1021 | 0.2275 |
| final m | ORACLE-B | 0.1450 | 0.0403 | 0.1431 | 0.0600 | 0.2132 |
| final m | NO-SUV | 0.1472 | 0.0392 | 0.1508 | 0.0843 | 0.2201 |
| max m | RAW | 0.2323 | 0.0317 | 0.2261 | 0.1824 | 0.2914 |
| max m | YOLO-2x120 | 0.1666 | 0.0314 | 0.1645 | 0.1089 | 0.2344 |
| max m | ORACLE-B | 0.1516 | 0.0383 | 0.1498 | 0.0730 | 0.2188 |
| max m | NO-SUV | 0.1530 | 0.0372 | 0.1584 | 0.0899 | 0.2212 |
| |final heading| deg | RAW | 0.729 | 0.511 | 0.584 | 0.008 | 1.410 |
| |final heading| deg | YOLO-2x120 | 0.698 | 0.548 | 0.380 | 0.078 | 1.499 |
| |final heading| deg | ORACLE-B | 0.729 | 0.589 | 0.480 | 0.008 | 1.565 |
| |final heading| deg | NO-SUV | 0.784 | 0.526 | 0.554 | 0.039 | 1.619 |
| max |heading| deg | RAW | 0.754 | 0.480 | 0.586 | 0.152 | 1.410 |
| max |heading| deg | YOLO-2x120 | 0.736 | 0.514 | 0.473 | 0.152 | 1.499 |
| max |heading| deg | ORACLE-B | 0.781 | 0.541 | 0.579 | 0.130 | 1.565 |
| max |heading| deg | NO-SUV | 0.801 | 0.508 | 0.557 | 0.172 | 1.619 |
| along-track final m | RAW | 0.1985 | 0.0237 | 0.2004 | 0.1445 | 0.2320 |
| along-track final m | YOLO-2x120 | 0.1222 | 0.0263 | 0.1183 | 0.0824 | 0.1774 |
| along-track final m | ORACLE-B | 0.1026 | 0.0316 | 0.1081 | 0.0425 | 0.1774 |
| along-track final m | NO-SUV | 0.1030 | 0.0249 | 0.1023 | 0.0558 | 0.1485 |
| along-track mean m | RAW | 0.1114 | 0.0166 | 0.1131 | 0.0756 | 0.1417 |
| along-track mean m | YOLO-2x120 | 0.0652 | 0.0176 | 0.0659 | 0.0339 | 0.1026 |
| along-track mean m | ORACLE-B | 0.0533 | 0.0199 | 0.0537 | 0.0147 | 0.0910 |
| along-track mean m | NO-SUV | 0.0546 | 0.0162 | 0.0567 | 0.0245 | 0.0894 |
| ghost-s (moving) | RAW | 87.1 | 4.4 | 86.2 | 81.0 | 95.0 |
| ghost-s (moving) | YOLO-2x120 | 5.1 | 3.2 | 3.5 | 2.0 | 13.0 |
| ghost-s (moving) | ORACLE-B | 0.5 | 1.2 | 0.0 | 0.0 | 5.0 |
| ghost-s (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| peak ghost cells (moving) | RAW | 31.1 | 2.0 | 30.5 | 28.0 | 36.0 |
| peak ghost cells (moving) | YOLO-2x120 | 1.8 | 1.1 | 1.0 | 1.0 | 4.0 |
| peak ghost cells (moving) | ORACLE-B | 0.2 | 0.5 | 0.0 | 0.0 | 2.0 |
| peak ghost cells (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| scans processed | RAW | 118.5 | 1.1 | 118.5 | 117.0 | 121.0 |
| scans processed | YOLO-2x120 | 118.5 | 1.1 | 118.5 | 117.0 | 121.0 |
| scans processed | ORACLE-B | 118.5 | 1.1 | 118.5 | 117.0 | 121.0 |
| scans processed | NO-SUV | 118.5 | 1.1 | 119.0 | 116.0 | 120.0 |
| EKF RMS m | RAW | 0.2438 | 0.1424 | 0.2233 | 0.0166 | 0.5445 |
| EKF RMS m | YOLO-2x120 | 0.2438 | 0.1424 | 0.2233 | 0.0166 | 0.5445 |
| EKF RMS m | ORACLE-B | 0.2438 | 0.1424 | 0.2233 | 0.0166 | 0.5445 |
| EKF RMS m | NO-SUV | 0.2459 | 0.1432 | 0.2138 | 0.0270 | 0.5442 |

| drive fact | mean | min | max |
|---|---|---|---|
| SUV stop s | 31.015 | 30.804 | 31.280 |
| SUV in LiDAR range s | 15.191 | 15.172 | 15.193 |
| first in range s | 8.104 | 7.880 | 8.420 |
| last in range s | 23.283 | 23.060 | 23.600 |
| recording end s | 40.119 | 39.660 | 40.960 |
| wall clearance ego m | 0.716 | 0.699 | 0.740 |
| wall clearance SUV m | 0.709 | 0.685 | 0.728 |
| min gap ego-SUV m | 1.238 | 1.238 | 1.238 |
| scans processed with the SUV in range (RAW) | 76.0 | 76 | 76 |
| pass complete to first brake s | 6.98 | 6.75 | 7.02 |

### S3 (0.3, 0.3)

| metric | condition | mean | sd | median | min | max |
|---|---|---|---|---|---|---|
| SLAM RMS m | RAW | 0.0991 | 0.0199 | 0.0999 | 0.0602 | 0.1277 |
| SLAM RMS m | YOLO-2x120 | 0.0485 | 0.0201 | 0.0490 | 0.0169 | 0.1028 |
| SLAM RMS m | ORACLE-B | 0.0459 | 0.0233 | 0.0432 | 0.0114 | 0.1215 |
| SLAM RMS m | NO-SUV | 0.0491 | 0.0212 | 0.0464 | 0.0168 | 0.0925 |
| final m | RAW | 0.1550 | 0.0309 | 0.1567 | 0.0921 | 0.1956 |
| final m | YOLO-2x120 | 0.0856 | 0.0380 | 0.0877 | 0.0210 | 0.1789 |
| final m | ORACLE-B | 0.0779 | 0.0455 | 0.0726 | 0.0038 | 0.2160 |
| final m | NO-SUV | 0.0838 | 0.0430 | 0.0758 | 0.0069 | 0.1717 |
| max m | RAW | 0.1671 | 0.0300 | 0.1728 | 0.1086 | 0.2079 |
| max m | YOLO-2x120 | 0.0927 | 0.0341 | 0.0960 | 0.0389 | 0.1844 |
| max m | ORACLE-B | 0.0875 | 0.0395 | 0.0823 | 0.0308 | 0.2160 |
| max m | NO-SUV | 0.0933 | 0.0352 | 0.0918 | 0.0534 | 0.1718 |
| |final heading| deg | RAW | 0.542 | 0.361 | 0.592 | 0.028 | 1.210 |
| |final heading| deg | YOLO-2x120 | 0.579 | 0.403 | 0.620 | 0.023 | 1.210 |
| |final heading| deg | ORACLE-B | 0.549 | 0.402 | 0.620 | 0.023 | 1.410 |
| |final heading| deg | NO-SUV | 0.567 | 0.448 | 0.614 | 0.006 | 1.336 |
| max |heading| deg | RAW | 0.627 | 0.275 | 0.601 | 0.154 | 1.210 |
| max |heading| deg | YOLO-2x120 | 0.670 | 0.312 | 0.648 | 0.243 | 1.210 |
| max |heading| deg | ORACLE-B | 0.644 | 0.315 | 0.644 | 0.243 | 1.410 |
| max |heading| deg | NO-SUV | 0.669 | 0.356 | 0.690 | 0.159 | 1.336 |
| along-track final m | RAW | 0.1334 | 0.0307 | 0.1368 | 0.0717 | 0.1763 |
| along-track final m | YOLO-2x120 | 0.0308 | 0.0325 | 0.0404 | -0.0425 | 0.0731 |
| along-track final m | ORACLE-B | 0.0098 | 0.0317 | 0.0193 | -0.0685 | 0.0630 |
| along-track final m | NO-SUV | 0.0147 | 0.0342 | 0.0131 | -0.0430 | 0.0737 |
| along-track mean m | RAW | 0.0659 | 0.0185 | 0.0693 | 0.0328 | 0.0993 |
| along-track mean m | YOLO-2x120 | 0.0081 | 0.0166 | 0.0127 | -0.0291 | 0.0306 |
| along-track mean m | ORACLE-B | -0.0046 | 0.0179 | 0.0013 | -0.0492 | 0.0266 |
| along-track mean m | NO-SUV | 0.0001 | 0.0205 | -0.0008 | -0.0443 | 0.0355 |
| ghost-s (moving) | RAW | 227.0 | 20.0 | 231.0 | 189.0 | 251.2 |
| ghost-s (moving) | YOLO-2x120 | 15.3 | 8.5 | 14.5 | 0.0 | 33.0 |
| ghost-s (moving) | ORACLE-B | 0.3 | 1.3 | 0.0 | 0.0 | 6.0 |
| ghost-s (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| peak ghost cells (moving) | RAW | 32.4 | 1.7 | 32.0 | 30.0 | 35.0 |
| peak ghost cells (moving) | YOLO-2x120 | 2.0 | 0.9 | 2.0 | 0.0 | 4.0 |
| peak ghost cells (moving) | ORACLE-B | 0.1 | 0.2 | 0.0 | 0.0 | 1.0 |
| peak ghost cells (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| scans processed | RAW | 115.4 | 13.5 | 112.0 | 101.0 | 144.0 |
| scans processed | YOLO-2x120 | 115.4 | 13.5 | 112.0 | 101.0 | 144.0 |
| scans processed | ORACLE-B | 115.4 | 13.5 | 112.0 | 101.0 | 144.0 |
| scans processed | NO-SUV | 114.5 | 13.8 | 111.5 | 100.0 | 144.0 |
| EKF RMS m | RAW | 0.3007 | 0.1554 | 0.2781 | 0.0382 | 0.5985 |
| EKF RMS m | YOLO-2x120 | 0.3007 | 0.1554 | 0.2781 | 0.0382 | 0.5985 |
| EKF RMS m | ORACLE-B | 0.3007 | 0.1554 | 0.2781 | 0.0382 | 0.5985 |
| EKF RMS m | NO-SUV | 0.2972 | 0.1580 | 0.2610 | 0.0423 | 0.5896 |

| drive fact | mean | min | max |
|---|---|---|---|
| SUV stop s | 63.276 | 63.138 | 64.124 |
| SUV in LiDAR range s | 40.448 | 40.429 | 40.449 |
| first in range s | 11.447 | 11.240 | 11.920 |
| last in range s | 51.886 | 51.680 | 52.360 |
| recording end s | 72.669 | 71.900 | 73.840 |
| wall clearance ego m | 0.738 | 0.730 | 0.747 |
| wall clearance SUV m | 0.735 | 0.725 | 0.745 |
| min gap ego-SUV m | 1.238 | 1.238 | 1.238 |
| scans processed with the SUV in range (RAW) | 78.0 | 67 | 98 |
| pass complete to first brake s | 27.76 | 27.40 | 27.86 |

### S4 (0.3, 0.8)

| metric | condition | mean | sd | median | min | max |
|---|---|---|---|---|---|---|
| SLAM RMS m | RAW | 0.0559 | 0.0163 | 0.0611 | 0.0283 | 0.0824 |
| SLAM RMS m | YOLO-2x120 | 0.0485 | 0.0146 | 0.0452 | 0.0183 | 0.0826 |
| SLAM RMS m | ORACLE-B | 0.0480 | 0.0150 | 0.0460 | 0.0259 | 0.0785 |
| SLAM RMS m | NO-SUV | 0.0491 | 0.0212 | 0.0464 | 0.0168 | 0.0925 |
| final m | RAW | 0.0923 | 0.0340 | 0.0892 | 0.0353 | 0.1518 |
| final m | YOLO-2x120 | 0.0837 | 0.0306 | 0.0765 | 0.0215 | 0.1574 |
| final m | ORACLE-B | 0.0824 | 0.0328 | 0.0769 | 0.0307 | 0.1510 |
| final m | NO-SUV | 0.0838 | 0.0430 | 0.0758 | 0.0069 | 0.1717 |
| max m | RAW | 0.1013 | 0.0295 | 0.1043 | 0.0534 | 0.1523 |
| max m | YOLO-2x120 | 0.0899 | 0.0280 | 0.0797 | 0.0447 | 0.1579 |
| max m | ORACLE-B | 0.0891 | 0.0281 | 0.0823 | 0.0546 | 0.1510 |
| max m | NO-SUV | 0.0933 | 0.0352 | 0.0918 | 0.0534 | 0.1718 |
| |final heading| deg | RAW | 0.499 | 0.401 | 0.420 | 0.017 | 1.252 |
| |final heading| deg | YOLO-2x120 | 0.539 | 0.422 | 0.435 | 0.036 | 1.320 |
| |final heading| deg | ORACLE-B | 0.559 | 0.434 | 0.438 | 0.036 | 1.320 |
| |final heading| deg | NO-SUV | 0.567 | 0.448 | 0.614 | 0.006 | 1.336 |
| max |heading| deg | RAW | 0.595 | 0.324 | 0.544 | 0.203 | 1.253 |
| max |heading| deg | YOLO-2x120 | 0.621 | 0.351 | 0.548 | 0.203 | 1.320 |
| max |heading| deg | ORACLE-B | 0.639 | 0.365 | 0.560 | 0.203 | 1.320 |
| max |heading| deg | NO-SUV | 0.669 | 0.356 | 0.690 | 0.159 | 1.336 |
| along-track final m | RAW | 0.0530 | 0.0332 | 0.0462 | 0.0067 | 0.1136 |
| along-track final m | YOLO-2x120 | 0.0239 | 0.0382 | 0.0234 | -0.0427 | 0.0860 |
| along-track final m | ORACLE-B | 0.0168 | 0.0368 | 0.0166 | -0.0627 | 0.0738 |
| along-track final m | NO-SUV | 0.0147 | 0.0342 | 0.0131 | -0.0430 | 0.0737 |
| along-track mean m | RAW | 0.0246 | 0.0200 | 0.0230 | -0.0095 | 0.0630 |
| along-track mean m | YOLO-2x120 | 0.0068 | 0.0227 | 0.0083 | -0.0303 | 0.0509 |
| along-track mean m | ORACLE-B | 0.0003 | 0.0219 | -0.0016 | -0.0456 | 0.0415 |
| along-track mean m | NO-SUV | 0.0001 | 0.0205 | -0.0008 | -0.0443 | 0.0355 |
| ghost-s (moving) | RAW | 111.2 | 13.4 | 110.6 | 92.0 | 136.0 |
| ghost-s (moving) | YOLO-2x120 | 8.5 | 8.1 | 8.0 | 0.0 | 23.0 |
| ghost-s (moving) | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| ghost-s (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| peak ghost cells (moving) | RAW | 16.9 | 2.3 | 16.0 | 13.0 | 23.0 |
| peak ghost cells (moving) | YOLO-2x120 | 1.1 | 1.1 | 1.0 | 0.0 | 3.0 |
| peak ghost cells (moving) | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| peak ghost cells (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | RAW | 0.3 | 1.6 | 0.0 | 0.0 | 7.0 |
| parked cell-s | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | RAW | 0.3 | 1.6 | 0.0 | 0.0 | 7.0 |
| parked cell-s at the car | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | RAW | 0.1 | 0.2 | 0.0 | 0.0 | 1.0 |
| parked peak cells | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| scans processed | RAW | 115.1 | 13.4 | 113.0 | 100.0 | 144.0 |
| scans processed | YOLO-2x120 | 115.1 | 13.4 | 113.0 | 100.0 | 144.0 |
| scans processed | ORACLE-B | 115.1 | 13.4 | 113.0 | 100.0 | 144.0 |
| scans processed | NO-SUV | 114.5 | 13.8 | 111.5 | 100.0 | 144.0 |
| EKF RMS m | RAW | 0.3004 | 0.1594 | 0.2795 | 0.0237 | 0.5877 |
| EKF RMS m | YOLO-2x120 | 0.3004 | 0.1594 | 0.2795 | 0.0237 | 0.5877 |
| EKF RMS m | ORACLE-B | 0.3004 | 0.1594 | 0.2795 | 0.0237 | 0.5877 |
| EKF RMS m | NO-SUV | 0.2972 | 0.1580 | 0.2610 | 0.0423 | 0.5896 |

| drive fact | mean | min | max |
|---|---|---|---|
| SUV stop s | 30.966 | 30.396 | 31.246 |
| SUV in LiDAR range s | 32.827 | 32.611 | 32.971 |
| first in range s | 8.952 | 8.400 | 9.140 |
| last in range s | 41.768 | 41.240 | 42.000 |
| recording end s | 72.456 | 71.520 | 72.900 |
| wall clearance ego m | 0.738 | 0.730 | 0.745 |
| wall clearance SUV m | 0.708 | 0.680 | 0.736 |
| min gap ego-SUV m | 1.238 | 1.238 | 1.238 |
| scans processed with the SUV in range (RAW) | 63.0 | 54 | 79 |
| pass complete to first brake s | 2.54 | 2.47 | 2.59 |

### REF (0.5, 0.5): A5 drives (seeds 2 and 7 re-recorded 2026-11-05), scored with this report's metrics

| metric | condition | mean | sd | median | min | max |
|---|---|---|---|---|---|---|
| SLAM RMS m | RAW | 0.1061 | 0.0223 | 0.0988 | 0.0721 | 0.1597 |
| SLAM RMS m | YOLO-2x120 | 0.0704 | 0.0511 | 0.0560 | 0.0224 | 0.2058 |
| SLAM RMS m | ORACLE-B | 0.0708 | 0.0602 | 0.0437 | 0.0222 | 0.2225 |
| SLAM RMS m | NO-SUV | 0.0716 | 0.0554 | 0.0555 | 0.0191 | 0.2040 |
| final m | RAW | 0.1636 | 0.0469 | 0.1411 | 0.1189 | 0.2787 |
| final m | YOLO-2x120 | 0.1135 | 0.0861 | 0.0867 | 0.0404 | 0.3466 |
| final m | ORACLE-B | 0.1121 | 0.0993 | 0.0733 | 0.0292 | 0.3671 |
| final m | NO-SUV | 0.1143 | 0.0962 | 0.0800 | 0.0110 | 0.3425 |
| max m | RAW | 0.1757 | 0.0408 | 0.1604 | 0.1201 | 0.2788 |
| max m | YOLO-2x120 | 0.1215 | 0.0829 | 0.0957 | 0.0426 | 0.3484 |
| max m | ORACLE-B | 0.1220 | 0.0940 | 0.0785 | 0.0494 | 0.3686 |
| max m | NO-SUV | 0.1249 | 0.0908 | 0.0921 | 0.0429 | 0.3435 |
| |final heading| deg | RAW | 0.725 | 0.632 | 0.455 | 0.009 | 2.084 |
| |final heading| deg | YOLO-2x120 | 0.770 | 0.692 | 0.455 | 0.058 | 2.452 |
| |final heading| deg | ORACLE-B | 0.771 | 0.695 | 0.455 | 0.058 | 2.452 |
| |final heading| deg | NO-SUV | 0.750 | 0.742 | 0.512 | 0.026 | 2.453 |
| max |heading| deg | RAW | 0.767 | 0.597 | 0.488 | 0.122 | 2.084 |
| max |heading| deg | YOLO-2x120 | 0.816 | 0.654 | 0.493 | 0.159 | 2.455 |
| max |heading| deg | ORACLE-B | 0.826 | 0.652 | 0.541 | 0.128 | 2.455 |
| max |heading| deg | NO-SUV | 0.846 | 0.673 | 0.596 | 0.211 | 2.456 |
| along-track final m | RAW | 0.1176 | 0.0446 | 0.1231 | 0.0269 | 0.1984 |
| along-track final m | YOLO-2x120 | 0.0031 | 0.0754 | 0.0270 | -0.1894 | 0.0909 |
| along-track final m | ORACLE-B | -0.0255 | 0.0783 | -0.0051 | -0.2145 | 0.0558 |
| along-track final m | NO-SUV | -0.0079 | 0.0624 | 0.0099 | -0.1540 | 0.0673 |
| along-track mean m | RAW | 0.0580 | 0.0272 | 0.0668 | -0.0011 | 0.1031 |
| along-track mean m | YOLO-2x120 | -0.0089 | 0.0436 | 0.0061 | -0.1105 | 0.0407 |
| along-track mean m | ORACLE-B | -0.0251 | 0.0458 | -0.0123 | -0.1305 | 0.0265 |
| along-track mean m | NO-SUV | -0.0152 | 0.0378 | -0.0062 | -0.1003 | 0.0317 |
| ghost-s (moving) | RAW | 136.1 | 11.7 | 133.7 | 120.0 | 162.1 |
| ghost-s (moving) | YOLO-2x120 | 15.4 | 9.9 | 16.0 | 2.0 | 39.0 |
| ghost-s (moving) | ORACLE-B | 0.6 | 2.0 | 0.0 | 0.0 | 8.0 |
| ghost-s (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| peak ghost cells (moving) | RAW | 30.7 | 1.9 | 30.5 | 27.0 | 34.0 |
| peak ghost cells (moving) | YOLO-2x120 | 3.2 | 1.7 | 3.5 | 1.0 | 6.0 |
| peak ghost cells (moving) | ORACLE-B | 0.1 | 0.5 | 0.0 | 0.0 | 2.0 |
| peak ghost cells (moving) | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s at the car | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked cell-s elsewhere | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| parked peak cells | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | RAW | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | YOLO-2x120 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | ORACLE-B | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| lane cells in the final map | NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| scans processed | RAW | 122.0 | 28.5 | 109.5 | 94.0 | 172.0 |
| scans processed | YOLO-2x120 | 122.0 | 28.5 | 109.5 | 94.0 | 172.0 |
| scans processed | ORACLE-B | 122.0 | 28.5 | 109.5 | 94.0 | 172.0 |
| scans processed | NO-SUV | 121.8 | 28.8 | 110.5 | 94.0 | 172.0 |
| EKF RMS m | RAW | 0.2599 | 0.1456 | 0.2485 | 0.0174 | 0.5598 |
| EKF RMS m | YOLO-2x120 | 0.2599 | 0.1456 | 0.2485 | 0.0174 | 0.5598 |
| EKF RMS m | ORACLE-B | 0.2599 | 0.1456 | 0.2485 | 0.0174 | 0.5598 |
| EKF RMS m | NO-SUV | 0.2606 | 0.1458 | 0.2479 | 0.0175 | 0.5601 |

| drive fact | mean | min | max |
|---|---|---|---|
| SUV stop s | 41.516 | 40.868 | 42.228 |
| SUV in LiDAR range s | 24.264 | 24.250 | 24.271 |
| first in range s | 8.777 | 8.140 | 9.480 |
| last in range s | 33.031 | 32.400 | 33.740 |
| recording end s | 50.600 | 50.020 | 51.120 |
| wall clearance ego m | 0.730 | 0.713 | 0.744 |
| wall clearance SUV m | 0.724 | 0.708 | 0.736 |
| min gap ego-SUV m | 1.238 | 1.238 | 1.238 |
| scans processed with the SUV in range (RAW) | 82.5 | 60 | 121 |
| pass complete to first brake s | 15.03 | 14.67 | 15.12 |

## 5. Paired statistics

n = 20 seeds. "A vs B" = differences A - B; lower = A has less error. Minimum achievable exact Wilcoxon p at 20 nonzero pairs: 1.91e-06. No correction for multiple comparisons (16 main tests below).

### SLAM RMS, all scenarios

| setting | comparison | A lower | A higher | equal | mean diff m | 95 % CI | t p | Wilcoxon p | min p |
|---|---|---|---|---|---|---|---|---|---|
| S1 | RAW vs NO-SUV | 1 | 19 | 0 | +0.0486 | [+0.0374, +0.0598] | 2.45e-08 | 3.81e-06 | 1.91e-06 |
| S1 | YOLO-2x120 vs RAW | 19 | 1 | 0 | -0.0464 | [-0.0569, -0.0359] | 1.94e-08 | 3.81e-06 | 1.91e-06 |
| S1 | YOLO-2x120 vs ORACLE-B | 1 | 19 | 0 | +0.0067 | [+0.0038, +0.0097] | 1.39e-04 | 9.54e-06 | 1.91e-06 |
| S1 | ORACLE-B vs NO-SUV | 12 | 8 | 0 | -0.0046 | [-0.0150, +0.0059] | 0.3701 | 0.3300 | 1.91e-06 |
| S2 | RAW vs NO-SUV | 0 | 20 | 0 | +0.0583 | [+0.0495, +0.0671] | 2.17e-11 | 1.91e-06 | 1.91e-06 |
| S2 | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0494 | [-0.0552, -0.0435] | 3.00e-13 | 1.91e-06 | 1.91e-06 |
| S2 | YOLO-2x120 vs ORACLE-B | 1 | 19 | 0 | +0.0109 | [+0.0063, +0.0154] | 8.33e-05 | 3.62e-05 | 1.91e-06 |
| S2 | ORACLE-B vs NO-SUV | 11 | 9 | 0 | -0.0020 | [-0.0115, +0.0076] | 0.6723 | 0.6477 | 1.91e-06 |
| S3 | RAW vs NO-SUV | 0 | 20 | 0 | +0.0500 | [+0.0388, +0.0612] | 1.55e-08 | 1.91e-06 | 1.91e-06 |
| S3 | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0506 | [-0.0606, -0.0405] | 2.42e-09 | 1.91e-06 | 1.91e-06 |
| S3 | YOLO-2x120 vs ORACLE-B | 6 | 14 | 0 | +0.0026 | [-0.0016, +0.0069] | 0.2104 | 0.1769 | 1.91e-06 |
| S3 | ORACLE-B vs NO-SUV | 11 | 9 | 0 | -0.0032 | [-0.0140, +0.0076] | 0.5442 | 0.3884 | 1.91e-06 |
| S4 | RAW vs NO-SUV | 7 | 13 | 0 | +0.0068 | [-0.0043, +0.0180] | 0.2155 | 0.2305 | 1.91e-06 |
| S4 | YOLO-2x120 vs RAW | 11 | 9 | 0 | -0.0074 | [-0.0144, -0.0004] | 0.0391 | 0.0973 | 1.91e-06 |
| S4 | YOLO-2x120 vs ORACLE-B | 7 | 11 | 2 | +0.0005 | [-0.0034, +0.0045] | 0.7745 | 0.6705 | 7.63e-06 |
| S4 | ORACLE-B vs NO-SUV | 9 | 11 | 0 | -0.0011 | [-0.0133, +0.0111] | 0.8544 | 0.9563 | 1.91e-06 |
| REF | RAW vs NO-SUV | 4 | 16 | 0 | +0.0345 | [+0.0130, +0.0560] | 0.0033 | 0.0094 | 1.91e-06 |
| REF | YOLO-2x120 vs RAW | 17 | 3 | 0 | -0.0357 | [-0.0528, -0.0185] | 3.39e-04 | 0.0020 | 1.91e-06 |
| REF | YOLO-2x120 vs ORACLE-B | 8 | 12 | 0 | -0.0004 | [-0.0072, +0.0064] | 0.9078 | 0.8695 | 1.91e-06 |
| REF | ORACLE-B vs NO-SUV | 11 | 9 | 0 | -0.0008 | [-0.0097, +0.0082] | 0.8599 | 0.7285 | 1.91e-06 |

### Share of ORACLE-B's recovery kept by YOLO-2x120 (SLAM RMS)

| setting | RAW - ORACLE-B m | share kept | 95 % range | resamples dropped |
|---|---|---|---|---|
| S1 | +0.0531 | 0.873 | [0.824, 0.916] | 0 |
| S2 | +0.0602 | 0.820 | [0.761, 0.882] | 0 |
| S3 | +0.0532 | 0.950 | [0.893, 1.031] | 0 |
| S4 | +0.0079 | 0.931 | [0.467, 2.224] | 140 |
| REF | +0.0353 | 1.011 | [0.886, 1.429] | 13 |

Share = (RAW - YOLO-2x120) / (RAW - ORACLE-B) of the means. A resample is dropped when its RAW - ORACLE-B is <= 0. Where that denominator is close to zero (S4: +0.0079 m, not separable from 0) the share is unstable and its range is not informative.

### Per-seed differences, SLAM RMS (m)

**S1 (0.8, 0.3)**

| seed | RAW - NO-SUV | YOLO-2x120 - RAW | YOLO-2x120 - ORACLE-B | ORACLE-B - NO-SUV |
|---|---|---|---|---|
| 1 | +0.0610 | -0.0629 | +0.0003 | -0.0022 |
| 2 | +0.0226 | -0.0487 | +0.0073 | -0.0334 |
| 3 | +0.0640 | -0.0347 | +0.0081 | +0.0212 |
| 4 | +0.0634 | -0.0920 | +0.0060 | -0.0346 |
| 5 | +0.0704 | -0.0520 | +0.0068 | +0.0116 |
| 6 | +0.0133 | -0.0310 | +0.0119 | -0.0295 |
| 7 | +0.0148 | -0.0351 | +0.0044 | -0.0247 |
| 8 | +0.0629 | -0.0429 | +0.0019 | +0.0182 |
| 9 | +0.0302 | +0.0026 | +0.0063 | +0.0265 |
| 10 | +0.0435 | -0.0322 | +0.0037 | +0.0075 |
| 11 | +0.0471 | -0.0582 | -0.0011 | -0.0099 |
| 12 | +0.0406 | -0.0279 | +0.0052 | +0.0075 |
| 13 | +0.0259 | -0.0322 | +0.0067 | -0.0130 |
| 14 | +0.0930 | -0.0694 | +0.0274 | -0.0037 |
| 15 | +0.0602 | -0.0731 | +0.0153 | -0.0282 |
| 16 | +0.0630 | -0.0690 | +0.0022 | -0.0081 |
| 17 | +0.0630 | -0.0398 | +0.0023 | +0.0209 |
| 18 | +0.0603 | -0.0751 | +0.0099 | -0.0248 |
| 19 | +0.0720 | -0.0345 | +0.0010 | +0.0365 |
| 20 | -0.0001 | -0.0201 | +0.0093 | -0.0294 |

**S2 (0.8, 0.8)**

| seed | RAW - NO-SUV | YOLO-2x120 - RAW | YOLO-2x120 - ORACLE-B | ORACLE-B - NO-SUV |
|---|---|---|---|---|
| 1 | +0.0519 | -0.0371 | +0.0001 | +0.0146 |
| 2 | +0.0496 | -0.0581 | +0.0066 | -0.0151 |
| 3 | +0.0439 | -0.0401 | +0.0240 | -0.0202 |
| 4 | +0.0794 | -0.0483 | +0.0129 | +0.0182 |
| 5 | +0.0712 | -0.0594 | +0.0155 | -0.0036 |
| 6 | +0.0470 | -0.0404 | +0.0235 | -0.0169 |
| 7 | +0.0464 | -0.0619 | +0.0020 | -0.0175 |
| 8 | +0.0778 | -0.0642 | +0.0155 | -0.0019 |
| 9 | +0.0819 | -0.0607 | -0.0057 | +0.0269 |
| 10 | +0.0607 | -0.0352 | +0.0001 | +0.0255 |
| 11 | +0.0416 | -0.0425 | +0.0183 | -0.0192 |
| 12 | +0.0229 | -0.0318 | +0.0102 | -0.0192 |
| 13 | +0.0758 | -0.0458 | +0.0119 | +0.0180 |
| 14 | +0.0709 | -0.0429 | +0.0179 | +0.0100 |
| 15 | +0.0428 | -0.0508 | +0.0328 | -0.0408 |
| 16 | +0.0735 | -0.0456 | +0.0113 | +0.0166 |
| 17 | +0.0686 | -0.0492 | +0.0027 | +0.0168 |
| 18 | +0.0857 | -0.0708 | +0.0033 | +0.0117 |
| 19 | +0.0241 | -0.0306 | +0.0008 | -0.0073 |
| 20 | +0.0499 | -0.0725 | +0.0134 | -0.0360 |

**S3 (0.3, 0.3)**

| seed | RAW - NO-SUV | YOLO-2x120 - RAW | YOLO-2x120 - ORACLE-B | ORACLE-B - NO-SUV |
|---|---|---|---|---|
| 1 | +0.0633 | -0.0868 | +0.0165 | -0.0399 |
| 2 | +0.0880 | -0.0688 | +0.0159 | +0.0033 |
| 3 | +0.0747 | -0.0464 | +0.0016 | +0.0267 |
| 4 | +0.0459 | -0.0379 | +0.0046 | +0.0034 |
| 5 | +0.1027 | -0.0957 | +0.0028 | +0.0042 |
| 6 | +0.0558 | -0.0547 | +0.0055 | -0.0045 |
| 7 | +0.0649 | -0.0614 | +0.0128 | -0.0093 |
| 8 | +0.0406 | -0.0355 | -0.0128 | +0.0179 |
| 9 | +0.0568 | -0.0528 | +0.0008 | +0.0032 |
| 10 | +0.0129 | -0.0382 | -0.0074 | -0.0180 |
| 11 | +0.0229 | -0.0563 | +0.0079 | -0.0412 |
| 12 | +0.0384 | -0.0242 | +0.0062 | +0.0081 |
| 13 | +0.0395 | -0.0304 | +0.0119 | -0.0028 |
| 14 | +0.0435 | -0.0453 | +0.0055 | -0.0074 |
| 15 | +0.0434 | -0.0326 | -0.0032 | +0.0140 |
| 16 | +0.0353 | -0.0614 | -0.0058 | -0.0202 |
| 17 | +0.0490 | -0.0634 | +0.0096 | -0.0240 |
| 18 | +0.0685 | -0.0784 | -0.0018 | -0.0082 |
| 19 | +0.0004 | -0.0267 | +0.0012 | -0.0274 |
| 20 | +0.0537 | -0.0141 | -0.0186 | +0.0583 |

**S4 (0.3, 0.8)**

| seed | RAW - NO-SUV | YOLO-2x120 - RAW | YOLO-2x120 - ORACLE-B | ORACLE-B - NO-SUV |
|---|---|---|---|---|
| 1 | +0.0072 | -0.0272 | +0.0000 | -0.0201 |
| 2 | +0.0322 | -0.0213 | +0.0101 | +0.0008 |
| 3 | +0.0479 | -0.0152 | +0.0087 | +0.0239 |
| 4 | +0.0278 | -0.0250 | +0.0000 | +0.0028 |
| 5 | +0.0032 | +0.0175 | -0.0037 | +0.0244 |
| 6 | -0.0032 | +0.0104 | +0.0212 | -0.0140 |
| 7 | -0.0214 | +0.0002 | +0.0013 | -0.0225 |
| 8 | +0.0068 | +0.0024 | -0.0069 | +0.0160 |
| 9 | +0.0014 | +0.0000 | -0.0123 | +0.0137 |
| 10 | -0.0270 | +0.0062 | +0.0019 | -0.0226 |
| 11 | -0.0183 | -0.0461 | -0.0076 | -0.0569 |
| 12 | +0.0453 | +0.0002 | +0.0041 | +0.0414 |
| 13 | +0.0282 | -0.0071 | +0.0022 | +0.0190 |
| 14 | -0.0208 | -0.0016 | +0.0020 | -0.0244 |
| 15 | +0.0173 | +0.0020 | -0.0184 | +0.0378 |
| 16 | -0.0100 | +0.0005 | -0.0005 | -0.0089 |
| 17 | +0.0046 | -0.0047 | +0.0047 | -0.0047 |
| 18 | +0.0380 | -0.0208 | +0.0025 | +0.0147 |
| 19 | -0.0293 | -0.0093 | +0.0061 | -0.0446 |
| 20 | +0.0071 | -0.0088 | -0.0044 | +0.0027 |

### Other metrics

| setting | metric | comparison | A lower | A higher | equal | mean diff | 95 % CI | t p | Wilcoxon p |
|---|---|---|---|---|---|---|---|---|---|
| S1 | final m | RAW vs NO-SUV | 1 | 19 | 0 | +0.0747 | [+0.0562, +0.0932] | 7.46e-08 | 3.81e-06 |
| S1 | final m | YOLO-2x120 vs RAW | 19 | 1 | 0 | -0.0708 | [-0.0892, -0.0524] | 1.56e-07 | 3.81e-06 |
| S1 | final m | YOLO-2x120 vs ORACLE-B | 2 | 16 | 2 | +0.0105 | [+0.0051, +0.0160] | 6.78e-04 | 5.34e-05 |
| S1 | final m | ORACLE-B vs NO-SUV | 12 | 8 | 0 | -0.0066 | [-0.0232, +0.0100] | 0.4153 | 0.4304 |
| S1 | max m | RAW vs NO-SUV | 1 | 19 | 0 | +0.0779 | [+0.0609, +0.0949] | 1.03e-08 | 3.81e-06 |
| S1 | max m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0712 | [-0.0868, -0.0556] | 1.08e-08 | 1.91e-06 |
| S1 | max m | YOLO-2x120 vs ORACLE-B | 3 | 17 | 0 | +0.0104 | [+0.0053, +0.0155] | 4.42e-04 | 2.10e-04 |
| S1 | max m | ORACLE-B vs NO-SUV | 11 | 9 | 0 | -0.0037 | [-0.0193, +0.0119] | 0.6239 | 0.5706 |
| S1 | |final heading| deg | RAW vs NO-SUV | 14 | 6 | 0 | -0.082 | [-0.171, +0.006] | 0.0654 | 0.0532 |
| S1 | |final heading| deg | YOLO-2x120 vs RAW | 2 | 8 | 10 | +0.090 | [+0.007, +0.173] | 0.0351 | 0.0273 |
| S1 | |final heading| deg | YOLO-2x120 vs ORACLE-B | 2 | 5 | 13 | +0.027 | [-0.024, +0.079] | 0.2771 | 0.2969 |
| S1 | |final heading| deg | ORACLE-B vs NO-SUV | 11 | 9 | 0 | -0.020 | [-0.127, +0.087] | 0.7020 | 0.4304 |
| S1 | along-track final m | RAW vs NO-SUV | 0 | 20 | 0 | +0.0951 | [+0.0813, +0.1089] | 1.08e-11 | 1.91e-06 |
| S1 | along-track final m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0880 | [-0.1015, -0.0745] | 2.83e-11 | 1.91e-06 |
| S1 | along-track final m | YOLO-2x120 vs ORACLE-B | 2 | 15 | 3 | +0.0128 | [+0.0070, +0.0186] | 1.86e-04 | 7.63e-05 |
| S1 | along-track final m | ORACLE-B vs NO-SUV | 12 | 8 | 0 | -0.0057 | [-0.0205, +0.0091] | 0.4270 | 0.4524 |
| S1 | ghost-s (moving) | RAW vs NO-SUV | 0 | 20 | 0 | +240.2 | [+226.5, +254.0] | 4.52e-19 | 1.91e-06 |
| S1 | ghost-s (moving) | YOLO-2x120 vs RAW | 20 | 0 | 0 | -159.6 | [-175.4, -143.8] | 1.17e-14 | 1.91e-06 |
| S1 | ghost-s (moving) | YOLO-2x120 vs ORACLE-B | 0 | 20 | 0 | +80.2 | [+67.6, +92.9] | 4.41e-11 | 1.91e-06 |
| S1 | ghost-s (moving) | ORACLE-B vs NO-SUV | 0 | 2 | 18 | +0.4 | [-0.2, +1.0] | 0.1762 | 0.5000 |
| S2 | final m | RAW vs NO-SUV | 0 | 20 | 0 | +0.0728 | [+0.0599, +0.0856] | 3.14e-10 | 1.91e-06 |
| S2 | final m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0627 | [-0.0715, -0.0539] | 5.89e-12 | 1.91e-06 |
| S2 | final m | YOLO-2x120 vs ORACLE-B | 4 | 14 | 2 | +0.0123 | [+0.0050, +0.0196] | 0.0023 | 0.0034 |
| S2 | final m | ORACLE-B vs NO-SUV | 11 | 9 | 0 | -0.0022 | [-0.0170, +0.0127] | 0.7638 | 0.8408 |
| S2 | max m | RAW vs NO-SUV | 0 | 20 | 0 | +0.0793 | [+0.0659, +0.0927] | 1.49e-10 | 1.91e-06 |
| S2 | max m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0657 | [-0.0746, -0.0568] | 3.39e-12 | 1.91e-06 |
| S2 | max m | YOLO-2x120 vs ORACLE-B | 2 | 16 | 2 | +0.0150 | [+0.0076, +0.0224] | 4.23e-04 | 2.52e-04 |
| S2 | max m | ORACLE-B vs NO-SUV | 10 | 10 | 0 | -0.0014 | [-0.0149, +0.0121] | 0.8311 | 0.9563 |
| S2 | |final heading| deg | RAW vs NO-SUV | 13 | 7 | 0 | -0.055 | [-0.162, +0.051] | 0.2887 | 0.2611 |
| S2 | |final heading| deg | YOLO-2x120 vs RAW | 5 | 4 | 11 | -0.031 | [-0.112, +0.051] | 0.4386 | 0.3594 |
| S2 | |final heading| deg | YOLO-2x120 vs ORACLE-B | 4 | 2 | 14 | -0.031 | [-0.093, +0.031] | 0.3130 | 0.2188 |
| S2 | |final heading| deg | ORACLE-B vs NO-SUV | 12 | 8 | 0 | -0.055 | [-0.153, +0.043] | 0.2509 | 0.2455 |
| S2 | along-track final m | RAW vs NO-SUV | 0 | 20 | 0 | +0.0955 | [+0.0799, +0.1110] | 8.00e-11 | 1.91e-06 |
| S2 | along-track final m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0763 | [-0.0866, -0.0660] | 2.98e-12 | 1.91e-06 |
| S2 | along-track final m | YOLO-2x120 vs ORACLE-B | 1 | 16 | 3 | +0.0195 | [+0.0123, +0.0267] | 1.74e-05 | 3.05e-05 |
| S2 | along-track final m | ORACLE-B vs NO-SUV | 9 | 11 | 0 | -0.0004 | [-0.0154, +0.0147] | 0.9612 | 0.8695 |
| S2 | ghost-s (moving) | RAW vs NO-SUV | 0 | 20 | 0 | +87.1 | [+85.1, +89.2] | 2.11e-26 | 1.91e-06 |
| S2 | ghost-s (moving) | YOLO-2x120 vs RAW | 20 | 0 | 0 | -82.0 | [-84.9, -79.2] | 4.06e-23 | 1.91e-06 |
| S2 | ghost-s (moving) | YOLO-2x120 vs ORACLE-B | 1 | 19 | 0 | +4.6 | [+2.9, +6.4] | 2.25e-05 | 1.05e-04 |
| S2 | ghost-s (moving) | ORACLE-B vs NO-SUV | 0 | 3 | 17 | +0.5 | [-0.1, +1.0] | 0.1197 | 0.2500 |
| S3 | final m | RAW vs NO-SUV | 1 | 19 | 0 | +0.0713 | [+0.0527, +0.0898] | 1.55e-07 | 5.72e-06 |
| S3 | final m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0694 | [-0.0844, -0.0545] | 7.95e-09 | 1.91e-06 |
| S3 | final m | YOLO-2x120 vs ORACLE-B | 6 | 14 | 0 | +0.0077 | [-0.0006, +0.0159] | 0.0657 | 0.0583 |
| S3 | final m | ORACLE-B vs NO-SUV | 10 | 10 | 0 | -0.0059 | [-0.0246, +0.0129] | 0.5212 | 0.4524 |
| S3 | max m | RAW vs NO-SUV | 1 | 19 | 0 | +0.0738 | [+0.0560, +0.0917] | 5.27e-08 | 3.81e-06 |
| S3 | max m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.0745 | [-0.0893, -0.0597] | 2.30e-09 | 1.91e-06 |
| S3 | max m | YOLO-2x120 vs ORACLE-B | 7 | 12 | 1 | +0.0052 | [-0.0032, +0.0135] | 0.2116 | 0.1447 |
| S3 | max m | ORACLE-B vs NO-SUV | 12 | 8 | 0 | -0.0058 | [-0.0244, +0.0129] | 0.5239 | 0.4304 |
| S3 | |final heading| deg | RAW vs NO-SUV | 8 | 12 | 0 | -0.025 | [-0.158, +0.108] | 0.6990 | 0.9563 |
| S3 | |final heading| deg | YOLO-2x120 vs RAW | 5 | 7 | 8 | +0.037 | [-0.028, +0.102] | 0.2449 | 0.1763 |
| S3 | |final heading| deg | YOLO-2x120 vs ORACLE-B | 1 | 4 | 15 | +0.030 | [-0.016, +0.076] | 0.1864 | 0.3125 |
| S3 | |final heading| deg | ORACLE-B vs NO-SUV | 11 | 9 | 0 | -0.018 | [-0.113, +0.077] | 0.6965 | 0.5958 |
| S3 | along-track final m | RAW vs NO-SUV | 0 | 20 | 0 | +0.1187 | [+0.1002, +0.1372] | 3.72e-11 | 1.91e-06 |
| S3 | along-track final m | YOLO-2x120 vs RAW | 20 | 0 | 0 | -0.1025 | [-0.1126, -0.0925] | 1.02e-14 | 1.91e-06 |
| S3 | along-track final m | YOLO-2x120 vs ORACLE-B | 2 | 18 | 0 | +0.0210 | [+0.0136, +0.0284] | 1.07e-05 | 2.67e-05 |
| S3 | along-track final m | ORACLE-B vs NO-SUV | 12 | 8 | 0 | -0.0048 | [-0.0220, +0.0123] | 0.5610 | 0.6215 |
| S3 | ghost-s (moving) | RAW vs NO-SUV | 0 | 20 | 0 | +227.0 | [+217.6, +236.4] | 9.32e-22 | 1.91e-06 |
| S3 | ghost-s (moving) | YOLO-2x120 vs RAW | 20 | 0 | 0 | -211.8 | [-222.0, -201.5] | 1.97e-20 | 1.91e-06 |
| S3 | ghost-s (moving) | YOLO-2x120 vs ORACLE-B | 0 | 19 | 1 | +15.0 | [+10.9, +19.0] | 2.58e-07 | 3.81e-06 |
| S3 | ghost-s (moving) | ORACLE-B vs NO-SUV | 0 | 1 | 19 | +0.3 | [-0.3, +0.9] | n/a | n/a |
| S4 | final m | RAW vs NO-SUV | 8 | 12 | 0 | +0.0086 | [-0.0108, +0.0279] | 0.3658 | 0.4091 |
| S4 | final m | YOLO-2x120 vs RAW | 13 | 7 | 0 | -0.0086 | [-0.0202, +0.0029] | 0.1343 | 0.1231 |
| S4 | final m | YOLO-2x120 vs ORACLE-B | 9 | 9 | 2 | +0.0013 | [-0.0051, +0.0077] | 0.6813 | 0.7987 |
| S4 | final m | ORACLE-B vs NO-SUV | 8 | 12 | 0 | -0.0013 | [-0.0242, +0.0216] | 0.9037 | 0.9563 |
| S4 | max m | RAW vs NO-SUV | 9 | 11 | 0 | +0.0080 | [-0.0108, +0.0267] | 0.3834 | 0.4304 |
| S4 | max m | YOLO-2x120 vs RAW | 13 | 7 | 0 | -0.0114 | [-0.0213, -0.0015] | 0.0257 | 0.0296 |
| S4 | max m | YOLO-2x120 vs ORACLE-B | 9 | 9 | 2 | +0.0008 | [-0.0062, +0.0078] | 0.8203 | 0.9323 |
| S4 | max m | ORACLE-B vs NO-SUV | 9 | 11 | 0 | -0.0042 | [-0.0243, +0.0159] | 0.6672 | 0.7562 |
| S4 | |final heading| deg | RAW vs NO-SUV | 11 | 9 | 0 | -0.068 | [-0.178, +0.042] | 0.2124 | 0.3118 |
| S4 | |final heading| deg | YOLO-2x120 vs RAW | 3 | 5 | 12 | +0.040 | [-0.031, +0.111] | 0.2508 | 0.3828 |
| S4 | |final heading| deg | YOLO-2x120 vs ORACLE-B | 2 | 1 | 17 | -0.020 | [-0.072, +0.032] | 0.4283 | 0.7500 |
| S4 | |final heading| deg | ORACLE-B vs NO-SUV | 9 | 11 | 0 | -0.008 | [-0.117, +0.102] | 0.8847 | 0.7841 |
| S4 | along-track final m | RAW vs NO-SUV | 5 | 15 | 0 | +0.0384 | [+0.0213, +0.0555] | 1.58e-04 | 5.86e-04 |
| S4 | along-track final m | YOLO-2x120 vs RAW | 18 | 2 | 0 | -0.0291 | [-0.0403, -0.0179] | 3.14e-05 | 8.20e-05 |
| S4 | along-track final m | YOLO-2x120 vs ORACLE-B | 7 | 11 | 2 | +0.0072 | [-0.0049, +0.0192] | 0.2286 | 0.3247 |
| S4 | along-track final m | ORACLE-B vs NO-SUV | 11 | 9 | 0 | +0.0021 | [-0.0181, +0.0223] | 0.8303 | 0.9854 |
| S4 | ghost-s (moving) | RAW vs NO-SUV | 0 | 20 | 0 | +111.2 | [+104.9, +117.5] | 3.34e-19 | 1.91e-06 |
| S4 | ghost-s (moving) | YOLO-2x120 vs RAW | 20 | 0 | 0 | -102.8 | [-110.3, -95.3] | 4.25e-17 | 1.91e-06 |
| S4 | ghost-s (moving) | YOLO-2x120 vs ORACLE-B | 0 | 12 | 8 | +8.5 | [+4.6, +12.3] | 1.79e-04 | 4.88e-04 |
| S4 | ghost-s (moving) | ORACLE-B vs NO-SUV | 0 | 0 | 20 | +0.0 | [+0.0, +0.0] | n/a | n/a |

## 6. Detector results

Seed A, threshold 0.458, FP32, every scan-paired frame the masking used. Hit = IoU >= 0.5 with the vertex label. Frames excluded from the label set (too small, sliver, occluded, border partial, marker only) count neither way. Ego 0.8 m/s (S1, S2) is outside the training range.

### Hit rate and false positives by camera

| setting | camera | hits | hit rate % | FP on negatives | negative frames | FP per negative frame | extra FP on positives | lowest correct conf | excluded frames | detections on excluded |
|---|---|---|---|---|---|---|---|---|---|---|
| S1 | front | 1878/1878 | 100.00 | 0 | 4024 | 0.00000 | 0 | 0.885 | 2017 | 2023 |
| S1 | rear | 3662/3662 | 100.00 | 0 | 4161 | 0.00000 | 0 | 0.901 | 96 | 42 |
| S1 | both | 5540/5540 | 100.00 | 0 | 8185 | 0.00000 | 0 | 0.885 | 2113 | 2065 |
| S2 | front | 1290/1290 | 100.00 | 0 | 4863 | 0.00000 | 0 | 0.882 | 1772 | 1779 |
| S2 | rear | 1287/1287 | 100.00 | 0 | 3239 | 0.00000 | 0 | 0.902 | 3399 | 3356 |
| S2 | both | 2577/2577 | 100.00 | 0 | 8102 | 0.00000 | 0 | 0.882 | 5171 | 5135 |
| S3 | front | 3441/3441 | 100.00 | 0 | 8332 | 0.00000 | 0 | 0.882 | 2662 | 2668 |
| S3 | rear | 3436/3436 | 100.00 | 0 | 6617 | 0.00000 | 0 | 0.901 | 4382 | 4303 |
| S3 | both | 6877/6877 | 100.00 | 0 | 14949 | 0.00000 | 0 | 0.882 | 7044 | 6971 |
| S4 | front | 1879/1879 | 100.00 | 0 | 10517 | 0.00000 | 0 | 0.882 | 1998 | 2001 |
| S4 | rear | 3735/3735 | 100.00 | 0 | 4142 | 0.00000 | 0 | 0.902 | 6517 | 6462 |
| S4 | both | 5614/5614 | 100.00 | 0 | 14659 | 0.00000 | 0 | 0.882 | 8515 | 8463 |

### Hits by range bin (m from camera), hits/labelled

| setting | camera | 0-2.5 | 2.5-4 | 4-6 | 6-8 | 8-10 | 10-... |
|---|---|---|---|---|---|---|---|
| S1 | front | 184/184 | 317/317 | 387/387 | 372/372 | 373/373 | 245/245 |
| S1 | rear | 182/182 | 321/321 | 463/463 | 649/649 | 1255/1255 | 792/792 |
| S1 | both | 366/366 | 638/638 | 850/850 | 1021/1021 | 1628/1628 | 1037/1037 |
| S2 | front | 129/129 | 218/218 | 263/263 | 259/259 | 252/252 | 169/169 |
| S2 | rear | 127/127 | 220/220 | 267/267 | 253/253 | 255/255 | 165/165 |
| S2 | both | 256/256 | 438/438 | 530/530 | 512/512 | 507/507 | 334/334 |
| S3 | front | 339/339 | 583/583 | 706/706 | 683/683 | 679/679 | 451/451 |
| S3 | rear | 340/340 | 581/581 | 705/705 | 691/691 | 674/674 | 445/445 |
| S3 | both | 679/679 | 1164/1164 | 1411/1411 | 1374/1374 | 1353/1353 | 896/896 |
| S4 | front | 185/185 | 319/319 | 386/386 | 372/372 | 372/372 | 245/245 |
| S4 | rear | 183/183 | 323/323 | 462/462 | 640/640 | 1245/1245 | 882/882 |
| S4 | both | 368/368 | 642/642 | 848/848 | 1012/1012 | 1617/1617 | 1127/1127 |

### Wrong-mask classes: masked returns that are not the SUV, summed over 20 seeds

| setting | wrong | side walls | end walls | parked boxes | near the SUV | other |
|---|---|---|---|---|---|---|
| S1 | 558 | 295 | 0 | 262 | 1 | 0 |
| S2 | 276 | 273 | 0 | 0 | 3 | 0 |
| S3 | 717 | 710 | 0 | 0 | 7 | 0 |
| S4 | 406 | 399 | 0 | 2 | 5 | 0 |

## 7. Cross-scenario comparison

| metric | S3 (0.3, 0.3) | S1 (0.8, 0.3) | REF (0.5, 0.5) | S4 (0.3, 0.8) | S2 (0.8, 0.8) |
|---|---|---|---|---|---|
| ego speed m/s | 0.3 | 0.8 | 0.5 | 0.3 | 0.8 |
| SUV speed m/s | 0.3 | 0.3 | 0.5 | 0.8 | 0.8 |
| closing speed m/s | 0.6 | 1.1 | 1.0 | 1.1 | 1.6 |
| SLAM RMS RAW m | 0.0991 | 0.1456 | 0.1061 | 0.0559 | 0.1553 |
| SLAM RMS YOLO-2x120 m | 0.0485 | 0.0992 | 0.0704 | 0.0485 | 0.1059 |
| SLAM RMS ORACLE-B m | 0.0459 | 0.0925 | 0.0708 | 0.0480 | 0.0951 |
| SLAM RMS NO-SUV m | 0.0491 | 0.0971 | 0.0716 | 0.0491 | 0.0971 |
| harm RAW - NO-SUV m [95 % CI] | +0.0500 [+0.0388, +0.0612] | +0.0486 [+0.0374, +0.0598] | +0.0345 [+0.0130, +0.0560] | +0.0068 [-0.0043, +0.0180] | +0.0583 [+0.0495, +0.0671] |
| harm, seeds worse / better | 20 / 0 | 19 / 1 | 16 / 4 | 13 / 7 | 20 / 0 |
| harm Wilcoxon p | 1.91e-06 | 3.81e-06 | 0.0094 | 0.2305 | 1.91e-06 |
| harm % of NO-SUV | +102 % | +50 % | +48 % | +14 % | +60 % |
| YOLO - RAW m [95 % CI] | -0.0506 [-0.0606, -0.0405] | -0.0464 [-0.0569, -0.0359] | -0.0357 [-0.0528, -0.0185] | -0.0074 [-0.0144, -0.0004] | -0.0494 [-0.0552, -0.0435] |
| YOLO - RAW Wilcoxon p | 1.91e-06 | 3.81e-06 | 0.0020 | 0.0973 | 1.91e-06 |
| YOLO - ORACLE-B m [95 % CI] | +0.0026 [-0.0016, +0.0069] | +0.0067 [+0.0038, +0.0097] | -0.0004 [-0.0072, +0.0064] | +0.0005 [-0.0034, +0.0045] | +0.0109 [+0.0063, +0.0154] |
| YOLO - ORACLE-B Wilcoxon p | 0.1769 | 9.54e-06 | 0.8695 | 0.6705 | 3.62e-05 |
| ORACLE-B - NO-SUV m [95 % CI] | -0.0032 [-0.0140, +0.0076] | -0.0046 [-0.0150, +0.0059] | -0.0008 [-0.0097, +0.0082] | -0.0011 [-0.0133, +0.0111] | -0.0020 [-0.0115, +0.0076] |
| recovery kept [95 % range] | 0.950 [0.893, 1.031] | 0.873 [0.824, 0.916] | 1.011 [0.886, 1.429] | 0.931 [0.467, 2.224] | 0.820 [0.761, 0.882] |
| along-track final RAW m | +0.1334 | +0.1981 | +0.1176 | +0.0530 | +0.1985 |
| along-track final YOLO-2x120 m | +0.0308 | +0.1101 | +0.0031 | +0.0239 | +0.1222 |
| along-track final ORACLE-B m | +0.0098 | +0.0973 | -0.0255 | +0.0168 | +0.1026 |
| along-track final NO-SUV m | +0.0147 | +0.1030 | -0.0079 | +0.0147 | +0.1030 |
| ghost-s (moving) RAW | 227.0 | 240.2 | 136.1 | 111.2 | 87.1 |
| ghost-s (moving) YOLO-2x120 | 15.3 | 80.6 | 15.4 | 8.5 | 5.1 |
| ghost-s (moving) ORACLE-B | 0.3 | 0.4 | 0.6 | 0.0 | 0.5 |
| ghost-s (moving) NO-SUV | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| peak ghost cells RAW / YOLO | 32.4 / 2.0 | 31.3 / 7.8 | 30.7 / 3.2 | 16.9 / 1.1 | 31.1 / 1.8 |
| parked cell-s RAW / YOLO | 0.0 / 0.0 | 0.0 / 0.0 | 0.0 / 0.0 | 0.3 / 0.0 | 0.0 / 0.0 |
| lane cells in the final map RAW / YOLO | 0.0 / 0.0 | 2.7 / 2.5 | 0.0 / 0.0 | 0.0 / 0.0 | 0.0 / 0.0 |
| SUV points masked % (pooled) | 70.48 | 72.03 | 70.54 | 72.08 | 70.58 |
| masking precision % (pooled) | 97.42 | 96.93 | 97.34 | 97.84 | 97.36 |
| YOLO hits/labelled | 6877/6877 | 5540/5540 | not measured | 5614/5614 | 2577/2577 |
| scans processed RAW | 115.4 | 118.5 | 122.0 | 115.1 | 118.5 |
| scans processed with SUV in range | 78.0 | 92.7 | 82.5 | 63.0 | 76.0 |
| SUV in LiDAR range s | 40.4 | 31.0 | 24.3 | 32.8 | 15.2 |

### Does the harm depend on ego speed, SUV speed or closing speed?

Within the 2 x 2 design S1-S4, per seed (each seed gives one value of each contrast). harm = RAW - NO-SUV, SLAM RMS.

| contrast on the harm | mean m | 95 % CI | seeds + / - | t p | Wilcoxon p |
|---|---|---|---|---|---|
| ego 0.8 minus ego 0.3: (S1+S2)/2 - (S3+S4)/2 | +0.0250 | [+0.0127, +0.0373] | 16 / 4 | 4.31e-04 | 8.51e-04 |
| SUV 0.8 minus SUV 0.3: (S2+S4)/2 - (S1+S3)/2 | -0.0167 | [-0.0245, -0.0089] | 2 / 18 | 2.53e-04 | 1.68e-04 |
| interaction: (S2-S1) - (S4-S3) | +0.0529 | [+0.0343, +0.0715] | 18 / 2 | 9.71e-06 | 3.62e-05 |
| same closing speed 1.1: S1 - S4 | +0.0417 | [+0.0253, +0.0581] | 16 / 4 | 3.96e-05 | 8.20e-05 |
| closing 1.6 minus 0.6: S2 - S3 | +0.0083 | [-0.0042, +0.0207] | 11 / 9 | 0.1799 | 0.1769 |

Same contrasts on the gap to perfect removal (YOLO-2x120 - ORACLE-B):

| contrast on YOLO - ORACLE-B | mean m | 95 % CI | seeds + / - | t p | Wilcoxon p |
|---|---|---|---|---|---|
| ego 0.8 minus ego 0.3: (S1+S2)/2 - (S3+S4)/2 | +0.0072 | [+0.0022, +0.0122] | 15 / 5 | 0.0070 | 0.0073 |
| SUV 0.8 minus SUV 0.3: (S2+S4)/2 - (S1+S3)/2 | +0.0010 | [-0.0022, +0.0042] | 12 / 8 | 0.5198 | 0.5706 |
| interaction: (S2-S1) - (S4-S3) | +0.0062 | [+0.0002, +0.0123] | 14 / 6 | 0.0445 | 0.0583 |
| same closing speed 1.1: S1 - S4 | +0.0062 | [+0.0013, +0.0110] | 15 / 5 | 0.0151 | 0.0121 |
| closing 1.6 minus 0.6: S2 - S3 | +0.0082 | [+0.0014, +0.0150] | 14 / 6 | 0.0212 | 0.0296 |

Linear fits on the 5 setting means (exploratory: 5 points). Slope 95 % range = bootstrap of the seeds (rng 0, 2000 resamples).

| predictor | slope(s) m per unit | slope 95 % range | R2 on the 5 means |
|---|---|---|---|
| closing speed | +0.0091 | [-0.0023, +0.0196] | 0.026 |
| ego + SUV speed | +0.0509, -0.0326 | [+0.0295, +0.0727], [-0.0475, -0.0180] | 0.558 |
| SUV / ego ratio | -0.0204 | [-0.0264, -0.0145] | 0.751 |
| scans processed with SUV in range | +0.0012 | [+0.0007, +0.0018] | 0.417 |
| ego speed | +0.0506 | [+0.0292, +0.0725] | 0.394 |
| SUV speed | -0.0322 | [-0.0471, -0.0177] | 0.159 |

## 8. Plots

Representative seed = the seed whose harm (RAW - NO-SUV) is nearest its scenario's median: S1 seed 15, S2 seed 1, S3 seed 4, S4 seed 17.

![SLAM position error over time, one representative seed per scenario](speed_plots_2026-11-02/error_over_time.png)

![SLAM RMS per condition and speed setting, 20 seeds](speed_plots_2026-11-02/rms_boxplots.png)

![Mean cells in the SUV lane over time per speed setting](speed_plots_2026-11-02/ghost_cells_over_time.png)

## 9. Findings

VERIFIED = measured on this data, with the test named. NOT VERIFIED = an explanation or generalisation that this data does not
establish. All statements are about this simulation: one corridor, one head-on geometry, one SUV model, 20 seeds per setting.

**F1. The moving SUV worsens SLAM localization in S1, S2, S3 and REF, not in S4. VERIFIED.**
RAW − NO-SUV, SLAM RMS: S1 +0.049 m [+0.037, +0.060], worse on 19/20 seeds (Wilcoxon p 3.8e-6); S2 +0.058 m [+0.050, +0.067],
20/20 (p 1.9e-6, the minimum possible); S3 +0.050 m [+0.039, +0.061], 20/20 (p 1.9e-6); REF +0.035 m [+0.013, +0.056], 16/20
(p 0.0094). S4 (ego 0.3, SUV 0.8): +0.007 m [−0.004, +0.018], 13/20 (p 0.23), not separable from zero at n = 20. Final and max
error follow the same pattern (section 5, other metrics).

**F2. The SUV pushes SLAM's estimate ahead along the track in every setting, including S4. VERIFIED.**
Along-track final error RAW − NO-SUV: S1 +0.095 m, S2 +0.096 m, S3 +0.119 m, S4 +0.038 m (15/20, p 5.9e-4), REF +0.126 m.
In S4 the push exists but is too small to raise the RMS measurably. The direction agrees with the earlier finding (paired
n = 20, 2026-10-14) that SLAM is pushed in +x while the SUV is in view.

**F3. The harm does not follow closing speed. VERIFIED (within this 2 × 2 design).**
S1 and S4 have the same closing speed (1.1 m/s) but different harm: S1 − S4 = +0.042 m [+0.025, +0.058], 16/20 seeds,
Wilcoxon p 8.2e-5. The highest and lowest closing speeds (S2 1.6 vs S3 0.6 m/s) give no detectable difference: +0.008 m
[−0.004, +0.021], p 0.18. Linear fit on the 5 setting means against closing speed: R² 0.026.

**F4. Ego speed and SUV speed both change the harm, with a strong interaction. VERIFIED (2 × 2, per seed).**
Ego 0.8 minus ego 0.3: +0.025 m [+0.013, +0.037], 16/20, p 8.5e-4. SUV 0.8 minus SUV 0.3: −0.017 m [−0.025, −0.009], 18/20
negative, p 1.7e-4. Interaction (S2 − S1) − (S4 − S3): +0.053 m [+0.034, +0.072], 18/20, p 3.6e-5. Read plainly: the harm is
large (+0.035 to +0.058 m) in four of five settings and vanishes only in S4, where the SUV is much faster than the ego.
A general law (for example, harm falling with the SUV/ego speed ratio, the best single exploratory fit at R² 0.75 on five
points) is NOT VERIFIED: five settings cannot separate the candidate predictors. Why S4 escapes is NOT VERIFIED; measured
differences there are fewer SLAM-processed scans with the SUV in range (63.0 vs 76–93 in the other settings) and a lower RAW
moving ghost peak (16.9 vs 31–32 cells).

**F5. YOLO-2x120 masking reduces the harm wherever there is harm. VERIFIED.**
YOLO-2x120 − RAW, SLAM RMS: S1 −0.046 m (19/20, p 3.8e-6), S2 −0.049 m (20/20, p 1.9e-6), S3 −0.051 m (20/20, p 1.9e-6),
REF −0.036 m (17/20, p 0.0020). S4: −0.007 m [−0.014, −0.0004], lower on 11/20, Wilcoxon p 0.097 (paired t p 0.039): the
t-interval just excludes zero, the Wilcoxon test does not; with no measurable harm in S4 (F1) this is not counted as a recovery.

**F6. YOLO-2x120 fully recovers the harm at ego 0.3 and 0.5, but not at ego 0.8. VERIFIED.**
YOLO-2x120 − ORACLE-B: S3 +0.003 m [−0.002, +0.007], p 0.18; S4 +0.001 m [−0.003, +0.005], p 0.67; REF −0.000 m
[−0.007, +0.006], p 0.87: no detectable difference from perfect removal. At ego 0.8 YOLO is worse than perfect removal on
19/20 seeds in both settings: S1 +0.007 m [+0.004, +0.010], p 9.5e-6; S2 +0.011 m [+0.006, +0.015], p 3.6e-5. Share of
ORACLE-B's recovery kept: S1 0.87 [0.82, 0.92], S2 0.82 [0.76, 0.88], S3 0.95 [0.89, 1.03], REF 1.01 [0.89, 1.43] (S4 not
informative: nothing to recover). The shortfall depends on ego speed (+0.007 m, p 0.007), not on SUV speed (p 0.57).

**F7. Perfect removal (ORACLE-B) equals the drive without the SUV at every speed. VERIFIED.**
ORACLE-B − NO-SUV: S1 −0.005, S2 −0.002, S3 −0.003, S4 −0.001, REF −0.001 m; all 95 % CIs include zero, Wilcoxon p 0.33–0.96.
So the remaining YOLO gap at ego 0.8 comes from SUV returns YOLO-2x120 leaves in the scan, not from removing scan data as such.

**F8. The detector is perfect on this data, at every speed, including ego 0.8 outside its training range. VERIFIED (simulation only).**
20 608 / 20 608 labelled frames hit (IoU ≥ 0.5) over the four settings and both cameras, every range bin 100 %; 0 false
positives on 45 895 negative frames and 0 extra detections on positive frames; lowest correct confidence 0.882 (threshold
0.458). The simulated cameras have no motion blur or rolling shutter, so this says nothing about real 0.8 m/s footage.

**F9. The ego-0.8 shortfall is not a detection failure, and not more unmasked returns. VERIFIED. Its mechanism is NOT VERIFIED.**
YOLO masks 70.5–72.1 % of SUV returns at 96.9–97.8 % precision in every setting (pooled). Unmasked SUV returns are 28–30 % of
all SUV returns at every speed, and 76–88 % of them lie in the camera side gap (bearing 60°–120° either side, outside both
120° views; `analysis/unmasked_sectors.txt`, `scripts/speed_unmasked_sectors.py`, bearing-only approximation). So the same
unmasked share costs more at ego 0.8. One measured contributor in S1: on seeds 1, 5 and 15 the lane cells that stay in the
final map (RAW and YOLO, never ORACLE-B) first appear at 20.5–22.5 s, while the SUV is beside the ego in the side gap
(19.2–21.4 s), at world x 3.6–4.1 m where the pass happens; in S1 the ego drives away fast and the slow SUV never returns, and
the cells are not cleared before the recording ends. Why they are not cleared, and whether this explains S2 (no persistent
cells there), is NOT VERIFIED.

**F10. Ghost cells in the moving phase are cut by 67–94 % with YOLO-2x120. VERIFIED.**
Moving-phase ghost-seconds, RAW → YOLO-2x120 (mean of 20): S1 240.2 → 80.6 (−66 %), S2 87.1 → 5.1 (−94 %), S3 227.0 → 15.3
(−93 %), S4 111.2 → 8.5 (−92 %), REF 136.1 → 15.4 (−89 %); ORACLE-B ≤ 0.6, NO-SUV 0. Peak moving cells RAW 17–32, YOLO 1.1–7.8.
S1's smaller cut is the persistent pass cells of F9: S1 has no parked phase in its recording, so they count as moving-phase
ghosts until the recording ends (final-map lane cells: RAW 2.7, YOLO 2.5, ORACLE-B 0 on average).

**F11. The parked phase leaves essentially no lane cells, because the parked SUV is out of SLAM's range. VERIFIED for S2, S3,
REF; for S4 the reason is NOT VERIFIED.**
Parked-phase lane cell·s: 0 in every run except one S4 RAW seed (7 cell·s). In S2, S3 and REF the SUV leaves the 12 m LiDAR
range before it stops (last in range 23.3 / 51.9 / 33.0 s vs stop 31.0 / 63.3 / 41.5 s, means). In S4 it is within 12 m for
31.0–41.8 s while parked, but on all 20 seeds it is then 8.74 m or more from the laser with at most 3 SUV returns per scan
(median 2), near SLAM's 10 m max_laser_range. S1 has no parked phase: its SUV is still driving when the recording ends (it parks about 23 s
later).

**F12. Ego speed alone changes SLAM error. VERIFIED (descriptive for this study).**
NO-SUV at ego 0.8 vs ego 0.3, same seeds: +0.048 m RMS (0.097 vs 0.049), 19/20 seeds, Wilcoxon p 3.8e-6. The two drives also
differ in stop point (5.669 vs 8.419) and length, so this is ego speed together with drive geometry.

**F13. The REF numbers in this report are the A5 results, except seeds 2 and 7. VERIFIED.** The A5 replays re-scored with this
report's scorer give the A5 values exactly (e.g. seed 1 RAW RMS 0.0912, YOLO-2x120 0.0352, ghost-s 141.0 / 20.0). REF seeds 2
and 7 were re-recorded on 2026-11-05 (odom → base_link gap at drive start, section 2) and their RAW, ORACLE-B and YOLO-2x120
replays redone; their numbers here differ from the A5 report.

**F14. Heading error shows no practical condition effect. VERIFIED.** |Final heading error| differences between conditions
average ≤ 0.10°; within one drive they come in 0.2° steps (section 1, metrics). The one nominal result (S1, YOLO − RAW
+0.09°, p 0.027, 10 equal seeds) is below one quantisation step and not counted as an effect.

### Answers to the owner's questions

- Does the SUV's harm depend on ego speed, SUV speed or closing speed? Not on closing speed (F3). It depends on ego speed and
  SUV speed jointly (F4): large in S1, S2, S3 and REF, absent in S4 (slow ego, fast SUV).
- Does YOLO-2x120 still fully recover it at every speed? No. Fully at ego 0.3 and 0.5 (S3, REF; S4 has nothing to recover);
  at ego 0.8 it keeps 82–87 % of perfect removal's recovery and stays 0.007–0.011 m worse (F6). The detector does not miss
  (F8); the residual comes from unmasked SUV returns, mostly in the camera side gap (F9).

### Limitations

- Simulation only. Camera images have no motion blur, rolling shutter, exposure change or noise; the 100 % detector result
  (F8) does not transfer to real cameras, least of all at ego 0.8 m/s, which is outside the detector's training range (0.3–0.7
  m/s) and was not retrained (owner rule).
- One scenario family: straight corridor, head-on, fixed 1.6 m lateral offset between lanes, one SUV model, four parked boxes.
- Five speed settings; the cross-speed fits are exploratory and the 2 × 2 contrasts cover only 0.3 and 0.8 m/s.
- The NO-SUV drive of a seed is shared by S1/S2 (ego 0.8) and by S3/S4 (ego 0.3), so the S1 vs S2 and S3 vs S4 comparisons of
  harm are not independent of each other.
- REF comes from the A5 batch (same stack and protocol), re-scored here; only seeds 2 and 7 were re-recorded (2026-11-05); its
  ego and SUV speeds both differ from S1–S4, so it does not fit the 2 × 2 design.
- S1 recordings end ~8 s after the ego stops, with the SUV still driving and still in LiDAR range, so S1 has no parked phase
  and its time in range is cut at the recording end. Inside the localization scoring window (to ego stop + 5 s) this changes
  nothing.
- No correction for multiple comparisons (16 main RMS tests; more in "other metrics" and the contrasts).
- The recovery share is a ratio of mean differences; it is unstable where RAW − ORACLE-B is near zero (S4).
- The side-gap split (F9) uses bearings only, no image border or vertical field-of-view check.
- Wall clearance minimum 0.680 m (target 0.75) on one S4 SUV drive; no contact in any drive (minimum gap ego-SUV 1.238 m).
- Ground truth is used only for ORACLE-B, the scorer and detector labels, never in YOLO-2x120. The detector runs offline on
  recorded frames; on-robot timing is not measured here.
- Three recording failures of the original batch (one /tf loss in the recorder, two frame-saver crashes) were re-recorded
  then; their causes are NOT VERIFIED. 19 further drives (17 speed, 2 REF) lost odom → base_link on /tf for 0.13–1.71 s at the
  start of the drive in the recorder; they were found by the gap check added on 2026-11-05 and re-recorded with the
  paused-start recorder (section 2). The DDS-level mechanism of that loss is NOT VERIFIED; the fix removes its timing.

## 10. Paths to raw data, logs and per-run CSVs

All under `/home/attiahimself/thesis_data/` unless the path starts with `docs/` or `scripts/` (this repository).

| What | Path |
|---|---|
| SUV drives (bag, frames, launch.log, extract/, replays) | `speed/run/S1 … S4/s<seed>_suv/` |
| NO-SUV drives | `speed/run/nosuv_e08/s<seed>_nosuv/` (ego 0.8), `speed/run/nosuv_e03/s<seed>_nosuv/` (ego 0.3); `speed/run/S<n>/s<seed>_nosuv` are symlinks to them |
| Failed attempts, kept | `speed/run/S1/s8_suv_failed1`, `speed/run/S1/s11_suv_failed1`, `speed/run/nosuv_e03/s19_nosuv_failed1` (+ `.console.txt`) |
| Replays (one per condition) | `<drive>/replay_raw_mu1/`, `replay_oracle_b_mu1/`, `replay_yolo_2x120_mu1/` (SUV drives), `<nosuv drive>/replay_raw_mu1/`; each holds `replay.npz` and the SLAM log |
| Masks and detections | `<suv drive>/extract/masks.npz` (ORACLE-B truth), `extract/masks_yolo_2x120.npz`, `extract/dets_yolo_2x120.csv`, `extract/masks_per_scan.csv`; mask log `<suv drive>/masks.log` |
| Per-drive validity check | `<drive>/seed_imu.txt` (SUV drives), `speed/run/batch.log`, `<drive>.console.txt` |
| Vertex labels | `speed/labels/S1 … S4/s<seed>_suv_camera_front/`, `…_camera_rear/`; log `speed/labels/S<n>/autolabel.log` |
| Recording log | `speed/run/batch.log`; GPU / driver: `speed/run/<group>/driver.txt` |
| Offline log (labels, masks, replays) | `speed/run/offline.log` |
| Per-run scores (every setting × seed × condition) | `speed/analysis/per_run.csv` |
| Per-drive facts (stop times, time in range, clearances, IMU, live RMS) | `speed/analysis/per_drive.csv` |
| Mask share / precision per drive | `speed/analysis/masks.csv` |
| Error, along-track and ghost series per run | `speed/analysis/series.npz` |
| Detector, one row per frame | `speed/analysis/detector_frames.csv` |
| Wrong masked returns per drive | `speed/analysis/detector_wrong.csv` |
| Scoring and detector logs | `speed/analysis/analyze.log`, `speed/analysis/detector.log` |
| Hand-written report sections | `speed/analysis/notes/` |
| Dry runs (step 1) | `speed/dry/` |
| REF (A5) drives and replays | `cam2x120/run/s<seed>_suv`, `cam2x120/run/s<seed>_nosuv` |
| Re-recorded drives (2026-11-05): old versions | `<drive>_tfgap_old/` next to each re-recorded drive; old labels `speed/labels/replaced_tfgap_2026-11-05/`, `cam2x120/labels_eval/replaced_tfgap_2026-11-05/`; old pairing files `s<seed>_seed_imu_tfgap_old.txt` |
| Re-recording scripts, logs, old-vs-new comparison | `recorder_fix_2026-11-05/` (`rerecord_19.sh`, `rerecord_offline.sh`, `reanalyze_speed.sh`, `speed_old_vs_new.txt`) |
| Analysis before the re-recording | `speed/analysis_before_rerecord_2026-11-05/`, `speed/analysis/notes_before_rerecord_2026-11-05/` |
| SLAM parameters | `paired/slam_params_mu1.yaml` |
| Detector weights | `cam2x120/yolo/runs/c2x120_seedA/weights/best.pt` |
| Raw evidence, steps 1–2 | `docs/thesis_speed_scenarios_2026-11-02.txt` |
| This report and its plots | `docs/thesis_speed_scenarios_report_2026-11-02.md`, `docs/speed_plots_2026-11-02/` |
| Scripts | `scripts/speed_batch_record.sh`, `paired_record.sh`, `speed_drive_check.py`, `speed_offline.sh`, `paired_offline.sh`, `cam_autolabel.py`, `cam_yolo_masks.py`, `paired_layout_offline.sh`, `loc_score.py`, `speed_analyze.py`, `speed_detector_eval.py`, `speed_report.py`, `speed_dryrun_check.py` |
