# Lead car in the ego's lane, n = 20: SLAM harm and YOLO-2x120 masking

Report date 2026-11-06. Simulation only (Gazebo Harmonic, ROS 2 Humble). Owner decision 2026-11-05 after the pilot
(n = 5, `docs/thesis_samedir_pilot_2026-11-03.txt`) and its mechanism check (`docs/thesis_samedir_mechanism_tfcheck_2026-11-05.txt`).
VERIFIED = measured on this data, with the test named; NOT VERIFIED = not established by this data.

## 1. Setup

**Scenario (same as the pilot).** Corridor 20 m × 3.5 m, two lanes. The SUV is spawned in the ego's lane at world (−6.556, −0.8),
yaw 0, 2.0 m ahead of the ego's front (bumper to bumper); both drive +x at 0.5 m/s, both drivers start together. The SUV
brakes at its odometry x 14.175 (world x 7.619), the ego at world x 6.175; both coast to rest (decel. limit 0.1 m/s²), gap at
rest ≈ 1.0 m, ego rest x ≈ 7.45. The paired NO-SUV drive uses the same seed and the same ego stop point; its SUV (default
spawn, 18 m away) is removed before the first sim step.

**Stack (realistic, as all studies since Stage 1).** One LD19-like 2-D LiDAR (12 m range; SLAM uses 10 m), wheel odometry with
per-seed scale / steering errors + IMU → robot_localization EKF (odom → base_link) → SLAM Toolbox async
(`paired/slam_params_mu1.yaml`: resolution 0.05 m, map update 1 s). Two 120° cameras (`cameras:=front_rear_120`), front and rear,
frames saved for every scan.

**Seeds.** 1–20; one SUV drive and one NO-SUV drive per seed (40 drives). All drives recorded with the paused-start recorder
(2026-11-05 fix; every drive gap-checked: odom → base_link max gap < 0.1 s from the first sample, no late deliveries).

**Conditions** (replays of the recorded scans through SLAM, `drift_replay.sh`, same parameters for all):

| condition | what is removed from each scan |
|---|---|
| RAW | nothing |
| YOLO-2x120 | returns inside a YOLO box of either camera, within 0.6 m depth behind the nearest return in the box (seed A detector, threshold 0.458, imgsz 1280, FP32; trained on head-on and passing views only) |
| ORACLE-B | every return within the SUV footprint + 0.15 m from the true poses (perfect removal) |
| NO-SUV | the paired drive without the SUV (RAW replay) |

**Metrics.** SLAM position error = distance between the SLAM pose (slam_map → odom ∘ odom → base_link, aligned to the truth by the
first pose) and the true pose, over the drive until 5 s after the ego stops: RMS (main), final, max. Signed along-track error
= the error along the true heading (+ = SLAM ahead of the truth, − = behind). Ghost cells: occupied cells in the ego's lane
(y −1.1…−0.5, |x| < 9.8) in each 1 s map, split per map into (a) CAR = cells within the SUV's current footprint ± 0.2 m, placed
where SLAM maps the car (true SUV x + the replay's along-track error), and (b) TRAIL = all other lane cells. Only (b) are
ghosts; trail ghost-s = (b) cells × time to the next map, summed. Masks: share of SUV returns masked and precision against the
ORACLE-B truth (footprint + 0.15 m).

**Statistics** (as the speed report): paired by seed, A − B; 95 % CI = t-interval of the mean difference; paired t and exact
Wilcoxon signed-rank p; share of ORACLE-B's recovery kept = (RAW − YOLO) / (RAW − ORACLE-B) of the means, 95 % range from 10 000
bootstrap resamples of the seeds. n = 20 seeds.

## 2. Run log

### Recordings (2026-11-05 23:40 – 2026-11-06 03:43; `scripts/leadcar_record.sh`, logs `leadcar/run/batch_s1-3.log`, `batch_s4-20.log`, `batch_s7-20.log`)

- 40 / 40 valid drives (20 SUV, 20 NO-SUV), 0 failed attempts. Paused-start recorder on every drive.
- Checks on every drive: `paired_record.sh` validity (no gz segfault; ego stop; message minimums; odom → base_link max gap < 0.1 s
  on /tf; camera frames saved for ≥ 98 % of scans per camera; world unpaused only after the recorder and all nodes were up;
  NO-SUV: SUV removal confirmed), `leadcar_post_check.sh` (SUV present over the whole SUV drive, no SUV odometry on the NO-SUV
  drive; no contact: 2-D footprint gap > 0 on every true-pose sample; both cars at rest at the end), `tf_late_check.py`
  (0 late odom → base_link deliveries on all 40; max gap 0.040–0.045 s from the first sample at 0.015 s).
- Seeds 1–3 were recorded first and the detector checked before the rest (owner rule: stop if the front-camera hit rate is
  below 95 %): 1413 / 1413 front-camera hits, 0 rear-camera false positives → continued.
- Interruption: the batch was stopped on owner request for a PC shutdown at 2026-11-06 ~00:01, during seed 7's NO-SUV drive.
  That drive was discarded (kept as `leadcar/run/s7_nosuv_INCOMPLETE_stopped`, not used) and recorded again from scratch on
  resumption. After the restart all 13 drives recorded before the stop were re-checked with the same validity and post-checks
  (`paired_record.sh VALIDATE_ONLY=1`, `recorder_fix_2026-11-05/revalidate_2026-11-06.txt`): all valid.
- Driver 595.99.02 on every drive. No leftover process after any batch or after the stop.

### Offline pass (2026-11-06 05:06 – 06:53; `scripts/leadcar_offline.sh`, log `leadcar/run/offline.log`)

- Vertex labels (both cameras) and YOLO-2x120 masks for all 20 SUV drives; ORACLE-B masks from the true poses.
- 80 / 80 replays (RAW, YOLO-2x120, ORACLE-B per SUV drive; RAW per NO-SUV drive): every replay received exactly the recorded
  number of scans; SLAM log warnings / errors 0 in all 80. No leftover process.

### Scoring (2026-11-06)

`scripts/speed_detector_eval.py` (SCENARIOS=run), `scripts/leadcar_detector_check.py`, `scripts/leadcar_analyze.py`
(GHOST_LANE = −1.1 … −0.5, car window margin 0.2 m), `scripts/leadcar_report.py` for sections 3–8 and the plots.

## 3. Per-seed tables

One 20-row table per condition. Along = signed along-track error, m (+ = SLAM ahead of the truth, − = behind). Heading = signed final heading error, deg. Trail ghost-s = (b) cells × time over the whole replay (the only ghost figure); car cell-s = (a), the real SUV mapped where SLAM puts it. Scans = scans processed by SLAM (/pose).

**RAW**

| seed | RMS m | final m | max m | heading deg | along final m | along min m | trail ghost-s | trail peak | trail final | car cell-s | scans |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.5058 | 0.7560 | 0.7570 | -0.26 | -0.7512 | -0.7536 | 1059.0 | 34 | 18 | 196.3 | 127 |
| 2 | 0.3522 | 0.5165 | 0.5337 | -0.16 | -0.5115 | -0.5293 | 1105.3 | 37 | 20 | 127.1 | 110 |
| 3 | 0.7815 | 1.1662 | 1.1696 | -2.12 | -1.1430 | -1.1519 | 1736.4 | 59 | 44 | 175.7 | 156 |
| 4 | 0.2070 | 0.3188 | 0.3208 | -0.11 | -0.3140 | -0.3167 | 1086.5 | 34 | 20 | 150.6 | 93 |
| 5 | 0.2082 | 0.2894 | 0.3102 | +0.09 | -0.2888 | -0.3097 | 1070.5 | 36 | 18 | 183.9 | 92 |
| 6 | 0.6828 | 1.0029 | 1.0203 | -0.07 | -1.0021 | -1.0197 | 1121.4 | 38 | 17 | 200.5 | 150 |
| 7 | 0.4033 | 0.6073 | 0.6100 | -1.86 | -0.5589 | -0.5677 | 1495.6 | 45 | 37 | 176.3 | 114 |
| 8 | 0.2294 | 0.3295 | 0.3373 | +0.16 | -0.3293 | -0.3372 | 1034.6 | 38 | 15 | 180.0 | 89 |
| 9 | 0.2450 | 0.3605 | 0.3731 | -1.13 | -0.3517 | -0.3639 | 1100.8 | 34 | 20 | 127.1 | 91 |
| 10 | 0.2406 | 0.3427 | 0.3648 | +0.20 | -0.3381 | -0.3607 | 1058.4 | 37 | 20 | 198.6 | 88 |
| 11 | 0.3284 | 0.4834 | 0.4961 | -0.53 | -0.4696 | -0.4834 | 1137.7 | 38 | 22 | 198.0 | 106 |
| 12 | 0.2780 | 0.4136 | 0.4297 | -1.32 | -0.3957 | -0.4152 | 1112.8 | 35 | 19 | 205.9 | 106 |
| 13 | 0.8210 | 1.2015 | 1.2168 | -1.53 | -1.1927 | -1.2102 | 1482.9 | 44 | 32 | 193.8 | 158 |
| 14 | 0.5872 | 0.8708 | 0.8791 | -0.59 | -0.8676 | -0.8760 | 1070.1 | 40 | 18 | 247.1 | 144 |
| 15 | 0.1782 | 0.2573 | 0.2736 | -0.19 | -0.2571 | -0.2735 | 1028.6 | 35 | 16 | 174.8 | 86 |
| 16 | 0.2597 | 0.3818 | 0.3868 | -1.13 | -0.3666 | -0.3738 | 1028.4 | 29 | 18 | 163.1 | 95 |
| 17 | 0.6460 | 0.9510 | 0.9735 | -1.17 | -0.9443 | -0.9683 | 1262.8 | 40 | 28 | 225.5 | 151 |
| 18 | 0.2183 | 0.3057 | 0.3406 | +0.08 | -0.3055 | -0.3405 | 1083.9 | 33 | 21 | 187.8 | 97 |
| 19 | 0.2807 | 0.4263 | 0.4405 | -1.34 | -0.3962 | -0.4147 | 1143.1 | 39 | 22 | 194.9 | 101 |
| 20 | 0.2314 | 0.3521 | 0.3745 | -1.08 | -0.3213 | -0.3453 | 1221.9 | 36 | 27 | 163.6 | 96 |

**YOLO-2x120**

| seed | RMS m | final m | max m | heading deg | along final m | along min m | trail ghost-s | trail peak | trail final | car cell-s | scans |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0222 | 0.0321 | 0.0539 | +0.54 | -0.0110 | -0.0537 | 0.0 | 0 | 0 | 0.0 | 127 |
| 2 | 0.0272 | 0.0289 | 0.0583 | +0.04 | -0.0114 | -0.0575 | 0.0 | 0 | 0 | 0.0 | 110 |
| 3 | 0.1550 | 0.2529 | 0.2531 | -2.12 | -0.1176 | -0.1552 | 0.0 | 0 | 0 | 0.0 | 156 |
| 4 | 0.0269 | 0.0399 | 0.0502 | +0.09 | -0.0039 | -0.0227 | 0.0 | 0 | 0 | 0.0 | 93 |
| 5 | 0.0419 | 0.0696 | 0.0775 | -0.31 | +0.0210 | -0.0337 | 0.0 | 0 | 0 | 0.0 | 92 |
| 6 | 0.0529 | 0.0599 | 0.0928 | +0.53 | -0.0322 | -0.0896 | 0.0 | 0 | 0 | 0.0 | 150 |
| 7 | 0.1157 | 0.1869 | 0.1869 | -1.46 | -0.0476 | -0.1055 | 0.0 | 0 | 0 | 0.0 | 114 |
| 8 | 0.0252 | 0.0307 | 0.0511 | +0.16 | +0.0307 | -0.0507 | 0.0 | 0 | 0 | 0.0 | 89 |
| 9 | 0.0424 | 0.0595 | 0.0722 | -0.93 | +0.0085 | -0.0538 | 0.0 | 0 | 0 | 0.0 | 91 |
| 10 | 0.0453 | 0.0685 | 0.0816 | +0.20 | +0.0520 | -0.0335 | 0.0 | 0 | 0 | 0.0 | 88 |
| 11 | 0.0399 | 0.0661 | 0.0699 | -0.33 | +0.0307 | -0.0310 | 0.0 | 0 | 0 | 0.0 | 106 |
| 12 | 0.0685 | 0.1153 | 0.1156 | -1.32 | -0.0157 | -0.0497 | 0.0 | 0 | 0 | 0.0 | 106 |
| 13 | 0.1467 | 0.2421 | 0.2436 | -2.13 | -0.1337 | -0.1594 | 0.0 | 0 | 0 | 0.0 | 158 |
| 14 | 0.0525 | 0.0541 | 0.0923 | -0.39 | -0.0374 | -0.0892 | 0.0 | 0 | 0 | 0.0 | 144 |
| 15 | 0.0207 | 0.0336 | 0.0534 | +0.01 | +0.0329 | -0.0290 | 0.0 | 0 | 0 | 0.0 | 86 |
| 16 | 0.0493 | 0.0883 | 0.0894 | -0.93 | +0.0136 | -0.0257 | 0.0 | 0 | 0 | 0.0 | 95 |
| 17 | 0.1437 | 0.2247 | 0.2273 | -1.77 | -0.0956 | -0.1517 | 0.0 | 0 | 0 | 0.0 | 151 |
| 18 | 0.0356 | 0.0655 | 0.0701 | +0.08 | +0.0645 | -0.0247 | 0.0 | 0 | 0 | 0.0 | 97 |
| 19 | 0.0676 | 0.1178 | 0.1179 | -1.14 | +0.0142 | -0.0457 | 0.0 | 0 | 0 | 0.0 | 101 |
| 20 | 0.0583 | 0.1054 | 0.1054 | -1.08 | +0.0291 | -0.0404 | 0.0 | 0 | 0 | 0.0 | 96 |

**ORACLE-B**

| seed | RMS m | final m | max m | heading deg | along final m | along min m | trail ghost-s | trail peak | trail final | car cell-s | scans |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0222 | 0.0321 | 0.0539 | +0.54 | -0.0110 | -0.0537 | 0.0 | 0 | 0 | 0.0 | 127 |
| 2 | 0.0272 | 0.0289 | 0.0583 | +0.04 | -0.0114 | -0.0575 | 0.0 | 0 | 0 | 0.0 | 110 |
| 3 | 0.1550 | 0.2529 | 0.2531 | -2.12 | -0.1176 | -0.1552 | 0.0 | 0 | 0 | 0.0 | 156 |
| 4 | 0.0269 | 0.0399 | 0.0502 | +0.09 | -0.0039 | -0.0227 | 0.0 | 0 | 0 | 0.0 | 93 |
| 5 | 0.0419 | 0.0696 | 0.0775 | -0.31 | +0.0210 | -0.0337 | 0.0 | 0 | 0 | 0.0 | 92 |
| 6 | 0.0529 | 0.0599 | 0.0928 | +0.53 | -0.0322 | -0.0896 | 0.0 | 0 | 0 | 0.0 | 150 |
| 7 | 0.1157 | 0.1869 | 0.1869 | -1.46 | -0.0476 | -0.1055 | 0.0 | 0 | 0 | 0.0 | 114 |
| 8 | 0.0252 | 0.0307 | 0.0511 | +0.16 | +0.0307 | -0.0507 | 0.0 | 0 | 0 | 0.0 | 89 |
| 9 | 0.0424 | 0.0595 | 0.0722 | -0.93 | +0.0085 | -0.0538 | 0.0 | 0 | 0 | 0.0 | 91 |
| 10 | 0.0453 | 0.0685 | 0.0816 | +0.20 | +0.0520 | -0.0335 | 0.0 | 0 | 0 | 0.0 | 88 |
| 11 | 0.0399 | 0.0661 | 0.0699 | -0.33 | +0.0307 | -0.0310 | 0.0 | 0 | 0 | 0.0 | 106 |
| 12 | 0.0685 | 0.1153 | 0.1156 | -1.32 | -0.0157 | -0.0497 | 0.0 | 0 | 0 | 0.0 | 106 |
| 13 | 0.1467 | 0.2421 | 0.2436 | -2.13 | -0.1337 | -0.1594 | 0.0 | 0 | 0 | 0.0 | 158 |
| 14 | 0.0525 | 0.0541 | 0.0923 | -0.39 | -0.0374 | -0.0892 | 0.0 | 0 | 0 | 0.0 | 144 |
| 15 | 0.0207 | 0.0336 | 0.0534 | +0.01 | +0.0329 | -0.0290 | 0.0 | 0 | 0 | 0.0 | 86 |
| 16 | 0.0493 | 0.0883 | 0.0894 | -0.93 | +0.0136 | -0.0257 | 0.0 | 0 | 0 | 0.0 | 95 |
| 17 | 0.1437 | 0.2247 | 0.2273 | -1.77 | -0.0956 | -0.1517 | 0.0 | 0 | 0 | 0.0 | 151 |
| 18 | 0.0356 | 0.0655 | 0.0701 | +0.08 | +0.0645 | -0.0247 | 0.0 | 0 | 0 | 0.0 | 97 |
| 19 | 0.0676 | 0.1178 | 0.1179 | -1.14 | +0.0142 | -0.0457 | 0.0 | 0 | 0 | 0.0 | 101 |
| 20 | 0.0583 | 0.1054 | 0.1054 | -1.08 | +0.0291 | -0.0404 | 0.0 | 0 | 0 | 0.0 | 96 |

**NO-SUV**

| seed | RMS m | final m | max m | heading deg | along final m | along min m | trail ghost-s | trail peak | trail final | car cell-s | scans |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.0308 | 0.0475 | 0.0555 | +0.68 | -0.0110 | -0.0552 | 0.0 | 0 | 0 | 0.0 | 125 |
| 2 | 0.0275 | 0.0307 | 0.0541 | +0.35 | -0.0015 | -0.0531 | 0.0 | 0 | 0 | 0.0 | 113 |
| 3 | 0.1452 | 0.2309 | 0.2316 | -1.77 | -0.1373 | -0.1551 | 0.0 | 0 | 0 | 0.0 | 156 |
| 4 | 0.0520 | 0.0867 | 0.1018 | +0.18 | +0.0759 | -0.0205 | 0.0 | 0 | 0 | 0.0 | 90 |
| 5 | 0.0242 | 0.0177 | 0.0584 | +0.10 | -0.0082 | -0.0583 | 0.0 | 0 | 0 | 0.0 | 90 |
| 6 | 0.0893 | 0.1016 | 0.1521 | +0.14 | -0.1016 | -0.1520 | 0.0 | 0 | 0 | 0.0 | 150 |
| 7 | 0.0744 | 0.1360 | 0.1364 | -1.32 | +0.0226 | -0.0369 | 0.0 | 0 | 0 | 0.0 | 113 |
| 8 | 0.0311 | 0.0540 | 0.0570 | +0.22 | +0.0209 | -0.0386 | 0.0 | 0 | 0 | 0.0 | 87 |
| 9 | 0.0575 | 0.0973 | 0.1039 | -1.11 | +0.0583 | -0.0210 | 0.0 | 0 | 0 | 0.0 | 91 |
| 10 | 0.0415 | 0.0677 | 0.0706 | +0.15 | +0.0324 | -0.0370 | 0.0 | 0 | 0 | 0.0 | 88 |
| 11 | 0.0411 | 0.0560 | 0.0620 | -0.44 | -0.0195 | -0.0545 | 0.0 | 0 | 0 | 0.0 | 111 |
| 12 | 0.0380 | 0.0676 | 0.0696 | -0.97 | +0.0246 | -0.0300 | 0.0 | 0 | 0 | 0.0 | 104 |
| 13 | 0.1531 | 0.2552 | 0.2562 | -1.99 | -0.1148 | -0.1446 | 0.0 | 0 | 0 | 0.0 | 157 |
| 14 | 0.0501 | 0.0736 | 0.0870 | -0.22 | -0.0673 | -0.0851 | 0.0 | 0 | 0 | 0.0 | 137 |
| 15 | 0.0227 | 0.0366 | 0.0396 | +0.01 | +0.0319 | -0.0395 | 0.0 | 0 | 0 | 0.0 | 87 |
| 16 | 0.0694 | 0.1232 | 0.1232 | -1.18 | +0.0132 | -0.0453 | 0.0 | 0 | 0 | 0.0 | 94 |
| 17 | 0.1643 | 0.2523 | 0.2538 | -1.73 | -0.1755 | -0.2017 | 0.0 | 0 | 0 | 0.0 | 152 |
| 18 | 0.0410 | 0.0737 | 0.0747 | +0.32 | +0.0573 | -0.0369 | 0.0 | 0 | 0 | 0.0 | 93 |
| 19 | 0.0640 | 0.1039 | 0.1053 | -1.07 | -0.0257 | -0.0616 | 0.0 | 0 | 0 | 0.0 | 101 |
| 20 | 0.0506 | 0.0854 | 0.0909 | -0.82 | +0.0296 | -0.0501 | 0.0 | 0 | 0 | 0.0 | 97 |

**YOLO-2x120 masks and detector, per seed** (ORACLE-B truth = SUV footprint + 0.15 m; detector on the front camera, which sees the SUV from behind)

| seed | SUV returns | masked | share masked % | precision % | front hits / labelled | FP (both cameras) |
|---|---|---|---|---|---|---|
| 1 | 3841 | 3793 | 98.57 | 99.82 | 474/474 | 147 |
| 2 | 3768 | 3720 | 98.54 | 99.81 | 467/467 | 146 |
| 3 | 3823 | 3775 | 98.56 | 99.81 | 472/472 | 130 |
| 4 | 3772 | 3724 | 98.54 | 99.81 | 467/467 | 147 |
| 5 | 3826 | 3778 | 98.56 | 99.81 | 472/472 | 219 |
| 6 | 3813 | 3765 | 98.56 | 99.81 | 471/471 | 155 |
| 7 | 3844 | 3785 | 98.28 | 99.82 | 473/473 | 131 |
| 8 | 3843 | 3784 | 98.28 | 99.82 | 473/473 | 123 |
| 9 | 3867 | 3808 | 98.29 | 99.82 | 475/475 | 127 |
| 10 | 3871 | 3812 | 98.30 | 99.82 | 475/475 | 128 |
| 11 | 3757 | 3709 | 98.54 | 99.81 | 466/466 | 134 |
| 12 | 3853 | 3805 | 98.57 | 99.82 | 475/475 | 155 |
| 13 | 3857 | 3798 | 98.29 | 99.82 | 474/474 | 146 |
| 14 | 3846 | 3798 | 98.57 | 99.82 | 474/474 | 144 |
| 15 | 3866 | 3807 | 98.29 | 99.82 | 475/475 | 148 |
| 16 | 3866 | 3807 | 98.29 | 99.82 | 475/475 | 116 |
| 17 | 3858 | 3810 | 98.57 | 99.82 | 475/475 | 128 |
| 18 | 3855 | 3807 | 98.57 | 99.82 | 475/475 | 146 |
| 19 | 3860 | 3812 | 98.58 | 99.82 | 475/475 | 145 |
| 20 | 3855 | 3796 | 98.29 | 99.82 | 474/474 | 143 |

## 4. Summary per condition

Mean [95 % CI] over 20 seeds.

| metric | RAW | YOLO-2x120 | ORACLE-B | NO-SUV |
|---|---|---|---|---|
| SLAM RMS m | 0.3842 [0.2868, 0.4817] | 0.0619 [0.0418, 0.0820] | 0.0619 [0.0418, 0.0820] | 0.0634 [0.0433, 0.0835] |
| final m | 0.5667 [0.4220, 0.7113] | 0.0971 [0.0633, 0.1309] | 0.0971 [0.0633, 0.1309] | 0.0999 [0.0672, 0.1325] |
| max m | 0.5804 [0.4366, 0.7242] | 0.1081 [0.0774, 0.1388] | 0.1081 [0.0774, 0.1388] | 0.1092 [0.0781, 0.1403] |
| along-track final m | -0.5553 [-0.6997, -0.4108] | -0.0104 [-0.0357, 0.0148] | -0.0104 [-0.0357, 0.0148] | -0.0148 [-0.0473, 0.0177] |
| along-track mean m | -0.3186 [-0.3979, -0.2392] | -0.0173 [-0.0327, -0.0018] | -0.0173 [-0.0327, -0.0018] | -0.0201 [-0.0382, -0.0020] |
| along-track min m | -0.5706 [-0.7144, -0.4267] | -0.0651 [-0.0862, -0.0441] | -0.0651 [-0.0862, -0.0441] | -0.0688 [-0.0930, -0.0447] |
| trail ghost-s | 1172.0 [1084.2, 1259.9] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] |
| trail peak cells | 38.0 [35.2, 40.9] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] |
| trail cells, final map | 22.6 [19.1, 26.1] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] |
| car cell-s (not ghosts) | 183.5 [170.0, 197.1] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] | 0.0 [0.0, 0.0] |
| scans processed | 112.5 [100.6, 124.4] | 112.5 [100.6, 124.4] | 112.5 [100.6, 124.4] | 111.8 [100.0, 123.6] |

## 5. Paired tests

Differences A − B per seed. "A lower" / "A higher" = number of seeds. For the along-track error a NEGATIVE difference means A lags further behind the truth.

| comparison | metric | A lower | A higher | equal | mean diff | 95 % CI | t p | Wilcoxon p |
|---|---|---|---|---|---|---|---|---|
| RAW vs NO-SUV | SLAM RMS m | 0 | 20 | 0 | +0.3208 | [+0.2385, +0.4031] | 1.25e-07 | 1.91e-06 |
| RAW vs NO-SUV | final m | 0 | 20 | 0 | +0.4668 | [+0.3442, +0.5894] | 1.78e-07 | 1.91e-06 |
| RAW vs NO-SUV | max m | 0 | 20 | 0 | +0.4712 | [+0.3506, +0.5918] | 1.21e-07 | 1.91e-06 |
| RAW vs NO-SUV | along-track final m | 20 | 0 | 0 | -0.5405 | [-0.6570, -0.4240] | 8.43e-09 | 1.91e-06 |
| RAW vs NO-SUV | along-track mean m | 20 | 0 | 0 | -0.2985 | [-0.3627, -0.2342] | 8.29e-09 | 1.91e-06 |
| RAW vs NO-SUV | along-track min m | 20 | 0 | 0 | -0.5017 | [-0.6250, -0.3784] | 6.53e-08 | 1.91e-06 |
| RAW vs NO-SUV | trail ghost-s | 0 | 20 | 0 | +1172.0 | [+1084.2, +1259.9] | 6.89e-17 | 1.91e-06 |
| YOLO-2x120 vs RAW | SLAM RMS m | 20 | 0 | 0 | -0.3223 | [-0.4063, -0.2384] | 1.58e-07 | 1.91e-06 |
| YOLO-2x120 vs RAW | final m | 20 | 0 | 0 | -0.4696 | [-0.5948, -0.3443] | 2.24e-07 | 1.91e-06 |
| YOLO-2x120 vs RAW | max m | 20 | 0 | 0 | -0.4723 | [-0.5951, -0.3494] | 1.53e-07 | 1.91e-06 |
| YOLO-2x120 vs RAW | along-track final m | 0 | 20 | 0 | +0.5448 | [+0.4223, +0.6673] | 1.64e-08 | 1.91e-06 |
| YOLO-2x120 vs RAW | along-track mean m | 0 | 20 | 0 | +0.3013 | [+0.2353, +0.3673] | 1.10e-08 | 1.91e-06 |
| YOLO-2x120 vs RAW | along-track min m | 0 | 20 | 0 | +0.5054 | [+0.3802, +0.6307] | 7.43e-08 | 1.91e-06 |
| YOLO-2x120 vs RAW | trail ghost-s | 20 | 0 | 0 | -1172.0 | [-1259.9, -1084.2] | 6.89e-17 | 1.91e-06 |
| YOLO-2x120 vs ORACLE-B | SLAM RMS m | 0 | 0 | 20 | +0.0000 | [+0.0000, +0.0000] | n/a | n/a |
| YOLO-2x120 vs ORACLE-B | final m | 0 | 0 | 20 | +0.0000 | [+0.0000, +0.0000] | n/a | n/a |
| YOLO-2x120 vs ORACLE-B | max m | 0 | 0 | 20 | +0.0000 | [+0.0000, +0.0000] | n/a | n/a |
| YOLO-2x120 vs ORACLE-B | along-track final m | 0 | 0 | 20 | +0.0000 | [+0.0000, +0.0000] | n/a | n/a |
| YOLO-2x120 vs ORACLE-B | along-track mean m | 0 | 0 | 20 | +0.0000 | [+0.0000, +0.0000] | n/a | n/a |
| YOLO-2x120 vs ORACLE-B | along-track min m | 0 | 0 | 20 | +0.0000 | [+0.0000, +0.0000] | n/a | n/a |
| YOLO-2x120 vs ORACLE-B | trail ghost-s | 0 | 0 | 20 | +0.0 | [+0.0, +0.0] | n/a | n/a |
| ORACLE-B vs NO-SUV | SLAM RMS m | 12 | 8 | 0 | -0.0015 | [-0.0100, +0.0070] | 0.7131 | 0.5706 |
| ORACLE-B vs NO-SUV | final m | 12 | 8 | 0 | -0.0028 | [-0.0169, +0.0114] | 0.6846 | 0.6215 |
| ORACLE-B vs NO-SUV | max m | 9 | 11 | 0 | -0.0011 | [-0.0144, +0.0123] | 0.8690 | 0.9273 |
| ORACLE-B vs NO-SUV | along-track final m | 8 | 12 | 0 | +0.0043 | [-0.0153, +0.0240] | 0.6490 | 0.4749 |
| ORACLE-B vs NO-SUV | along-track mean m | 9 | 11 | 0 | +0.0028 | [-0.0078, +0.0135] | 0.5858 | 0.5217 |
| ORACLE-B vs NO-SUV | along-track min m | 9 | 11 | 0 | +0.0037 | [-0.0094, +0.0168] | 0.5587 | 0.4980 |
| ORACLE-B vs NO-SUV | trail ghost-s | 0 | 0 | 20 | +0.0 | [+0.0, +0.0] | n/a | n/a |
| YOLO-2x120 vs NO-SUV | SLAM RMS m | 12 | 8 | 0 | -0.0015 | [-0.0100, +0.0070] | 0.7131 | 0.5706 |
| YOLO-2x120 vs NO-SUV | final m | 12 | 8 | 0 | -0.0028 | [-0.0169, +0.0114] | 0.6846 | 0.6215 |
| YOLO-2x120 vs NO-SUV | max m | 9 | 11 | 0 | -0.0011 | [-0.0144, +0.0123] | 0.8690 | 0.9273 |
| YOLO-2x120 vs NO-SUV | along-track final m | 8 | 12 | 0 | +0.0043 | [-0.0153, +0.0240] | 0.6490 | 0.4749 |
| YOLO-2x120 vs NO-SUV | along-track mean m | 9 | 11 | 0 | +0.0028 | [-0.0078, +0.0135] | 0.5858 | 0.5217 |
| YOLO-2x120 vs NO-SUV | along-track min m | 9 | 11 | 0 | +0.0037 | [-0.0094, +0.0168] | 0.5587 | 0.4980 |
| YOLO-2x120 vs NO-SUV | trail ghost-s | 0 | 0 | 20 | +0.0 | [+0.0, +0.0] | n/a | n/a |

### Share of ORACLE-B's recovery kept by YOLO-2x120

(RAW − YOLO) / (RAW − ORACLE-B) from the means; 1 = all of perfect removal's gain, 0 = none.

| metric | recovery kept | 95 % range | resamples dropped |
|---|---|---|---|
| SLAM RMS m | 1.000 | [1.000, 1.000] | 0 |
| final m | 1.000 | [1.000, 1.000] | 0 |
| max m | 1.000 | [1.000, 1.000] | 0 |
| along-track final m | 1.000 | [1.000, 1.000] | 0 |
| along-track mean m | 1.000 | [1.000, 1.000] | 0 |
| along-track min m | 1.000 | [1.000, 1.000] | 0 |
| trail ghost-s | 1.000 | [1.000, 1.000] | 0 |

## 6. Masking

Pooled over 20 SUV drives: SUV returns (truth) 76741, masked 75693, correct 75553, wrong 140: share masked 98.45 %, precision 99.82 %. Per seed: share 98.28–98.58 % (mean 98.45), precision 99.81–99.82 % (mean 99.82). Scans with SUV returns: 9565, of them with at least one SUV return masked: 9457.

### Where the unmasked SUV returns are (pooled)

out of view = outside the front camera's ±60° view (bearing from the camera); no box = in view but no YOLO box on that scan's front frame; box = in view with a box: beyond the 0.6 m depth gate behind the nearest masked return (approximate: nearest = nearest masked return of that scan), or outside the box's u-range. Phases: cruise = before the SUV brakes; closing = SUV braking until both stopped; parked = both stopped.

| phase | SUV returns | unmasked (% of SUV returns) | out of view | no box | box, beyond gate | box, outside u-range |
|---|---|---|---|---|---|---|
| all | 76741 | 1188 (1.55 %) | 0 (0.0 %) | 1188 (100.0 %) | 0 (0.0 %) | 0 (0.0 %) |
| cruise | 44016 | 0 (0.00 %) | 0 | 0 | 0 | 0 |
| closing | 12188 | 0 (0.00 %) | 0 | 0 | 0 | 0 |
| parked | 20537 | 1188 (5.78 %) | 0 (0.0 %) | 1188 (100.0 %) | 0 (0.0 %) | 0 (0.0 %) |

## 7. Detector

Seed A, threshold 0.458, FP32, imgsz 1280, every scan-paired frame the masking used. Hit = IoU ≥ 0.5 with the vertex label. Frames excluded from the label set count neither way. The front camera sees the SUV from BEHIND at 1–2 m for the whole drive, a view not in the training set; the rear camera never sees it (negatives only).

Output of `scripts/leadcar_detector_check.py` (verbatim):

```text
seeds [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20]: 18954 frames

| camera | hits | hit rate % | FP on negatives | negative frames | extra FP on positives | lowest correct conf | excluded frames (statuses) | detections on excluded |
|---|---|---|---|---|---|---|---|---|
| front | 9457/9457 | 100.00 | 0 | 0 | 2858 | 0.806 | 20 ({'no_suv_pose': 20}) | 40 |
| rear | 0/0 | n/a | 0 | 9457 | 0 | nan | 20 ({'no_suv_pose': 20}) | 0 |
| both | 9457/9457 | 100.00 | 0 | 9457 | 2858 | 0.806 | 40 ({'no_suv_pose': 40}) | 40 |

hits by range bin (m from camera), hits/labelled
| camera | 0-1.0 | 1.0-1.5 | 1.5-2.0 | 2.0-2.5 | 2.5-4 | 4-6 | 6-8 | 8-10 | 10-... |
|---|---|---|---|---|---|---|---|---|---|
| front | 0/0 | 2383/2383 | 534/534 | 6540/6540 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 |
| rear | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 |

per seed: front hits/labelled, front FP, rear labelled, rear FP on negatives, IoU of front hits min / median, range_m front min..max
  seed 1: front 474/474, FP 147; rear labelled 0, FP 0; IoU min 0.806 median 0.924; range 1.11..2.07 m
  seed 2: front 467/467, FP 146; rear labelled 0, FP 0; IoU min 0.806 median 0.924; range 1.09..2.07 m
  seed 3: front 472/472, FP 130; rear labelled 0, FP 0; IoU min 0.807 median 0.925; range 1.08..2.08 m
  seed 4: front 467/467, FP 147; rear labelled 0, FP 0; IoU min 0.808 median 0.925; range 1.06..2.07 m
  seed 5: front 472/472, FP 219; rear labelled 0, FP 0; IoU min 0.808 median 0.921; range 1.07..2.07 m
  seed 6: front 471/471, FP 155; rear labelled 0, FP 0; IoU min 0.810 median 0.924; range 1.07..2.07 m
  seed 7: front 473/473, FP 131; rear labelled 0, FP 0; IoU min 0.807 median 0.923; range 1.09..2.08 m
  seed 8: front 473/473, FP 123; rear labelled 0, FP 0; IoU min 0.809 median 0.925; range 1.09..2.08 m
  seed 9: front 475/475, FP 127; rear labelled 0, FP 0; IoU min 0.810 median 0.925; range 1.08..2.08 m
  seed 10: front 475/475, FP 128; rear labelled 0, FP 0; IoU min 0.810 median 0.925; range 1.06..2.08 m
  seed 11: front 466/466, FP 134; rear labelled 0, FP 0; IoU min 0.809 median 0.925; range 1.08..2.08 m
  seed 12: front 475/475, FP 155; rear labelled 0, FP 0; IoU min 0.808 median 0.922; range 1.09..2.08 m
  seed 13: front 474/474, FP 146; rear labelled 0, FP 0; IoU min 0.810 median 0.924; range 1.07..2.07 m
  seed 14: front 474/474, FP 144; rear labelled 0, FP 0; IoU min 0.807 median 0.924; range 1.07..2.07 m
  seed 15: front 475/475, FP 148; rear labelled 0, FP 0; IoU min 0.807 median 0.924; range 1.09..2.07 m
  seed 16: front 475/475, FP 116; rear labelled 0, FP 0; IoU min 0.807 median 0.923; range 1.08..2.08 m
  seed 17: front 475/475, FP 128; rear labelled 0, FP 0; IoU min 0.810 median 0.924; range 1.06..2.08 m
  seed 18: front 475/475, FP 146; rear labelled 0, FP 0; IoU min 0.806 median 0.924; range 1.08..2.07 m
  seed 19: front 475/475, FP 145; rear labelled 0, FP 0; IoU min 0.808 median 0.924; range 1.06..2.07 m
  seed 20: front 474/474, FP 143; rear labelled 0, FP 0; IoU min 0.809 median 0.925; range 1.09..2.07 m

view of the SUV in labelled frames: aspect (180 = from behind), per camera: n, min, 5 %, median, max
  front: 9457 frames, 180.0 / 180.0 / 180.0 / 180.0 deg; within 150-180 deg (rear view): 9457
  rear: no labelled frames

missed labelled frames: 0

wrong masked returns per seed (masks & ~ORACLE-B truth): seed 1: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 2: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 3: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 4: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 5: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 6: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 7: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 8: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 9: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 10: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 11: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 12: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 13: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 14: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 15: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 16: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 17: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 18: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 19: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7); seed 20: 7 (side walls 0, end walls 0, parked 0, near SUV 0, other 7)
```

## 8. Plots

PNG, 300 dpi. Representative seed = the seed whose harm (RAW − NO-SUV RMS) is nearest the median: seed 12. Dotted lines: median SUV brake time and ego stop time. Where YOLO-2x120 equals ORACLE-B exactly (section 5), its line lies under the ORACLE-B line.

![SLAM RMS per seed and condition](leadcar_plots_2026-11-06/rms_per_seed.png)

![Signed along-track error over time](leadcar_plots_2026-11-06/along_track_over_time.png)

![SLAM position error over time, representative seed](leadcar_plots_2026-11-06/error_over_time_seed.png)

![Trail cells over time](leadcar_plots_2026-11-06/trail_cells_over_time.png)

## 9. Findings

VERIFIED = measured on this data, with the test named. NOT VERIFIED = an explanation or generalisation this data does not
establish. All statements are about this simulation: one corridor, one lead-car geometry (2.0 m gap, both 0.5 m/s, same
lane), one SUV model, 20 seeds.

**F1. A lead car in the ego's lane makes SLAM localization much worse. VERIFIED.**
RAW − NO-SUV, SLAM RMS: +0.321 m [+0.239, +0.403], worse on 20/20 seeds (Wilcoxon p 1.9e-6, the minimum possible at n = 20;
paired t p 1.3e-7). Mean RMS RAW 0.384 m vs NO-SUV 0.063 m (6.1×). Per seed the harm is +0.155 to +0.668 m (median +0.228).
Final error +0.467 m and max error +0.471 m, both 20/20. This harm is about 5–10 times the head-on harm of the speed study
(+0.033 to +0.062 m).

**F2. SLAM falls BEHIND the truth along the track. VERIFIED.**
Along-track error at the end, RAW −0.555 m [−0.700, −0.411] (−0.26 to −1.19 m per seed), NO-SUV −0.015 m; RAW − NO-SUV
−0.541 m, behind on 20/20 seeds (p 1.9e-6). The sign is the opposite of the head-on studies, where the SUV pushes SLAM ahead.
In the mean curve (section 8) the lag grows steadily while both cars cruise and stops growing once they stand still.

**F3. The harm grows with the number of scans SLAM processes. VERIFIED (correlation); mechanism NOT VERIFIED.**
SLAM processed 86–158 scans per RAW replay. Spearman rank correlation with RAW RMS 0.92 (p 7.5e-9), with the harm
(RAW − NO-SUV) 0.88 (p 3.7e-7). This agrees with the pilot's mechanism check (n = 5): the SUV returns' nearest neighbours in
the matcher's 10-scan buffer were earlier SUV returns in 100 % of cases, and the SUV kept a constant distance from the ego.
A matcher that pairs the SUV with its own earlier position would hold the ego back by a little on every processed scan.
That SLAM Toolbox's matcher actually does this is NOT VERIFIED (no matcher internals logged).

**F4. The pilot result replicates at n = 20. VERIFIED.**
Pilot (n = 5, 2026-11-03, recordings without frames): RAW − NO-SUV +0.330 m on 5/5 seeds, SLAM behind. n = 20 (new recordings
with the paused-start recorder): +0.321 m on 20/20 seeds. Seeds 1–5 of the new recordings: RAW mean 0.411 m (pilot 0.397 m).

**F5. YOLO-2x120 removes the whole harm: its SLAM output is identical to perfect removal on every seed. VERIFIED.**
YOLO-2x120 − RAW: −0.322 m RMS, better on 20/20 (p 1.9e-6). YOLO-2x120 − ORACLE-B: 0.000000 on every seed and every metric
(RMS, final, max, along-track, ghost-seconds); share of ORACLE-B's recovery kept 1.000. YOLO-2x120 − NO-SUV −0.0015 m
[−0.0100, +0.0070], p 0.57: no detectable difference from the drive without the SUV.
Why it is identical (VERIFIED, `leadcar/analysis/yolo_vs_oracle_masks.txt`): the two conditions use different input bags
(different md5), but on all 2250 scans SLAM processed (20 seeds) the YOLO mask equals the ORACLE-B mask return by return.
The masks differ on 128 scans, and SLAM processes none of them: the first scan of each drive, and the last 5–6 scans, which
come after the frame saver stopped (no camera frame, so no box) while the ego is parked.

**F6. The detector finds the SUV seen from behind on every frame, a view outside its training set. VERIFIED (simulation only).**
Front camera: 9457 / 9457 labelled frames hit (IoU ≥ 0.5), SUV aspect 180° (seen exactly from behind) on all, at 1.06–2.08 m
from the camera; IoU of the hits ≥ 0.806 (per-seed medians 0.921–0.925); lowest correct confidence 0.806 (head-on speed study: 0.882).
Rear camera: never sees the SUV; 0 false positives on 9457 negative frames.
The new behaviour is 2858 extra boxes, one each on 2858 of the 9457 positive frames. All are a second, smaller box on the SUV
itself: ≥ 95.2 % of each box lies inside the labelled box and its horizontal extent lies within the label's (± 1 px). IoU
with the label is 0.35–0.73 and confidence 0.46–0.76. By the evaluation's definition they are false positives on positive
frames (the head-on studies had none). Because their u-range lies inside the main box, they cannot change a mask.
The simulated cameras have no motion blur, lighting change or real texture. This says nothing about real footage.

**F7. Masking covers 98.45 % of the SUV's returns at 99.82 % precision. VERIFIED.**
Pooled over 20 drives: 75 553 of 76 741 SUV returns masked, 140 masks wrong (7 per drive). Per seed: 98.28–98.58 % masked,
99.81–99.82 % precise. All 1188 unmasked SUV returns fall in the parked phase, in scans without a front-camera box. Unlike the
head-on scenario (28–30 % unmasked, mostly in the cameras' side gap), the lead car never leaves the front camera's view.
None of the unmasked or wrongly masked returns lies in a scan SLAM processed (F5).

**F8. Without masking the lead car leaves a long ghost trail in the ego's lane. VERIFIED.**
RAW trail ghost-seconds 1172 [1084, 1260] per drive, peak 38 cells, 22.6 cells still in the final map. The real SUV's own
cells (car window, not ghosts) add 184 cell-s. YOLO-2x120, ORACLE-B and NO-SUV: 0 trail cells on every seed.
The pilot showed the trail figure depends on the car-window margin: 750 / 1100 / 1259 cell-s for 0.4 / 0.2 / 0.1 m (n = 5).
This report uses 0.2 m.

**F9. Perfect removal equals the drive without the SUV. VERIFIED.**
ORACLE-B − NO-SUV: RMS −0.0015 m [−0.0100, +0.0070], 12 lower / 8 higher, p 0.57; along-track final +0.004 m, p 0.47. Removing
the SUV's returns from the scan costs nothing measurable.

**F10. What this study does not show. NOT VERIFIED.**
Other gaps, speeds, relative speeds, a lead car that changes lanes, a car that is partly occluded, or real sensors. The 100 %
detection holds for one SUV model at 1–2 m in clean simulated images. The along-track lag needs a lead car that keeps its
distance; whether a car moving relative to the ego (closing or pulling away) produces it is untested.

## 10. Paths to raw data, logs and per-run CSVs

All under `/home/attiahimself/thesis_data/` unless the path starts with `docs/` or `scripts/` (repository `~/ros2_ws`).

| What | Path |
|---|---|
| SUV and NO-SUV drives (bag, frames, launch.log, startup.log, drive_check.txt, extract/, replays) | `leadcar/run/s<seed>_suv/`, `leadcar/run/s<seed>_nosuv/` |
| Discarded drive (stopped mid-recording, not used) | `leadcar/run/s7_nosuv_INCOMPLETE_stopped/` |
| Replays | `<drive>/replay_raw_mu1/`, `replay_yolo_2x120_mu1/`, `replay_oracle_b_mu1/` (SUV drives), `<nosuv drive>/replay_raw_mu1/` |
| Masks and detections | `<suv drive>/extract/masks.npz` (ORACLE-B truth), `masks_yolo_2x120.npz`, `dets_yolo_2x120.csv`; `leadcar/run/yolo_masks.log` |
| Vertex labels | `leadcar/labels/run/s<seed>_suv_camera_front/`, `…_camera_rear/`; `autolabel.log` |
| Recording logs; per-drive late check | `leadcar/run/batch_s1-3.log`, `batch_s4-20.log`, `batch_s7-20.log`; `leadcar/run/late_check.txt` |
| Re-check after the restart | `recorder_fix_2026-11-05/revalidate_2026-11-06.txt` |
| Offline log | `leadcar/run/offline.log` |
| Per-run scores, masks, unmasked locations, series | `leadcar/analysis/per_run.csv`, `masks.csv`, `unmasked.csv`, `series.npz` |
| Detector, per frame; check output | `leadcar/analysis/detector_frames.csv`, `detector_wrong.csv`, `detector_check.txt` |
| Extra boxes; YOLO vs ORACLE-B masks on processed scans | `leadcar/analysis/extra_boxes.txt` (+ `.py`), `yolo_vs_oracle_masks.txt` (+ `.py`) |
| Seeds 1–3 detection check | `leadcar/analysis/detector_s1-3/` |
| Hand-written report sections | `leadcar/analysis/notes/` |
| SLAM parameters; detector weights | `paired/slam_params_mu1.yaml`; `cam2x120/yolo/runs/c2x120_seedA/weights/best.pt` |
| Raw evidence | `docs/thesis_recorder_fix_rerecord_leadcar_2026-11-05.txt` |
| This report and its plots | `docs/thesis_leadcar_n20_report_2026-11-06.md`, `docs/leadcar_plots_2026-11-06/` |
| Scripts | `scripts/leadcar_record.sh`, `leadcar_post_check.sh`, `leadcar_offline.sh`, `leadcar_detector_check.py`, `leadcar_analyze.py`, `leadcar_report.py`, `paired_record.sh`, `stage1_run.sh`, `tf_late_check.py`, `suv_presence_check.py`, `samedir_check.py`, `drift_extract.py`, `drift_masks.py`, `cam_autolabel.py`, `cam_yolo_masks.py`, `speed_detector_eval.py`, `paired_offline.sh`, `paired_layout_offline.sh`, `loc_score.py` |
