# Thesis SLAM Simulation — Session Log and Project Status (2026-09-20)

Continues `thesis_session_log_2026-09-16.md`. Only the changes since then are described here; the
platform, world, LiDAR rig and SLAM setup sections of the 09-16 log still hold. Evidence for every
number below is in the dated reports under `Validations/`.

## Status

| Area | State |
|---|---|
| cross_modal_scan_filter | **Complete for the stationary-ego scenario.** Per-point range-based projection, `min_contour_area` = **30 px² (now the committed default)**, `depth_tolerance` = 0.8 m. Removes 19.6% of all SUV LiDAR returns over a full approach, 63.3% at 9–5 m, with **0 static points wrongly removed** |
| Raw vs filtered SLAM comparison | **Done and repeated (5 pairs + 1 control pair).** Ghost cells in the camera-visible zone: raw 67.6 ± 3.5, filtered 19.6 ± 3.1, **71.0% fewer**, reduction in all 5 pairs, distributions do not overlap. No localization difference in any of the 10 runs |
| Moving-ego scenario | Not possible yet — MOG2 needs a static camera |

## Committed contour area threshold: 30 px²

`87c073f`. The 500 px² threshold only engaged at ~5 m while the LiDAR sees the SUV from 9.78 m. 30 px²
sits 21% below the smallest SUV contour inside LiDAR range (38 px²) and above an isolated 6×6 speck
(25 px²). It was rejected once before under angular-sector masking (it made static-point removal worse,
152 → 234); with per-point projection that cause is gone.

Fresh verification with 30 as the committed default (not an override), odometry ground truth,
common coverage d ≥ −1.8 m:

| Bucket | Removed / SUV returns | Removal | Static points wrongly removed |
|---|---|---|---|
| 9–5 m | 145/229 | 63.3% | 0 |
| 4–2 m | 190/337 | 56.4% | 0 |
| < 2 m | 0/1141 | 0.0% | 0 (camera FOV limit) |
| All | 335/1707 | 19.6% | 0 |

Contour census: 180 contours, all the SUV, 0 spurious.

## Headline experiment: raw SLAM vs filtered SLAM

Full evidence: `Validations/slam_raw_vs_filtered_2026-09-20.txt`. Maps:
`Validations/slam_comparison_2026-09-20_{raw,filtered}.pgm/.yaml` and `..._maps.png`.

**Scenario constraint:** MOG2 assumes a static camera, so both runs use `ego_move:=false`; the ego stays
parked at (−9, −0.8) while the SUV drives past. A driven trajectory would break detection. SLAM Toolbox
needed `minimum_travel_distance`/`heading` = 0 to process scans from a stationary robot — applied
identically to both runs, everything else from the project's `slam_params.yaml`.

**Determinism:** both drivers publish a constant 0.5 m/s Twist on a fixed timer, with no RNG; the only
noise block in the models belongs to the IMU, which never publishes. Spawn poses are fixed. Timing is
not bit-identical (3 s wall-clock start, varying real-time factor), so each run records its own ground
truth. Measured agreement: SUV distance at matching sim times differs by at most 0.081 m.

| Metric | Raw | Filtered | Reading |
|---|---|---|---|
| Ghost cells in the SUV lane (static structure excluded) | 68 | **23** | 66.2% fewer |
| — where the SUV is inside the camera view | 65 | **19** | 70.8% fewer |
| — where the SUV is outside the camera view | 3 | 4 | unchanged, as expected |
| SLAM pose movement of the stationary ego (total) | 0.030 m | 0.020 m | both below one 0.05 m cell: no drift in either run |
| Heading change | 0.0000° | 0.0000° | — |
| Occupied / free / unknown cells | 353 / 7583 / 6603 | 293 / 7243 / 7070 | filtered map slightly sparser |
| Static features (N wall, S wall, W wall, box1, box2) | 83, 87, 104, 16, 7 | 75, 83, 104, 13, 7 | comparable; features intact |

**Plain conclusion:** the filter measurably reduces ghost points in the map, which is the thesis claim
it was built to support. It shows **no** localization benefit here, and cannot: a parked robot with a
good view of static features doesn't drift in either run. The filtered map is slightly sparser because
masked returns are published as inf and contribute no ray, so free space is traced slightly less.
Boxes 3 and 4 are missing from both maps (12 m and 16 m away, beyond the 10 m LiDAR range). One run per
condition, so these are single samples, not statistics.

## Repeated trials (5 pairs + 1 control pair)

Full evidence: `Validations/slam_repeated_trials_2026-09-20.txt`. Runs were interleaved
(t1_raw, t1_filtered, t2_raw, …) so each pair ran back-to-back; leftover-process checks were taken
before and after every attempt and all came back clean.

**Ghost cells, camera-visible zone (the headline metric)**

| Pair | Raw | Filtered | Reduction |
|---|---|---|---|
| t1 | 68 | 19 | 72.1% |
| t2 | 64 | 18 | 71.9% |
| t3 | 68 | 25 | 63.2% |
| t4 | 73 | 18 | 75.3% |
| t5 | 65 | 18 | 72.3% |
| **mean ± sd** | **67.6 ± 3.5** | **19.6 ± 3.1** | **71.0% (difference of means), per-pair mean 71.0% ± 4.5%** |
| t6 (control pair, fixed recorder) | 73 | 20 | 72.6% |

- **Every pair shows a reduction, and the distributions don't overlap** (raw min 64 vs filtered max 25). The earlier single run (66.2%) was typical, not a lucky draw.
- **Pose stability:** 0.020–0.040 m (raw) and 0.020–0.030 m (filtered) total movement of a robot that never moves; 0.0000° heading change in all 10 runs. No drift either way, so still no localization claim.
- **Map cells (means):** occupied 358.6 → 296.6, free 7583.6 → 7218.2, unknown 6583.4 → 7010.8. Static features close: N wall 82.2 → 77.8, S wall 90.2 → 84.0, W wall 104.2 → 102.6, box1 16.0 → 14.2, box2 7.0 → 7.0.
- **Outliers:** `t4_raw` (73) and `t3_filtered` (25) were flagged and **kept**. Ghost count correlates with run duration at +0.97 in both conditions, and those are the longest runs in their condition. Excluding t3 would only raise the effect (72.9%).
- **Statistics:** descriptive, not formal. Paired t-test t = 24.0, p < 0.0001 (normality assumed on 5 points); Wilcoxon p = 0.0625, which is the floor at n = 5. The effect is large (mean difference 48 cells, sd 4.5) and consistent, in one scenario.

**Harness failures during the batch** (measurement only, not the sim or the filter): `map_saver_cli`
intermittently fails ("Failed to spin map subscription"), and the recorder v1 crashed on an rclpy
take-message error, losing whole runs because it only wrote on SIGINT. Fixes: the recorder now writes
incrementally and tolerates that error, and the completeness check no longer requires `map.yaml`.
`t5_filtered` was re-run, and the `t6` control pair confirms the recorder version doesn't shift the
metric. 9 of 21 attempts were discarded; all discarded runs are preserved for audit. No dirty
leftover check occurred, and no completed run was excluded.

## Commits this session
`~/ros2_ws/src/robotverseny_gazebo24`:
- `87c073f`: fix: lower committed contour area threshold to 30px^2 based on measured SUV contour sizes

`~/ros2_ws` (docs/ and Validations/): this log plus the raw-vs-filtered report, the two saved maps and
the comparison figure.

## Next steps
1. **Ego-motion compensation** in the detector (frame differencing with homography, or swapping MOG2
   for a detector that tolerates a moving camera). That's the prerequisite for a moving-ego run, where
   localization drift can actually be measured — the metric this experiment could not exercise.
2. Repeat the comparison a few times per condition so the ghost-cell numbers become a statistic.
3. Consider publishing masked returns as `range_max` instead of `inf` so free-space ray tracing is
   preserved, if the sparser map matters.
4. The GitHub export `thesis-slam-simulation` is still stale (it has none of the work since 2026-08-04).
