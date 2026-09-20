# Thesis SLAM Simulation — Session Log and Project Status (2026-09-20)

Continues `thesis_session_log_2026-09-16.md`. Only the changes since then are described here; the
platform, world, LiDAR rig and SLAM setup sections of the 09-16 log still hold. Evidence for every
number below is in the dated reports under `Validations/`.

## Status

| Area | State |
|---|---|
| cross_modal_scan_filter | **Complete for the stationary-ego scenario.** Per-point range-based projection, `min_contour_area` = **30 px² (now the committed default)**, `depth_tolerance` = 0.8 m. Removes 19.6% of all SUV LiDAR returns over a full approach, 63.3% at 9–5 m, with **0 static points wrongly removed** |
| Raw vs filtered SLAM comparison | **Done (headline experiment).** Ghost map cells 68 → 23 (66.2% fewer); 65 → 19 (70.8% fewer) where the SUV is in camera view. No localization difference: neither run drifts |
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
