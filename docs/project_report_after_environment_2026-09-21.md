# Cross-Modal Dynamic Point Masking — Project Report (work after the simulator was finished)

**Period covered:** 2026-09-16 to 2026-09-20 (state as of 2026-09-21)
**Thesis:** Cross-Modal Dynamic Point Masking for Robust 2D SLAM in Structured Environments
**Platform:** Ubuntu 22.04.5, ROS 2 Humble, Gazebo Harmonic (gz-sim 8.15.0), SLAM Toolbox 2.6.10, OpenCV 4.5.4

This report covers everything done after the simulation environment itself was complete. The environment
(world, both vehicles, 4-LiDAR rig, camera bridging) was already working on 2026-09-01; what follows is
the work that turned it into a measured experiment: making the simulator trustworthy, building the
filter node, making its masking actually effective, and measuring whether it improves SLAM output.

Every claim below has a raw-evidence report in `Validations/`, listed in section 8.

---

## 1. Starting point

On 2026-09-01 the simulator was running but the thesis contribution did not exist:

- Two-way road world, ego vehicle parked or driving, oncoming SUV driving head-on at 0.5 m/s.
- Four 90° `gpu_lidar` sensors merged by `scan_merger` into one 360° `/scan` (a workaround for a
  Gazebo rendering limit where a single wide-FOV LiDAR only returns a ~90° cone).
- Camera bridged to `/image_raw` + `/camera_info`; SLAM Toolbox runnable on the merged scan.
- **`cross_modal_scan_filter` — the actual thesis contribution — was not built.**

Groundwork (spawn poses, camera intrinsics, camera–LiDAR extrinsics, pixel→angle convention) had been
validated a fortnight earlier and was re-verified independently before the build started.

---

## 2. Making the simulator trustworthy (2026-09-16)

Before building anything, several long-standing defects were diagnosed and fixed, because each one
could have corrupted later measurements.

| Problem | Diagnosis | Outcome |
|---|---|---|
| Gazebo survived `ros2 launch` shutdown; every session needed a manual kill | ros_gz_sim runs `ruby $(which gz) sim` through `/bin/sh`; dash catches SIGINT without forwarding it, launch then SIGTERMs the shell and orphans Gazebo | Start `gz sim` directly as launch's own child (`50bd303`). Verified twice: everything exits within 1 s |
| `Failed to create a bridge for topic [/clock]` on every launch | A duplicate `/clock` bridge entry with the invalid lowercase type `rosgraph_msgs/msg/clock` | Removed the broken duplicate (`ad1b029`); the correct entry already did the work |
| RViz crashed at startup with a `libpthread` symbol error | The VS Code snap leaks `GTK_PATH` into shells it spawns; Qt then loads the snap's GTK module, whose RPATH points into `/snap/core20` | **Not a project bug.** It doesn't reproduce from a plain GNOME terminal (verified by running with each terminal's real environment). No launch-file change; documented instead |
| SLAM Toolbox once "froze" for a minute (2026-09-01) | Root-caused from logs: the Gazebo world was reset mid-run, sim time jumped backwards, and SLAM Toolbox 2.6 rejects scans older than its last accepted one | Already fixed earlier by `slam_supervisor`; the diagnosis closed the open question |
| Camera header frame not in TF | The camera sensor has no `<gz_frame_id>`, so it publishes `roboworks/camera_link/my_rgbd_camera`, which TF doesn't contain (the four LiDARs do have the tag) | Confirmed harmless: the filter uses fixed offsets, not TF lookups. Documented |

Two side findings, both recorded: TF contains **two unconnected trees** (a `map` tree and a ~1000 Hz
`roboworks` tree from Gazebo's pose publisher), and **the IMU never publishes** because the world has
no Imu system plugin.

Housekeeping in the same session: the stale `CLAUDE.md` (which still described ROS 2 Jazzy and a 4-way
intersection) was deleted at your instruction, and months of uncommitted thesis work were committed as
**8 feature-separated commits** on top of the upstream template.

---

## 3. Building the filter (2026-09-16)

`cross_modal_scan_filter` (`760b67d`) subscribes `/image_raw`, `/scan` and `/camera_info`, pairs image
and scan with an approximate time synchroniser (slop 0.05 s), finds moving blobs with MOG2 background
subtraction, and republishes a masked scan on `/scan_filtered`. Intrinsics are read live from
`/camera_info` (fx = 554.3827128226441, cx = 320.0 — confirmed exact against the model file).

**Verification against live topics** (`de844ad`) established that the mechanics were right:

- Detection: one connected blob per frame in all 60 evaluated frames (SUV from 6.0 m to 3.1 m), no
  false positives in 487 frames.
- Masking: in all 49 logged frames the masked index range read `inf` and every other index matched
  `/scan` exactly.

It also exposed an important null result: **only 5.3% of the SUV's LiDAR returns were actually
removed**. The mechanics were correct but the effect was negligible, for three measurable reasons:
the 500 px² contour threshold wasn't reached until ~5 m (the LiDAR sees the SUV from 9.8 m), the
uncorrected 0.57 m camera-to-LiDAR offset shifted the mask by a few degrees, and the SUV leaves the
60° camera view at ~2.4 m while the LiDAR still sees it.

A methodological finding from the same session: **start the filter together with the sim**. A node
started while the SUV is already in view learns it into the MOG2 background, which made detection look
much worse than it is.

---

## 4. Making the masking effective (2026-09-16, 2026-09-20)

Two fixes were evaluated against the same ground truth, each on its own.

**Fix A — lower the contour threshold (rejected first time).** Measurement showed every SUV contour
inside LiDAR range is ≥ 38 px², no spurious contour appeared in 487 frames, and the morphological
cleanup floor is 16 px², so 30 px² was chosen. It detected from 10.5 m instead of 5 m and raised
removal at 9–5 m from 0% to 45.6% — **but wrongly removed static wall points rose from 152 to 234**,
so by its own pass criteria it failed and was **not committed**. It was stashed, not deleted.

**Fix B — per-point range-based projection (`e18f3ad`).** Instead of converting a bounding box to an
angular sector, each LiDAR return is now projected into the image using its own measured range:
`u = cx − fx·y_c/x_c`, the algebraic inverse of the validated bearing model, after shifting the point
by the camera's mounting offset. Returns are masked only if they also belong to the nearest depth
cluster in those columns, so a wall behind the obstacle is kept (tolerance 0.8 m, measured: the SUV's
depth spread is ≤ 0.38 m and the nearest static return behind it is ≥ 1.31 m away).

The formula was verified standalone before touching the node: 17 of 18 known SUV returns project
inside the SUV's outline segmented from the camera image, versus 7 of 18 for the old model.

**Result:** wrongly removed static points went **152 → 0**, and removal at 4–2 m went 28.2% → 55.0%.

**Fix A, revisited (`87c073f`).** With the parallax fixed, the 30 px² threshold no longer corrupted
static points, so it was re-verified as the committed default and committed on 2026-09-20.

**Filter effectiveness now** (odometry ground truth, full approach):

| Distance | SUV returns removed | Static points wrongly removed |
|---|---|---|
| 9–5 m | 63.3% | 0 |
| 4–2 m | 56.4% | 0 |
| under 2 m | 0% (outside the 60° camera view) | 0 |
| **All** | **19.6%** | **0** |

---

## 5. The headline experiment: raw SLAM vs filtered SLAM (2026-09-20)

**A constraint shapes this experiment.** MOG2 assumes a static camera, so the ego vehicle must stay
parked while the SUV drives past. Consequently *localization drift along a driven path cannot be
measured yet*; what is measured instead is whether the moving obstacle corrupts a stationary robot's
pose estimate. SLAM Toolbox also needed its travel thresholds set to zero (identically in both
conditions) so that a stationary robot processes scans at all.

The comparison was run first once, then repeated as **5 raw/filtered pairs plus a control pair**, with
runs interleaved so each pair executed back-to-back.

**Ghost map cells in the SUV's lane (static structure excluded), camera-visible zone:**

| Pair | Raw | Filtered | Reduction |
|---|---|---|---|
| t1 | 68 | 19 | 72.1% |
| t2 | 64 | 18 | 71.9% |
| t3 | 68 | 25 | 63.2% |
| t4 | 73 | 18 | 75.3% |
| t5 | 65 | 18 | 72.3% |
| **mean ± sd** | **67.6 ± 3.5** | **19.6 ± 3.1** | **71.0%** |

- **The effect is consistent:** all 5 pairs reduced, and the distributions do not overlap (raw minimum
  64 versus filtered maximum 25). The earlier single run (66.2%) was typical.
- **Localization: no difference, no drift.** In all 10 runs the parked robot's pose estimate moved
  0.02–0.04 m total with 0.0000° heading change — below one map cell. This scenario cannot show a
  localization benefit, and none is claimed.
- **Map coverage cost:** filtered maps are consistently sparser (occupied cells 358.6 → 296.6, unknown
  6583.4 → 7010.8 on the means), because masked returns are published as `inf` and therefore trace no
  free-space ray. Static features remain present in every run.
- **Statistics are descriptive.** n = 5 pairs, one scenario, one machine. The paired t-test gives
  p < 0.0001 but assumes normality on five points; Wilcoxon gives p = 0.0625, the floor at n = 5.

Two outliers (`t4_raw` 73, `t3_filtered` 25) were flagged, investigated and **kept**: ghost count
correlates with run duration at +0.97 in both conditions and these were the longest runs in their
condition. Excluding them would only make the effect look larger.

---

## 6. What can and cannot be claimed

**Supported by evidence:**
1. The filter removes moving-obstacle LiDAR returns without removing static structure (19.6% of SUV
   returns overall, 0 static points wrongly removed).
2. Filtering measurably reduces ghost points in the SLAM map: 71% fewer in the camera-visible zone,
   consistently across 5 paired trials with no distributional overlap.
3. Static map features survive filtering; the cost is slightly sparser coverage.

**Not supported (yet):**
1. Any localization or drift improvement. The parked-ego scenario produces no drift in either
   condition, so the metric is untestable here.
2. Statistical significance in a formal sense: n = 5 pairs, single scenario.
3. Anything about a moving ego, other obstacle types, sensor noise, or real hardware.

---

## 7. Known limitations and operational notes

- **Static camera required.** MOG2 breaks if the ego moves; ego-motion compensation is the prerequisite
  for the drift experiment.
- **Camera field of view.** The SUV leaves the 60° view at ~2.4 m while the 360° LiDAR still sees it,
  so those returns can never be masked by a camera-driven method.
- **Box-edge leakage.** SUV returns just outside a partial MOG2 bounding box are kept, mostly at long
  range. A small box margin is untested.
- **Ghost counts scale with run duration** (+0.97 correlation). Future comparisons should fix the
  duration or normalise by it.
- **Harness pitfalls that cost real runs:** `ros2 run` does not forward SIGINT (orphaned nodes once
  contaminated three runs), `map_saver_cli` intermittently fails, and a recorder that only writes on
  shutdown loses whole runs. All three are documented with fixes in the reports.

---

## 8. Where everything lives

**Package code** — `~/ros2_ws/src/robotverseny_gazebo24` (origin is the upstream robotverseny repo, so
nothing is pushed there):

| Commit | Purpose |
|---|---|
| `67f0efc` … `a0d5229` | 8 commits: prior thesis work split by feature (upstream cleanup, Harmonic port, Gazebo paths, road world + SUV + drivers, 4-LiDAR rig + scan_merger, camera bridge + RViz, slam_supervisor) |
| `50bd303` | Gazebo exits with launch |
| `ad1b029` | Removed the broken `/clock` bridge entry |
| `760b67d` | `cross_modal_scan_filter` node |
| `de844ad` | Detection and masking verified against live topics |
| `e18f3ad` | Per-point range-based projection replaces angular sectors |
| `87c073f` | Contour threshold lowered to 30 px² |

**Records** — `~/ros2_ws` repo (`docs/` and `Validations/`), 7 commits:

| File | Contents |
|---|---|
| `Validations/camera_intrinsics_check_2026-09-16.txt` | Live intrinsics vs the model file (exact match) |
| `Validations/camera_frame_tf_check_2026-09-16.txt` | Camera frame missing from TF; two TF trees; IMU silent |
| `Validations/cross_modal_scan_filter_build_2026-09-16.txt` | Build + first verification, including the 5.3% null result |
| `Validations/masking_effectiveness_fixes_2026-09-16.txt` | Fix A (rejected) and Fix B (committed), with the standalone projection check |
| `Validations/slam_raw_vs_filtered_2026-09-20.txt` | The single-run headline experiment |
| `Validations/slam_repeated_trials_2026-09-20.txt` | 5 pairs + control pair, statistics, outlier analysis |
| `Validations/slam_comparison_2026-09-20_*.pgm/.yaml/.png` | The saved maps and the comparison figure |
| `docs/thesis_session_log_2026-09-16.md`, `…-09-20.md` | Dated status logs |

Note: the GitHub export `thesis-slam-simulation` is **stale** — it contains nothing since 2026-08-04.

---

## 9. Next steps

1. **Ego-motion compensation in the detector** (homography-based frame differencing, or a detector that
   tolerates a moving camera). This unlocks the moving-ego run where localization drift can finally be
   measured — the one headline metric still missing.
2. **More trials and more scenarios** before any formal significance claim; consider normalising ghost
   counts by scenario duration.
3. **Consider publishing masked returns as `range_max`** rather than `inf`, so free-space ray tracing
   is preserved, if the sparser map matters for the thesis.
4. **Sync the GitHub export** when you want it current.
