# Thesis SLAM Simulation — Session Log (2026-09-21)

Continues `thesis_session_log_2026-09-20.md`. One experiment this session: widening the camera's
horizontal FOV from 60° to 100° to attack the under-2 m blind spot. **Result: not committed.** Full
evidence: `Validations/camera_fov_100deg_experiment_2026-09-21.txt`.

## What was tested

`<horizontal_fov>` 1.047 rad (60°) → 1.745 rad (100°) in `model.sdf`, with the intrinsics and bearing
model re-verified from scratch (the FOV change invalidates the old fx/cx validation) and the detection
threshold recalibrated for the new pixel scale.

## Before / after

| Quantity | 60° (committed, `87c073f`) | 100° (this experiment) |
|---|---|---|
| fx (live, `/camera_info`) | 554.3827128226441 | 268.6016662897976 (matches theory to 2e-14%) |
| Pixels per degree | 10.67 | 6.40 |
| Object pixel area at a given range | 1.0× | ~0.235× |
| First SUV detection | 11.68 m | **7.67 m** |
| Detection at 9.78 m (LiDAR first contact) | ≥ 38 px² | **none** (47 frames with no contour) |
| Blind spot (last frame SUV detected) | 2.43 m | **1.07 m** (−1.36 m) |
| Spurious contours per run | 0 in 487 frames | **5** (28–40 px²) |
| `min_contour_area` | 30 px² | 35 px² (see caveat below) |
| SUV returns removed, 9–5 m | **63.3%** | 16.3% |
| SUV returns removed, 4–2 m | 56.4% | **84.1%** |
| SUV returns removed, under 2 m | 0.0% | **8.9%** (1–2 m band: 78.5%) |
| SUV returns removed, all | 19.6% | 24.7% |
| Static points wrongly removed | **0** | **12** |
| Masking precision (masked points that were really the SUV) | — | 97.2% |

## Why it wasn't committed

1. **The far field collapses.** The LiDAR sees the SUV from 9.78 m, but at 100° the camera detects
   nothing until 7.67 m, and masking only becomes effective around 5 m. That leaves ~4 m of approach
   where the obstacle is visible to the LiDAR and invisible to the filter — the 9–5 m bucket drops
   from 63.3% to 16.3%.
2. **First false positives in the project.** 5 spurious MOG2 contours (28–40 px²) appear in the near
   field, where 60° had exactly zero in 487 frames. They are trailing artifacts from a fast, close
   object uncovering background.
3. **The threshold method breaks.** It requires a value below the smallest real SUV contour (16 px²)
   and above the largest spurious one (32–40 px²) — those bounds cross, so no threshold separates
   them. 35 px² was chosen as the false-positive-free option, and a 40 px² spurious contour still
   cleared it.
4. **12 static points wrongly removed** (was 0), all on parked box 1, in exactly the frames with
   spurious contours.

**Resolution itself is not the problem.** One camera pixel spans 0.2133° at 100° while the LiDAR step
is 0.8036°, so the camera is still 3.77 scan steps finer than the scan; bounding-box quantisation
isn't the limiting factor at either FOV.

## State

The change is preserved in `git stash` (`stash@{0}`) and the working tree plus installed model are back
at the verified 60° configuration. To revisit:

```bash
git -C ~/ros2_ws/src/robotverseny_gazebo24 stash apply stash@{0}
colcon build --symlink-install --packages-select robotverseny_description
```

## If this is worth another attempt

The experiment isolates what blocks a wider FOV, and neither cause is the FOV itself:

1. **Detection floor:** the 5×5 morphological opening erases anything under ~16 px², which is what the
   SUV scales to at long range under 100°. A 3×3 kernel or an upsampled ROI would recover far-field
   detection.
2. **Near-field artifacts:** a temporal consistency check (blob must persist N frames) would remove
   the spurious contours.
3. Only then would an FOV comparison be fair. A middle value (75–80°) is untested and might move the
   blind spot to ~1.8–2.0 m while keeping most far-field detection.

Not measured: whether the near-field gain changes the headline ghost-cell result. That needs a
raw-vs-filtered SLAM comparison at 100°, which was not run.
