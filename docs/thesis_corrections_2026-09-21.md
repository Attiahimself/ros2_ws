# Corrections — 2026-09-21

Corrections to claims made in the 100° camera-FOV report of the same day. The original documents are
left exactly as written; nothing below rewrites them. Each correction names the file and line it
applies to, and every number quoted here is reproduced from raw output in
`docs/thesis_state_dump_2026-09-21.txt`, SECTION 2.

Affected documents:

- `Validations/camera_fov_100deg_experiment_2026-09-21.txt` (lines 12, 122, 211–215, 282)
- `docs/thesis_session_log_2026-09-21.md` (lines 22, 34–37)

---

## Correction 1 — "geometry predicts 1.34 m and it matches" is wrong

**What was written** (`camera_fov_100deg_experiment_2026-09-21.txt:211-213`): *"The last frame in which
the SUV is still detected moves from d = 2.43 m to d = 1.07 m, i.e. by 1.36 m … The geometric
prediction for a 100 deg FOV is 1.6/tan(50 deg) = 1.34 m, which the measurement matches."*

**Why it is wrong.** 1.34 m is the predicted *blind-spot distance*; the measured blind-spot distance is
1.07 m. Those are the same quantity and they differ by 0.27 m, so "it matches" is not supportable. The
same model overshoots at 60° as well — predicted 2.77 m, measured 2.43 m — which the report never
mentions. The prediction was compared against the wrong measurement.

**The quantity that is actually comparable is the shift:**

| | predicted | measured |
|---|---|---|
| blind spot, 60° | 1.6/tan(30°) = **2.772 m** | 2.43 m |
| blind spot, 100° | 1.6/tan(50°) = **1.343 m** | 1.07 m |
| **shift** | **1.429 m** | **1.360 m** |

The shift agrees to 0.069 m. The absolute distances do not, at either FOV.

**Why the model overshoots the absolute distance at both FOVs.** The three candidate explanations were
checked against the raw data:

1. *Camera offset (0.57 m)* — **not the cause; already accounted for.** The distance `d` in every
   census is measured from the camera, not the ego origin: the camera sits at world
   x = −9.0 + 0.57 = −8.43, and the census computes `d = 17.43 − s` from the SUV's odometry.
2. *Bounding-box edge vs centroid* — **this is the cause.** `1.6/tan(hfov/2)` is the range at which the
   SUV's *centre* leaves the field of view, but "last detection" is the last frame whose contour still
   clears the area threshold, and that contour is the part of the body still inside the frame. In both
   runs the last contour is pinned against the left image edge:
   - 60°: `last SUV contour: frame 312 d=2.43 m area 50.5 bbox x=0 w=5`
     (`Validations/masking_effectiveness_fixes_2026-09-16.txt:112`)
   - 100°: `last SUV contour: frame 332 d=1.07 m area 30.5 bbox x=0 w=4`
     (`Validations/camera_fov_100deg_experiment_2026-09-21.txt:95`)

   `x = 0` in both cases: the vehicle is clipped by the image border, so what is being detected is its
   trailing extent, which stays in view after the centre has left.
3. *SUV half-width and half-length* — the size that makes the correction. From the mesh
   (`crossing_vehicle/meshes/suv.obj`, 817 vertices, `<scale>0.005</scale>`, visual yaw −π/2): body
   extents **0.4183 m long × 0.2170 m wide**. The SUV travels along the depth axis, so its length lies
   in depth and its width laterally.

   | | 60° | 100° |
   |---|---|---|
   | centre only, 1.6/tan(hfov/2) | 2.772 m | 1.343 m |
   | near-side edge, (1.6 − 0.1085)/tan(hfov/2) | 2.584 m | 1.252 m |
   | minus half-length in depth (0.2092 m) | **2.375 m** | **1.043 m** |
   | measured | 2.43 m | 1.07 m |
   | residual | −0.055 m | −0.027 m |

   With the body's extent included, the model reproduces both measurements to within 6 cm — about one
   LiDAR angular step's worth of positional slack at these ranges. The centre-only form of the model
   overshoots by roughly a quarter of the vehicle's diagonal extent, at every FOV.

**Corrected statement:** the geometric model predicts the *change* in blind spot (1.43 m predicted vs
1.36 m measured); it does not predict the absolute blind-spot distance unless the vehicle's half-width
and half-length are included, at which point it agrees at both FOVs to within 0.06 m.

---

## Correction 2 — "about 4 m of approach where the LiDAR sees it and the filter doesn't" is wrong

**What was written** (`camera_fov_100deg_experiment_2026-09-21.txt:214-215`, repeated in
`thesis_session_log_2026-09-21.md:34-37`): *"The LiDAR sees the SUV from 9.78 m, so with 100 deg there
are roughly 4 m of approach where the LiDAR sees the obstacle and the camera cannot flag it."*

**The arithmetic:** LiDAR first contact 9.78 m, first camera detection at 100° 7.67 m →
**9.78 − 7.67 = 2.11 m**, not ~4 m.

**Where the 4 m came from:** it is the change in *first-detection range* between the two FOVs —
11.68 m (60°) − 7.67 m (100°) = **4.01 m**. That is a real number, but it describes how much earlier
the 60° camera starts detecting, not the length of the LiDAR-only gap.

**Corrected statement:** at 100° there are **2.11 m** of approach in which the LiDAR sees the SUV and
the camera cannot flag it; the 100° camera's first detection comes **4.01 m** later than the 60°
camera's. (Effective masking begins later than first detection in both cases — the 9–5 m bucket falls
to 16.3% — but that is a separate, already-reported measurement.)

---

## Correction 3 — the comparison confounds two changes, and is one run per configuration

The 60° and 100° configurations were **not** compared with a single variable changed:

| | 60° baseline | 100° experiment |
|---|---|---|
| `horizontal_fov` | 1.047 rad | 1.745 rad |
| `min_contour_area` | 30 px² | **35 px²** |
| runs behind the effectiveness numbers | 1 | 1 |

The threshold was raised because the pixel scale changed (an object covers ~0.235× the area at 100°),
so the two changes are not independent — but they were still applied together, and the effectiveness
table therefore measures *FOV + threshold*, not FOV alone. Part of the far-field collapse
(9–5 m: 63.3% → 16.3%) is attributable to the higher threshold rather than the FOV, and the report does
not separate the two.

There is also **one run per configuration**. Every other headline claim in this project rests on
repeated, interleaved pairs (the ghost-cell result: 5 pairs, `Validations/slam_repeated_trials_2026-09-20.txt`).
The FOV numbers do not have that backing: single-run spreads are unquantified, and the run-to-run
variability is known to be non-zero — the two 100° runs alone disagreed on the largest spurious contour
(32 px² vs 40 px²), which is exactly the quantity that decided the threshold.

**Limitation as it should be stated:** the 60°-vs-100° comparison is a single-run, two-variable
comparison (FOV and detection threshold changed together). It is strong enough to support the decision
not to adopt 100° — the failure modes it exposed are qualitative (no detection at all at 9.78 m,
first false positives, wrongly removed static points) — but its per-bucket percentages should not be
quoted as measurements of the FOV's effect on its own, and no ghost-cell/SLAM comparison was run at
100° at all.
