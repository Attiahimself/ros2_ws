# Cross-Modal Masking — Environment Validation Log (2026-09-01)

Scope: everything checked/confirmed before writing the `cross_modal_scan_filter` node.
Scenario under test: ego stationary, oncoming SUV approaching head-on on `two_way_road_world.sdf`.

---

## 1. Platform (confirmed, supersedes earlier notes)

- Ubuntu 22.04 (Jammy), ROS2 Humble, Gazebo Harmonic
- Workspace: `~/ros2_ws`, package `robotverseny_gazebo24`
- World: `two_way_road_world.sdf` (single straight two-way road, replaces earlier 4-way intersection)
- Ego auto-driver (`ego_vehicle_driver.py`) disabled for this test (`ego_move:=false`) — ego held stationary
  at spawn pose so the camera frame is static (no ego-motion compensation needed for detection later)

**Status: CONFIRMED**

---

## 2. Vehicle spawn poses

From `two_way_road_world.sdf`, cross-checked against live `/odom_combined` while stationary:

| Vehicle | x | y | z | yaw | Notes |
|---|---|---|---|---|---|
| Ego (`roboworks`) | -9.0 | -0.8 | 0.0625 | 0 rad (0°) | Heading +X. Live `/odom_combined` matched to float precision: `x=-9.000000000473937, y=-0.7999999999297864` |
| Crossing/oncoming (`crossing_vehicle`) | 9.0 | 0.8 | 0.0625 | 3.14159 rad (≈180°) | Heading -X, i.e. facing back toward ego (oncoming lane) |

Computed true bearing of SUV from ego at spawn:
```
dx = 9.0 - (-9.0) = 18.0
dy = 0.8 - (-0.8) = 1.6
theta_true = atan2(dy, dx) - yaw_ego = atan2(1.6, 18.0) - 0 ≈ 5.08°
```
Expected: SUV should appear ~5° off dead-center of the camera FOV at spawn — a small, easy-to-eyeball
sanity number for the still-pending Step 3 image cross-check.

**Status: CONFIRMED (poses only — Step 3 image-vs-bearing cross-check still PENDING, see §6)**

**Open item flagged, not yet resolved:** `crossing_vehicle_driver.py` commands `twist.linear.x = +0.5`.
Whether this is correct (body-frame command, forward relative to the SUV's own spawned yaw=π, which
correctly resolves to world-frame -X motion toward the ego) or a sign bug has **not been behaviorally
verified** — only reasoned about. Confirm by observation: does the SUV actually converge toward the ego
or diverge, once driving is re-enabled for a live test?

---

## 3. Camera — sensor config and intrinsics

- Sensor: `rgbd_camera` named `my_rgbd_camera`, `model.sdf:322`, mounted on `camera_link`
- Mount pose relative to `base_link`: `(0.57, 0, 0.07)`, rpy `(0, 0, 0)` — fixed joint
- `horizontal_fov = 1.047 rad` (60°), resolution `640x480`
- RGB-D sensor, but only `/image_raw` and `/camera_info` are bridged GZ→ROS (no depth topic exposed)
- Bridge config: `robotverseny_bridge.yaml`

**Intrinsics — hand calculation vs. live `/camera_info`, exact match to full float precision:**

| Param | Computed (fx=fy=width/(2·tan(hfov/2))) | Published (`/camera_info`) |
|---|---|---|
| fx | 554.3827128226441 | 554.3827128226441 |
| fy | 554.3827128226441 | 554.3827128226441 |
| cx | 320.0 | 320.0 |
| cy | 240.0 | 240.0 |

Additional confirmed: `D = [0,0,0,0,0]` (zero distortion, expected for synthetic sensor), `R` = identity,
`P` = `K` with a zero fourth column (monocular, no stereo baseline).

**Status: CONFIRMED** — intrinsics are exact, standard pinhole, no calibration step needed before using
them directly in the image → angular-sector projection.

---

## 4. Camera–LiDAR extrinsics

Both camera and merged-LiDAR frame are fixed joints off `base_link`, so this is direct subtraction with
no runtime TF lookup needed for a first version:

- `camera_link`: `(0.57, 0, 0.07)`, rpy `(0, 0, 0)`
- `laser` (merged-scan frame, output of `scan_merger.py`): `(0, 0, 0)` — same origin as `base_link`
- **Result: yaw offset between camera and LiDAR frame = 0.** A pixel's angle relative to the camera's
  optical axis is directly usable as the LiDAR-frame angle — no rotational correction term needed.
- **Translation offset: 0.57 m forward, 0 lateral.** Not corrected for in the v1 design (documented
  simplification, not a bug) — parallax error grows as the object gets close to the vehicle; negligible
  at range on a 20 m road.

Individual per-sensor mounts used inside `scan_merger.py`'s `MOUNTS` dict, confirmed to match the SDF
poses exactly:

| Sensor | dx | dy | z | yaw |
|---|---|---|---|---|
| front | 0.42 | 0 | 0.05 | 0 |
| rear | -0.08 | 0 | 0.05 | π |
| left | 0.176 | 0.18 | 0.05 | π/2 |
| right | 0.176 | -0.18 | 0.05 | -π/2 |

**Status: CONFIRMED** — no calibration or TF extraction needed; extrinsics are known exactly from the SDF.

---

## 5. LiDAR — `/scan` topic sanity (ground-scan artifact check)

**Background:** an earlier note flagged a possible "LiDAR scans the ground" artifact at low mount height
(`z=0.05`), from before the 4-way-rig redesign. Needed re-verification against the *current* rig and world.

**Static/structural reasoning (not sufficient alone, but supports the live result):**
- Each `gpu_lidar` configured `<vertical><samples>1</samples><min_angle>0.0</min_angle><max_angle>0.0</max_angle></vertical>`
  — single horizontal plane, zero vertical divergence, no beam spread that could dip into the ground.
- All four `lidar_link_*` poses have zero roll/pitch — sensor plane isn't tilted toward the ground.

**Live probe:** ran the `/scan` probe script (subscribes `/scan`, logs range at every 15° sample) with
only static walls in view.

**Status: CONFIRMED CLEAN** — live probe run and validated by user; no ground-hit or `range_max`-clipped
garbage found at sampled angles. `/scan` is trustworthy for the masking work.

---

## 6. Ground-truth pose feed for the SUV (validation-only shortcut, not part of final pipeline)

**Investigation:** `crossing_vehicle` has no dedicated `PosePublisher` topic (only `roboworks` does).
Ground truth instead comes from the `AckermannSteering` plugin's own odometry output
(`odom_publish_frequency` param), published gz-side as `gz.msgs.Odometry` on
`/model/crossing_vehicle/odometry` — not previously bridged to ROS.

**Changes made:**
- `odom_publish_frequency`: bumped from 1 → 30 Hz (matching camera rate; at 0.5 m/s and 1 Hz, ground
  truth could have been up to ~0.5 m stale relative to a compared camera frame — enough to corrupt the
  angle cross-check with timing error rather than geometry error).
- Added bridge entry to `robotverseny_bridge.yaml`:
  ```yaml
  - ros_topic_name: "/crossing_vehicle/odom"
    gz_topic_name: "/model/crossing_vehicle/odometry"
    ros_type_name: "nav_msgs/msg/Odometry"
    gz_type_name: "gz.msgs.Odometry"
    direction: GZ_TO_ROS
  ```

**Status: CONFIRMED LIVE** — `/crossing_vehicle/odom` verified running at the expected ~30 Hz via
`ros2 topic hz`, and one `--once` echo confirmed sane values.

**Note:** this topic is a validation-only shortcut, to be removed/ignored once real camera-based detection
replaces the ground-truth comparison in the final `cross_modal_scan_filter` node.

---

## 7. STILL PENDING — not yet done

- **Step 3: image-vs-bearing cross-check.** Need one synchronized snapshot: `/crossing_vehicle/odom`
  position + a saved `/image_raw` frame at the same sim instant + pixel `x_min`/`x_max` read off that
  frame for the visible SUV. Compute `theta_true` from odom (per §2 formula) and `theta_cam` from pixels
  (per §3 intrinsics), and confirm they agree within a couple degrees. **This has not been done yet** —
  poses and intrinsics are validated independently, but the full chain (camera image → real-world bearing,
  with this project's specific axis/sign conventions) has not been tested end-to-end.
- **Sign/axis convention for pixel→angle mapping** — specifically whether increasing pixel `u` corresponds
  to a known, verified direction in the ego/world frame for this camera's mount orientation and Gazebo's
  image convention. Not yet confirmed by a real test in this project (see Step 3 above — this is exactly
  what Step 3 is designed to catch).
- **`crossing_vehicle_driver.py` twist sign** — reasoned as likely correct (body-frame command resolving
  through spawn yaw=π to world-frame motion toward the ego) but not behaviorally observed yet.
- **Object detector not yet started** — `MOG2` background subtraction proposed as the starting approach
  (camera is static in this scenario, so no ego-motion compensation needed), not yet implemented.
- **`cross_modal_scan_filter` node** — not yet built. This validation log is the prerequisite groundwork.

---

## Summary table

| Item | Status |
|---|---|
| Platform / world / vehicle config | Confirmed |
| Vehicle spawn poses | Confirmed |
| Camera intrinsics | Confirmed (exact match) |
| Camera–LiDAR extrinsics | Confirmed (0 yaw offset, 0.57m x-offset known) |
| `/scan` ground-artifact check | Confirmed clean |
| Ground-truth odom bridge (`/crossing_vehicle/odom`) | Confirmed live at 30Hz |
| Image-vs-bearing cross-check (Step 3) | **Pending** |
| Pixel→angle sign convention | **Pending verification** |
| Crossing vehicle driver twist-sign | **Pending observation** |
| Object detector | Not started |
| `cross_modal_scan_filter` node | Not started |
