# Thesis SLAM Simulation — Session Log and Project Status (2026-09-16)

Supersedes the status sections of `thesis_session_log_2026-09-01.md`. Evidence for every claim below is
in the dated reports under `Validations/`.

## Project status

| Area | State |
|---|---|
| Platform | Ubuntu 22.04.5, ROS 2 Humble, Gazebo Harmonic 8.15.0 |
| World / vehicles | `two_way_road_world.sdf`; ego `roboworks` (static with `ego_move:=false`), head-on oncoming SUV at 0.5 m/s |
| LiDAR | 4× 90° `gpu_lidar` at z=0.05 (final), merged by `scan_merger` into `/scan` (frame `laser`, 448 samples, angle_min −π) |
| SLAM | SLAM Toolbox via `slam_supervisor` (`slam:=true`), restarts on sim-time resets |
| **cross_modal_scan_filter** | **Built and verified; masking upgraded to per-point range-based projection (`e18f3ad`).** 0 static points wrongly removed. SUV returns removed at 4–2 m: 55.0% (was 28.2%). Overall 10.8% of SUV returns with the committed threshold 500; 19.3% with threshold 30 (verified, not committed; awaiting decision) |
| Raw-vs-filtered SLAM comparison | Not started |

### cross_modal_scan_filter

- **Executable:** `ros2 run robotverseny_bringup cross_modal_scan_filter --ros-args -p use_sim_time:=true`. Source: `robotverseny_bringup/src/cross_modal_scan_filter.py`, installed via `install(PROGRAMS)`. The package is ament_cmake, so there is no setup.py.
- **Topics:** subscribes `/image_raw` (sensor_msgs/Image, published by ros_gz_bridge), `/scan` (sensor_msgs/LaserScan, published by scan_merger) and `/camera_info` (sensor_msgs/CameraInfo, published by ros_gz_bridge). Publishes `/scan_filtered` (sensor_msgs/LaserScan, same header and fields, masked ranges set to inf).
- **Pairing:** `message_filters.ApproximateTimeSynchronizer([image, scan], queue_size=10, slop=0.05)`. Measured rates: /scan 9.72 Hz, /scan_filtered 9.87 Hz.
- **Detection parameters:** MOG2 history=140, varThreshold=9, detectShadows=False; 20-frame warmup (pass-through); 5×5 open then close.
- **Contour area threshold (final committed value): `min_contour_area` = 500 px².** A measured alternative, **30 px²**, is verified clean only together with per-point projection. It is stashed as `stash@{0}` and awaits the owner's decision. Basis for 30: the LiDAR first sees the SUV at d = 9.78 m; every SUV contour at d ≤ 9.98 m is ≥ 38 px²; 0 spurious contours in 487 frames; a lone 6×6 speck is 25 px². With the old angular-sector masking, 30 px² made static-point removal worse (152 → 234), so it was not committed.
- **Masking (per-point range-based projection, `e18f3ad`):** for every finite /scan return, compute the laser-frame point (base_link origin) and shift it into the camera frame: x_c = r·cos a − 0.57, y_c = r·sin a − 0.0. Skip it if x_c ≤ 0. Otherwise its pixel column is u = cx − fx·y_c/x_c (the inverse of the validated θ = atan2(cx − u, fx); round-trip error 2.2e-16 rad). Returns with u inside a blob's bounding box are set to inf if they lie within `depth_tolerance` = 0.8 m of the nearest such return in camera depth, so walls behind the obstacle are kept. The tolerance is measured: SUV depth spread ≤ 0.383 m, gap to static returns behind ≥ 1.306 m. Parameters: `camera_offset_x` 0.57, `camera_offset_y` 0.0, `depth_tolerance` 0.8.
- **Intrinsics:** read live from `/camera_info` (confirmed fx = 554.3827128226441, cx = 320.0; 640×480, hfov 1.047 rad, zero distortion).
- **Extrinsics relied on:** camera `camera_link` at (0.57, 0, 0.07) from `base_link` with identity rotation, and the merged `laser` frame at the `base_link` origin. The 0.57 m offset is now corrected per point.
- **Verification-only parameters (off by default):** `dump_dir`, `dump_count`, `debug_log`. `debug_log` is read per frame and can be toggled live; `ros2 param set` takes ~3 s of sim time to apply.

### Masking effectiveness (same odometry ground-truth method; common coverage d ≥ −1.8 m)
Each cell: SUV returns removed / SUV returns in `/scan`, removal %, and static points wrongly removed.

| Bucket | Baseline (500, angular sectors) | Fix A (30, sectors): **failed, not committed** | Fix B (500, per-point): **committed** | Fix B + 30 (override): verified, not committed |
|---|---|---|---|---|
| 9–5 m | 0/225 · 0.0% · 0 | 103/226 · 45.6% · 83 | 0/228 · 0.0% · 0 | 144/228 · 63.2% · 0 |
| 4–2 m | 96/341 · 28.2% · **152** | 100/343 · 29.2% · 151 | 186/338 · **55.0%** · **0** | 190/346 · 54.9% · 0 |
| < 2 m | 0/1155 · 0.0% · 0 | 0/1154 · 0.0% · 0 | 0/1152 · 0.0% · 0 | 0/1154 · 0.0% · 0 |
| All | 96/1721 · 5.6% · 152 | 203/1723 · 11.8% · 234 | 186/1718 · 10.8% · 0 | 334/1728 · 19.3% · 0 |

False-positive contours: 0 in every run. Full evidence: `Validations/masking_effectiveness_fixes_2026-09-16.txt`.

### Remaining limitations
1. **Decision pending:** re-apply the 30 px² threshold (`stash@{0}`) on top of per-point projection. That run removed 63.2% of SUV returns at 9–5 m with 0 static points removed; it would need its own commit and verification.
2. **Field of view (unchanged, by design):** under ~2.4 m the SUV is outside the 60° camera view while the 360° LiDAR still sees it. That's 0% removed in every configuration (1150+ returns per run). This is a sensor-geometry limit that no camera-driven masking can cover.
3. **Box-edge leakage:** SUV returns just outside a partial MOG2 box are kept, especially at long range. A small box margin is untested.
4. **Start timing:** start the filter with the sim. A node started while the SUV is already in view learns it into the MOG2 background.

## Changes this session (all committed locally, nothing pushed)

`~/ros2_ws/src/robotverseny_gazebo24` (origin is the upstream robotverseny repo, so never push there):
- `67f0efc`…`a0d5229`: prior thesis work split into 8 feature commits (upstream example removal, Harmonic plugin port, Gazebo resource paths, road world + SUV + drivers, 4-LiDAR rig + scan_merger, camera bridge + RViz layout, slam_supervisor)
- `50bd303`: fix: start gz sim without a shell so launch shutdown stops it
- `ad1b029`: fix: remove duplicate /clock bridge entry with invalid lowercase type
- `760b67d`: feat: add cross_modal_scan_filter node (MOG2 masking)
- `de844ad`: verify: confirm MOG2 detection and angular masking against live topics
- `e18f3ad`: fix: replace angular-sector masking with per-point range-based projection
- (not committed) Fix A, min_contour_area 500 → 30: failed its own static-point criterion under angular sectors; preserved as `stash@{0}`

`~/ros2_ws` (docs/ and Validations/ only): reports for camera intrinsics, camera frame TF, the
filter build/verification, and the masking-effectiveness fixes.

## Known issues and operational notes
- **RViz crash from VS Code shells:** the VS Code snap leaks `GTK_PATH` into shells it spawns, and RViz then crashes with the `libpthread` / `__libc_pthread_init` error. Launch from a GNOME terminal (verified to work), or with `env -u GTK_PATH`. There is no launch-file change.
- **`ros2 run` does not forward SIGINT to the node process.** Stop such nodes by process group (`kill -INT -- -<pgid>`) or start the installed executable directly. This left 5 orphan filter nodes during verification.
- **Gazebo shutdown fixed:** `gz sim` now exits with `ros2 launch` (verified twice).
- **Camera `frame_id`** `roboworks/camera_link/my_rgbd_camera` is not in TF. Use `camera_link` if a TF lookup is ever needed.
- **Two unconnected TF trees:** `map` and a ~1000 Hz `roboworks` tree from Gazebo's PosePublisher.
- **The IMU publishes nothing:** no Imu system in the world file.
- **GitHub export** `thesis-slam-simulation` is stale; it lacks all of today's commits.

## Next steps
1. Decide whether to re-apply the 30 px² threshold on top of per-point projection. If yes, commit it as the default and re-verify with the clean-run method (`Validations/masking_effectiveness_fixes_2026-09-16.txt`, section 11 scripts).
2. Record a baseline SLAM map from raw `/scan` and a filtered map from `/scan_filtered` for the same drive, and compare them. This is the thesis headline result.
3. Sync the GitHub export when asked.
