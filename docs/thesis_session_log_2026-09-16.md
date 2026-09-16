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
| **cross_modal_scan_filter** | **Built and verified (mechanics).** Detection and angular masking behave as specified on live topics. **Ghost-point removal is low (5.3% of SUV LiDAR returns over a full approach)**, see limitations below |
| Raw-vs-filtered SLAM comparison | Not started |

### cross_modal_scan_filter

- **Executable:** `ros2 run robotverseny_bringup cross_modal_scan_filter --ros-args -p use_sim_time:=true`. Source: `robotverseny_bringup/src/cross_modal_scan_filter.py`, installed via `install(PROGRAMS)`. The package is ament_cmake, so there is no setup.py.
- **Topics:** subscribes `/image_raw` (sensor_msgs/Image, published by ros_gz_bridge), `/scan` (sensor_msgs/LaserScan, published by scan_merger) and `/camera_info` (sensor_msgs/CameraInfo, published by ros_gz_bridge). Publishes `/scan_filtered` (sensor_msgs/LaserScan, same header and fields, masked ranges set to inf).
- **Pairing:** `message_filters.ApproximateTimeSynchronizer([image, scan], queue_size=10, slop=0.05)`. Measured rates: /scan 9.72 Hz, /scan_filtered 9.87 Hz.
- **Detection parameters (unchanged from spec; no tuning was needed):** MOG2 history=140, varThreshold=9, detectShadows=False; 20-frame warmup (pass-through); 5×5 open then close; contours with area < 500 px² ignored.
- **Masking:** each remaining contour's bounding-box edges u → θ = atan2(cx − u, fx) → idx = round((θ − angle_min)/angle_increment), clamped and ordered → those indices set to inf.
- **Intrinsics:** read live from `/camera_info` (confirmed fx = 554.3827128226441, cx = 320.0; 640×480, hfov 1.047 rad, zero distortion).
- **Extrinsics relied on:** camera → laser yaw offset 0. Camera `camera_link` at (0.57, 0, 0.07) from `base_link`, and the merged `laser` frame at the `base_link` origin. The 0.57 m forward offset is **not** corrected.
- **Verification-only parameters (off by default):** `dump_dir`, `dump_count`, `debug_log`. `debug_log` is read per frame, so `ros2 param set /cross_modal_scan_filter debug_log true` switches it on live.

### Measured limitations (need a decision before the SLAM comparison)
1. **Area threshold:** the SUV contour first reaches 500 px² at ~5 m, but the LiDAR sees the SUV from ~9.9 m, so its returns at 9–5 m are never masked. No false positives were seen in simulation at any distance, so a lower threshold is plausible.
2. **Parallax:** at ~4 m the mask is shifted 2–3 indices outward. SUV returns leak, and 152 wall/box points were removed over the run. Fix option: project each LiDAR point into the camera (using the 0.57 m offset and the measured range) and test it against the box, instead of masking camera-bearing index ranges.
3. **Field of view:** once the SUV is beside or behind the ego vehicle it is outside the 60° camera view, so it can't be masked (1230 of the 1796 SUV returns in the test).
4. **Start timing:** start the filter with the sim. A node started while the SUV is already in view learns it into the MOG2 background, and detection is weak.

## Changes this session (all committed locally, nothing pushed)

`~/ros2_ws/src/robotverseny_gazebo24` (origin is the upstream robotverseny repo, so never push there):
- `67f0efc`…`a0d5229`: prior thesis work split into 8 feature commits (upstream example removal, Harmonic plugin port, Gazebo resource paths, road world + SUV + drivers, 4-LiDAR rig + scan_merger, camera bridge + RViz layout, slam_supervisor)
- `50bd303`: fix: start gz sim without a shell so launch shutdown stops it
- `ad1b029`: fix: remove duplicate /clock bridge entry with invalid lowercase type
- `760b67d`: feat: add cross_modal_scan_filter node (MOG2 masking)
- `de844ad`: verify: confirm MOG2 detection and angular masking against live topics

`~/ros2_ws` (docs/ and Validations/ only): reports for camera intrinsics, camera frame TF, and the
filter build/verification.

## Known issues and operational notes
- **RViz crash from VS Code shells:** the VS Code snap leaks `GTK_PATH` into shells it spawns, and RViz then crashes with the `libpthread` / `__libc_pthread_init` error. Launch from a GNOME terminal (verified to work), or with `env -u GTK_PATH`. There is no launch-file change.
- **`ros2 run` does not forward SIGINT to the node process.** Stop such nodes by process group (`kill -INT -- -<pgid>`) or start the installed executable directly. This left 5 orphan filter nodes during verification.
- **Gazebo shutdown fixed:** `gz sim` now exits with `ros2 launch` (verified twice).
- **Camera `frame_id`** `roboworks/camera_link/my_rgbd_camera` is not in TF. Use `camera_link` if a TF lookup is ever needed.
- **Two unconnected TF trees:** `map` and a ~1000 Hz `roboworks` tree from Gazebo's PosePublisher.
- **The IMU publishes nothing:** no Imu system in the world file.
- **GitHub export** `thesis-slam-simulation` is stale; it lacks all of today's commits.

## Next steps
1. Decide on the three limitations above (area threshold, parallax-correct masking, FOV acceptance), then implement and re-verify with the same clean-run method (`Validations/cross_modal_scan_filter_build_2026-09-16.txt`, section 4).
2. Record a baseline SLAM map from raw `/scan` and a filtered map from `/scan_filtered` for the same drive, and compare them. This is the thesis headline result.
3. Sync the GitHub export when asked.
