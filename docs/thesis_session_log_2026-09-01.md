# Thesis SLAM Simulation — Project & Session Summary (as of 2026-09-01)

## Thesis
**Title:** Cross-Modal Dynamic Point Masking for Robust 2D SLAM in Structured Environments

**Core idea:** A real-time ROS2 node intercepts raw 2D LiDAR scans, uses a camera stream + object detector
to find moving obstacles, maps image-space bounding boxes → LiDAR angular sectors via pinhole projection +
arctan2, and replaces in-range points with NaN/Infinity before they reach SLAM. This prevents ghost points
and localization drift caused by dynamic obstacles, without modifying the SLAM backend itself.
**Not yet built** — this is still the single biggest remaining piece of the thesis.

## Platform
- Ubuntu 22.04 (Jammy), ROS2 Humble, Gazebo Harmonic (via OSRF's Gazebo apt repo)
- Workspace: `~/ros2_ws`, built with `colcon build --symlink-install`
- `src/` = `robotverseny_gazebo24/`, containing packages: `robotverseny_bringup`,
  `robotverseny_description`, `robotverseny_gazebo`, plus `slam_config/slam_params.yaml`

## World
Single two-way road (`robotverseny_gazebo/worlds/two_way_road_world.sdf`), replacing an earlier 4-way
intersection design:
- Straight two-lane road, 20m long (x: -10 to +10), 3.4m wide (y: -1.7 to +1.7)
- North/south walls full-length, west/east end caps
- 4 blue landmark boxes mounted flush against the walls, alternating sides, for SLAM features

## Vehicles
- **Ego ("roboworks")** — spawns at (-9, -0.8, 0.0625) heading +X, in its own lane.
- **Oncoming vehicle** (internal name/topics still `crossing_vehicle`) — spawns at (9, 0.8, 0.0625) heading
  -X (yaw=π), driving head-on toward the ego in the opposite lane. Uses the OpenRobotics "SUV" mesh (CC0,
  from Gazebo Fuel) instead of a roboworks clone; physics/collision/Ackermann steering unchanged, only the
  visual model differs.
- **Both vehicles now auto-drive in a straight line** (see "This session" below) — no more manual teleop
  needed for either one.

## Sensing: 4-way LiDAR rig + scan_merger
Replaced an earlier single 360° `gpu_lidar` (which hit a parked ~90°-cone rendering bug in Gazebo Harmonic's
GPU LiDAR implementation) with **4 separate 90°-FOV `gpu_lidar` sensors** (front/rear/left/right), each
known-clean at that FOV. A custom ROS2 node, `scan_merger.py`, subscribes all 4 raw scans, transforms each
into a shared vehicle-centered frame, and republishes one merged 360° `/scan` for SLAM and steering-viz to
consume. Current mount height: `z=0.05` (relative to `base_link`).

**Open issue:** at low mount heights the LiDAR appears to "scan the ground" for long distances instead of
staying flat/horizontal. Investigation is inconclusive — raw front/rear scan shapes don't cleanly match
either a ground-hit or a wall-hit geometric model by hand calculation. The next diagnostic step (setting
`z=0.2`, within the walls' physical height band, to see whether ranges shift with height — which would
indicate a real artifact vs. correct wall/box geometry) was planned but never actually applied to the live
file. **This is the top open item.**

## SLAM
`slam_toolbox` (`online_async_launch.py`) verified working repeatedly against the merged `/scan`: registers
within 1-2s, `/map` publishes and grows, real-time factor ~1.0. One flaky run occurred with no clear root
cause (registered nothing for over a minute); retried fine. Known harmless warnings: SDFormat "not defined
in SDF" copy warnings, and a laser min-range clip warning (cosmetic mismatch between `slam_params.yaml`'s
0.0 default and the sensor's real 0.1 minimum).

## This session (2026-09-01)
- Ran the full sim + SLAM stack twice, confirming everything launches clean.
- Found `ego_vehicle_driver.py` already existed on disk (written 2026-08-18, same batch as
  `crossing_vehicle_driver.py`, already installed via CMakeLists) but was **never wired into the launch
  file** — the ego vehicle had been left on manual-teleop-only this whole time.
- Wired `ego_vehicle_driver` into `roboworks.launch.py` as a 3s-delayed `TimerAction`, identical in
  structure to the existing `crossing_driver` entry. It publishes a constant 0.5 m/s `Twist` on `/cmd_vel`.
  No topic conflict: `path_and_steering` only *subscribes* to `/cmd_vel` (for its steering-marker
  visualization), it doesn't publish to it.
- Confirmed across two clean fresh launches: ego now starts driving straight ~3s after sim start, same as
  the oncoming SUV always has.
- **Net effect: both vehicles now auto-drive on every launch — no manual `teleop_twist_keyboard` step
  required anymore for basic runs.**

## Known-good launch commands
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch robotverseny_bringup roboworks.launch.py
```
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/home/attiahimself/ros2_ws/src/robotverseny_gazebo24/slam_config/slam_params.yaml \
  use_sim_time:=true
```

## Next steps, in priority order
1. **Resolve the ground-scan artifact investigation** — actually run the `z=0.2` discriminating test
   against the `z=0` baseline data already captured, decide real-geometry vs. rendering artifact, fix
   (likely a compensating counter-pitch on each sensor's mount pose) or explain accordingly.
2. Settle on a final LiDAR mount height (currently `z=0.05`, unconfirmed as final).
3. **Build `cross_modal_scan_filter`** — the actual core thesis contribution, not started yet: subscribe
   `/scan` + `/image_raw`, run an object detector, project bounding boxes → LiDAR angular sectors, null out
   contaminated points, publish `/scan_filtered`. Open design choice: real camera-based detection vs. a
   sim-ground-truth shortcut for quicker validation — not yet decided.
4. Camera–LiDAR extrinsic calibration (needed either way).
5. Compare raw vs. filtered SLAM maps to quantify drift/contamination reduction — the thesis's headline
   result.
6. Re-sync the GitHub export (`~/thesis-slam-simulation` → `github.com/Attiahimself/thesis-slam-simulation`,
   private) — currently stale, missing the new world, 4-way LiDAR rig, scan_merger, SUV swap, and today's
   ego-driver wiring.

## Working notes / conventions for this project
- User runs all `sudo` commands themselves (no passwordless sudo).
- Simulation/ROS nodes are only started after an explicit "go"/"run" from the user, and the exact sim/SLAM
  process PIDs are checked and killed before every relaunch (never a broad `pkill -f`, to avoid collateral
  damage to unrelated shells).
