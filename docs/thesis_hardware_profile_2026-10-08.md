# Stage 0: reference hardware profile (approved by the owner 2026-10-08, decisions below)

Project: Cross-Modal Dynamic Point Masking for Robust 2D SLAM (thesis simulation)
Date: 2026-10-08. Prepared by Claude Code (claude-opus-5-5) at the project owner's request.
Status: design document. No SDF / node / launch change and no sim run were made for it; implementation starts with Stage 1.

**Goal:** the simulation should behave like hardware we could buy later.
**Rule:** ground truth (Gazebo poses) may be used only
- for scoring, as a motion-capture stand-in, and
- for creating training labels.

It must never be used inside the method (odometry, SLAM input, masking).

Marking:
- **[DS]** a datasheet or published benchmark value; the source is listed at the end.
- **[ASSUMPTION]** my engineering estimate, to be confirmed.
- VERIFIED / NOT VERIFIED is used for statements about the current simulation.

---

## Owner decisions (2026-10-08)

1. **LiDAR:** target one 360 deg 2D LiDAR of the **LD19 class** (0.8 deg, +/-45 mm, 10 Hz, 12 m), top-centre, not occluded by the cameras.
   - A single LiDAR was replaced by the 4-sensor rig before (package commit caca14e). First find out why, and try a fix in a throwaway test: wrap-around, self-hits, ground hits.
   - If it works cleanly, use it. If not, keep the 4-sensor rig and make the merged /scan match LD19 specs (resolution, noise, rate, range), and report why the single LiDAR failed.
2. **Odometry:** wheel odometry (50 Hz, the error model in section 1) + IMU (BMI088 class, 200 Hz, Gazebo orientation output off), fused with the `robot_localization` EKF. **SLAM uses the EKF output only.**
3. **Camera mounts:** realistic on-chassis positions (option ii), front + rear, 90 deg, 960 x 720, 30 fps. Check that the rear camera does not see the ego's own body.
4. **Lens distortion:** off for now. Assumption: the cameras are calibrated and the images undistorted before use, so an ideal pinhole model stands for a calibrated, undistorted real camera.
5. **Detector input:** native 960 px. Recall up to 10 m is to be verified later.
6. **Ackermann plugin:** fix `wheel_base` / `wheel_separation` in Stage 1, as its own commit, and re-verify the stop distances.
7. **Compute target:** Jetson Orin Nano Super, TensorRT FP16. Move to Orin NX only if the latency does not fit.

**Note on earlier results:** all localization results before Stage 1 (drift experiment 2026-09-29, YOLO Stage 4 drift retest, threshold / gate, ORACLE-A360 and camera-layout studies) used ground-truth odometry. SLAM's odometry frame was the Gazebo OdometryPublisher's true pose. They are reported as a **"perfect odometry" baseline**, not as results for a realistic robot.

---

## 0. What the current simulation does (checked 2026-10-08, files and recordings only)

| Item | Current state | Verdict |
|---|---|---|
| Odometry given to SLAM | `/tf odom_combined -> base_link` comes from Gazebo's **OdometryPublisher**: the **true** pose (934 messages in drift recording s1; SLAM Toolbox `odom_frame: odom_combined`) | VERIFIED. **Violates the rule.** Every SLAM result so far ran on perfect odometry; this is why drift was a pure x translation with 0 heading error. |
| Wheel odometry | AckermannSteering plugin odometry (`frame roboworks/odom`), `odom_publish_frequency` **1 Hz**, noise-free | VERIFIED (SDF) |
| Ackermann geometry in the plugin | `wheel_base 0.262`, `wheel_separation 0.3187`, `kingpin_width 0.262`. The model's own geometry: axle distance 0.3187 m (front wheels at x = 0.3187, rear at 0), track 2 x 0.161 = 0.322 m | VERIFIED values. They look swapped / inconsistent; the effect on steering and odometry is NOT VERIFIED (all drives so far were straight). |
| IMU | 100 Hz intended, but `<topic>`, `<update_rate>`, `<always_on>`, `<noise>` sit inside `<imu>`, where SDF does not define them. `gz sdf -k` reports each as "not defined in SDF", so they are ignored: no noise, default rate and topic. | VERIFIED (parser warnings). That ROS `/imu` receives nothing is NOT VERIFIED live. |
| IMU orientation | Gazebo's IMU fills `orientation` with the true orientation | Known Gazebo behaviour, NOT VERIFIED here. It must be disabled or ignored. |
| LiDAR | four `gpu_lidar` units, 90 deg each, 112 samples (0.80 deg per beam), 10 Hz, 0.08-10 m, 0.01 m resolution, **no noise**, merged into one 448-beam `/scan` by `scan_merger`; scan frame `laser` = base_link origin | VERIFIED (SDF, recordings) |
| Camera | one `rgbd_camera`, 60 deg, 640 x 480, 30 Hz, **no noise**, no distortion, at base_link + (0.57, 0, 0.07) = 0.20 m ahead of the chassis front face | VERIFIED |
| Chassis | collision box 0.3865 x 0.238 x 0.07 m centred at x 0.17635 (faces at +0.3696 / -0.0169); wheel radius 0.0625 m; axle distance 0.3187 m; track 0.322 m | VERIFIED (SDF) |

The vehicle is a 1/10-scale Ackermann RC-car class robot, the same class as the F1TENTH research platform (Traxxas Slash 4x4 chassis [DS]).

---

## 1. Odometry

**Real counterpart:** a brushless motor with a sensored VESC-class controller. Speed comes from motor ERPM; steering from the servo command, which is not measured. This is how F1TENTH derives odometry [DS].

**Proposed model:**

| Parameter | Value | Source |
|---|---|---|
| Rate | 50 Hz | [ASSUMPTION]; VESC telemetry is routinely polled at 50 Hz |
| Speed scale error (wheel radius / ERPM gain residual after calibration) | constant per run, drawn from N(0, 2 %) | [ASSUMPTION] |
| Speed white noise | sigma 0.02 m/s | [ASSUMPTION] |
| Steering offset (servo trim residual) | constant per run, N(0, 0.5 deg) | [ASSUMPTION] |
| Steering noise | sigma 0.5 deg | [ASSUMPTION] |
| Slip | not modelled at this project's accelerations (limit 0.1 m/s^2); optional slip bursts later | [ASSUMPTION] |
| Yaw rate from wheels | v * tan(delta) / L, with L = 0.3187 m | kinematics |

**Why wheel-only odometry is not enough:** a 0.5 deg steering offset at 0.5 m/s gives a yaw-rate error of 0.5 x tan(0.5 deg) / 0.3187 = 0.014 rad/s = 0.78 deg/s. That is about 28 deg of heading error over one 36 s pass [computed from the assumptions above].

**Recommendation: EKF.** Use IMU + wheel fused with an EKF (`robot_localization` `ekf_node`, `two_d_mode: true`):
- fuse wheel `vx` (with `vy = 0`) and the IMU's gyro z;
- do not fuse the IMU orientation;
- publish `odom -> base_link` at 50 Hz;
- SLAM Toolbox uses `odom_frame: odom`.

A gyro with a residual bias of about 0.05 deg/s [ASSUMPTION, after start-up calibration] gives about 1.8 deg over the same pass, 15 times better than steering-derived yaw.

**Implementation:**
1. Raise the plugin odometry rate to 50 Hz, or compute from `/joint_states`, which plays the role of encoder and servo measurements and is allowed as a sensor.
2. A small `wheel_odom_noise` node applies the error model above and publishes `TwistWithCovarianceStamped` / `Odometry`.
3. `ekf_node`.
4. The Gazebo OdometryPublisher stays, but only for scoring. Its transform must leave the TF tree SLAM uses: rename its frames, e.g. `gt_world -> gt_base_link`, and do not bridge it to `/tf`.

---

## 2. IMU

**Yes.**

**Class:** a 6-axis MEMS IMU of the Bosch BMI088 class, used widely in flight controllers. Alternative: TDK ICM-42688-P class.

| Parameter (BMI088) | Datasheet | Gazebo value at 200 Hz |
|---|---|---|
| Gyro noise density | 0.014 deg/s/sqrt(Hz) [DS] | per-sample stddev = ND x sqrt(f) = 0.014 x sqrt(200) = 0.198 deg/s = **3.5e-3 rad/s** |
| Gyro bias instability | < 2 deg/h [DS] | `dynamic_bias_stddev` 1e-5 rad/s, `dynamic_bias_correlation_time` 1000 s [ASSUMPTION mapping] |
| Gyro turn-on bias after start-up calibration | n/a | `bias_stddev` **8.7e-4 rad/s** (0.05 deg/s) [ASSUMPTION] |
| Accel noise density | 160 ug/sqrt(Hz) x/y, 190 ug/sqrt(Hz) z [DS] | per-sample stddev: x/y 0.0222 m/s^2, z 0.0264 m/s^2 |
| Accel bias | n/a | `bias_stddev` 0.02 m/s^2 [ASSUMPTION] |
| Rate | up to 2 kHz gyro [DS] | 200 Hz [ASSUMPTION, enough for the EKF] |
| Orientation output | n/a (raw IMU) | **disabled**: `<enable_orientation>false</enable_orientation>` |

The noise conversion (per-sample stddev = noise density x sqrt(rate)) is the usual Kalibr / Gazebo convention [ASSUMPTION about which convention Gazebo applies; check the noise statistics in Stage 1].

The SDF must be restructured: `topic`, `update_rate` and `always_on` go under `<sensor>`, and the noise goes under `<imu><angular_velocity><x|y|z><noise>` and `<linear_acceleration>...`.

The mount stays at the current `imu_link` (0.25, 0, 0.094).

---

## 3. LiDAR: two options (owner decides)

### (a) Keep the 4 x 90 deg merged rig and add realistic noise

- Range noise: Gaussian, sigma 0.015-0.02 m [ASSUMPTION: about half of the +/-30-45 mm accuracy class below].
- Resolution 0.01 m and 10 Hz stay.

**Pros:**
- No pipeline change.
- Every existing script and result (448 beams, `laser` = base_link) stays comparable.
- Fastest.

**Cons:**
- No common product is a 90 deg, 112-beam 2D LiDAR. Four 360 deg units each masked to 90 deg would be the closest real equivalent: expensive, bulky and power-hungry on a 1/10 car.
- The merged scan already showed a ~0.1 s timing skew between quadrants (drift report, NOT VERIFIED cause). A single spinning sensor has a different, more standard skew.

### (b) Replace it with one 360 deg 2D LiDAR

Candidate classes, all [DS]:

| Model | Range | Angular resolution @ rate | Accuracy | Notes |
|---|---|---|---|---|
| Slamtec RPLIDAR S2 | 18 m (S2; 30 / 50 m variants) | 0.1125 deg @ 10 Hz (32 k samples/s) | +/-30 mm | dToF, 185 g, 5 V |
| LDROBOT LD19 / STL-19P | 0.02-12 m | 0.8 deg @ 10 Hz (4.5-5 k samples/s) | +/-45 mm | low cost; same angular resolution as today |
| Hokuyo UST-10LX | 0.06-10 m | 0.25 deg, 25 ms scan (40 Hz) | +/-40 mm | the F1TENTH standard, but **270 deg only**, not 360 deg |

The suggested sim profile for (b) is the RPLIDAR S2 class:
- 10 Hz, 3200 beams (0.1125 deg);
- range 0.05-18 m, capped at 10 m in SLAM as today;
- range noise sigma 0.015 m [ASSUMPTION from +/-30 mm];
- mount on a short mast above the chassis centre, e.g. base_link + (0.17, 0, 0.15) [ASSUMPTION], above the cameras so they don't occlude it.

The LD19 class is the cheap alternative (448-ish beams, close to today's beam count).

**Pros (b):**
- Matches what real robots of this size carry.
- One sensor and one frame; scan_merger removed.
- Standard timing.

**Cons (b):**
- Every baseline must be re-recorded; results stop being comparable to the earlier drift / masking numbers.
- A mast-mounted LiDAR sees over the ego's body but also over low obstacles: the parked boxes are 0.3 m tall, so a 0.15-0.2 m mount still hits them, but check.
- 3200 beams cost more GPU and SLAM time than 448.

**What changes in the existing pipeline for (b):**
1. SDF: four `gpu_lidar` replaced by one (360 deg, N samples, Gaussian range noise).
2. Launch and bridge: `scan_merger` removed; the sensor topic bridged to `/scan`.
3. `/scan` frame becomes `laser` at the mount pose (no longer the base_link origin).
4. `cross_modal_scan_filter.py` assumes laser = base_link with the camera 0.57 m ahead. It must use the TF `laser -> camera_link` instead.
5. Offline scripts (`drift_extract`, `drift_masks`, `stage4_masks`, `oracle_a360`, `layout_masks`, `gate_sweep`) hard-code the 448-beam layout and laser = base_link. Generalise them to the scan's own angle_min / increment and the laser mount.
6. SLAM params: check `max_laser_range`, `resolution` and `minimum_time_interval` for 3200 beams.
7. All recordings (drift s / n, Stage 2 YOLO set if the camera changes too) re-recorded.

---

## 4. Cameras: 2 x 90 deg, front + rear, 960 x 720

**Class:** 1 MP global-shutter colour camera, e.g. Arducam OV9782 UVC:
- 1280 x 800 [DS], up to 100 fps [DS];
- stock M12 lens 70 deg HFOV [DS], so a wider M12 lens of ~100 deg HFOV is needed [ASSUMPTION: availability not checked];
- delivered at 960 x 720 (4:3 centre crop of 1067 x 800, scaled), 30 fps.

Global shutter matches Gazebo's camera, which has no rolling-shutter skew. Rolling-shutter alternatives (IMX219 / IMX708 class) would be cheaper but add skew the sim does not model.

**Sim model:**
- `camera` sensor (not `rgbd_camera`: the depth image is not used and has no real counterpart in this setup);
- hfov 1.5708 (90 deg), 960 x 720, 30 Hz;
- Gaussian image noise sigma 0.007 (Gazebo's usual example value, [ASSUMPTION]);
- optional radial / tangential distortion (owner decides; if used, undistort in the pipeline before projection);
- time stamp = capture time;
- measure the latency budget: USB + exposure ~30-60 ms [ASSUMPTION] vs the node's 0.05 s sync slop.

**Mounts, two options (owner decides):**
- **(i)** Keep the layout study's mounts: front at the current camera_link (0.57, 0, 0.07), rear at (-0.2173, 0, 0.07) facing backward. Results stay comparable with the oracle layout study. Physically both need a ~0.20 m boom beyond the bumpers.
- **(ii)** On-chassis mounts, realistic without booms: front (0.37, 0, 0.12) yaw 0, rear (-0.02, 0, 0.12) yaw 180 [ASSUMPTION: on the deck edges, above the LiDAR plane]. This breaks comparability with every verified geometry (labels, masks); the camera extrinsics must be re-verified.

---

## 5. Onboard computer

**Class:** NVIDIA Jetson Orin Nano 8 GB ("Super" mode) or Orin NX 16 GB, the current F1TENTH-class compute.

| YOLOv8n, 640 x 640, batch 1, Jetson Orin Nano Super [DS] | GPU latency |
|---|---|
| PyTorch FP32 | 20.88 ms |
| TensorRT FP32 | 8.36 ms |
| TensorRT FP16 | 4.43 ms |
| TensorRT INT8 | 3.49 ms |

The official Ultralytics table for the newer YOLO26n is similar: Orin Nano Super FP16 4.57 ms, Orin NX 16 GB FP16 4.13 ms [DS].

**Estimate for 2 images at imgsz 1280 (NOT VERIFIED):** compute scales with pixels, so 1280^2 / 640^2 = 4x.
- TensorRT FP16: ~18 ms per image, ~36 ms for two, plus CPU pre- and post-processing (~5-10 ms per image [ASSUMPTION]), so ~45-55 ms per pair, about 18-22 Hz.
- TensorRT FP32: ~33 ms per image, ~67 ms for two, plus the same overhead: ~77-87 ms per pair, about 11-13 Hz. That is barely above the 10 Hz LiDAR rate, with little headroom.

**Is FP16 needed? Yes**, for headroom at 1280. Its accuracy effect must be re-checked: in Stage 3, ultralytics' FP16 validation gave mAP50-95 0.978 vs FP32 0.990, with mAP50 equal.

Native 960 x 720 frames at imgsz 960 would need no up-scaling and cost ~(960/640)^2 = 2.25x, ~10 ms per image FP16 [ESTIMATE]. Whether the small-object recall that imgsz 1280 bought on 640-px frames still holds must be tested.

Reference (VERIFIED, this project): RTX 4060 desktop, YOLOv8n FP32 at 1280: 5.1 ms inference, 10.8 ms wall per frame.

---

## 6. What each choice changes, and the implementation order

| Stage | Content | Changes | Verification |
|---|---|---|---|
| 1 | **Remove ground truth from the method** | fix the IMU SDF (structure, noise, orientation off), odometry 50 Hz + `wheel_odom_noise` node, `robot_localization` EKF, move the ground-truth odometry out of the SLAM TF tree, SLAM `odom_frame: odom`; review the Ackermann plugin `wheel_base` / `wheel_separation` | IMU noise statistics vs the table; odometry scale / heading error vs the model on straight and curved drives; EKF vs ground-truth drift over a pass |
| 2 | **LiDAR** (a: add noise; b: replace) | SDF, launch (b), filter node and offline scripts (b) | noise statistics on a static scene; scan geometry vs world |
| 3 | **Cameras** 2 x 90 deg front + rear | SDF (two `camera` sensors, noise, optional distortion), bridge, filter node for two cameras, time stamps | intrinsics / extrinsics re-verified as on 2026-09-16; projection check against the true SUV box |
| 4 | **Detector for the new cameras** | new recordings, auto-labels from ground truth (allowed), fine-tune YOLOv8n, TensorRT FP16 evaluation | Stage 1-4 protocol of the YOLO training work |
| 5 | **Re-record the experiment set** with the realistic stack | RAW / YOLO / oracle / NO-SUV, replay protocol unchanged; localization error vs ground truth (scoring only) | same integrity checks as before |
| 6 | **Compute realism** | apply the target latency (measured or the table above) to the masking pipeline; FP16 / INT8 accuracy check; real-time factor | latency histogram; masking with a delayed box |

Stage 1 comes first because it changes the meaning of every localization number: until now SLAM had perfect odometry. Stages 2 and 3 can be swapped. Stage 4 needs Stage 3's cameras. Stage 5 needs 1-4.

---

## Sources

- Hokuyo UST-10LX: https://www.hokuyo-aut.jp/search/single.php?serial=167 ; https://www.superdroidrobots.com/store/product=2253
- RPLIDAR S2: https://www.waveshare.com/wiki/RPLIDAR_S2
- LDROBOT LD19 / STL-19P: https://www.waveshare.com/wiki/DTOF_LIDAR_LD19 ; https://files.waveshare.com/wiki/D500-LiDAR-Kit/LDROBOT_STL-19P_Datasheet_EN_v1.0(1).pdf
- Bosch BMI088: https://cdn.sparkfun.com/assets/c/c/e/4/7/BMI088_Datasheet.pdf ; https://www.bosch-sensortec.com/media/boschsensortec/downloads/product_flyer/bst-bmi088-fl000.pdf
- Arducam OV9782: https://www.arducam.com/blog/product/100fps-global-shutter-color-usb-camera-board-1mp-ov9782-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi-arducam/
- YOLOv8n on Jetson Orin Nano Super: https://github.com/hokwangchoi/jetson-orin-nano-benchmarks ; Ultralytics Jetson guide: https://docs.ultralytics.com/guides/nvidia-jetson/
- F1TENTH BOM and odometry calibration: https://f1tenth.readthedocs.io/en/main/getting_started/build_car/bom.html ; https://f1tenth.readthedocs.io/en/main/getting_started/driving/drive_calib_odom.html
