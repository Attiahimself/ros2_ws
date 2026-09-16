# Prompt for Claude Code

Hand this prompt to Claude Code along with `validation_log_2026-09-01.md` (same folder).

---

```
I've attached a validation log (validation_log_2026-09-01.md) documenting checks done on my ROS2/Gazebo
thesis project (cross-modal dynamic point masking for 2D LiDAR SLAM). I need you to independently verify
this — don't just check that the numbers in the file are internally consistent, actually re-derive them
from the live system and the source files.

For each item marked "Confirmed" in the file:
1. Re-run or re-derive it yourself against the actual codebase/running sim — don't just trust the file's
   claim.
2. Report whether your independent result matches what's documented, and show your work (exact commands
   run, values computed).
3. Flag anything that doesn't match, is stale, or that you can't verify from the current state of the repo.

Specifically:
- Vehicle spawn poses (section 2) — read directly from the current two_way_road_world.sdf and confirm
  against live /odom_combined.
- Camera intrinsics (section 3) — recompute fx/fy/cx/cy from the SDF's horizontal_fov and resolution,
  compare to a fresh `ros2 topic echo /camera_info --once`.
- Camera-LiDAR extrinsics (section 4) — re-read the actual joint poses from model.sdf and scan_merger.py's
  MOUNTS dict, confirm the yaw offset is really 0 and the translation is really (0.57, 0, 0.07).
- /scan ground-artifact check (section 5) — re-run the scan probe against current /scan with only walls
  in view, and check for range_max clipping or ground-hit patterns at 15° increments.
- Ground-truth odom bridge (section 6) — confirm /crossing_vehicle/odom actually exists, runs at ~30Hz,
  and the odom_publish_frequency change and bridge yaml entry are actually present in the current files
  (not just described in the log).

Then, for the two items marked PENDING in section 7 — these have NOT been done yet, don't just review
the plan for them, actually execute them:
1. Image-vs-bearing cross-check: capture one synchronized snapshot (crossing_vehicle odom position +
   a saved /image_raw frame at the same sim instant), compute the true bearing from odom using the
   formula in section 2, read the SUV's pixel x_min/x_max from the saved frame, compute the camera-derived
   bearing using the intrinsics in section 3, and report both numbers and whether they agree within a
   couple degrees.
2. Pixel-to-angle sign convention: explicitly confirm which direction increasing pixel u corresponds to
   in the ego/world frame for this camera's mount orientation, using the result of check #1 above as
   evidence (not just theoretical reasoning).

Give me a clear pass/fail per item, not just a narrative summary.
```

---

## Notes on using this

- Claude Code will need the actual sim running for the live checks (odom, `/scan`, `/camera_info`, image
  capture) — it can't do those from static file reading alone.
- If you have a `CLAUDE.md` in the workspace already, it's worth adding one line pointing to this
  validation file so future sessions pick it up automatically, rather than re-attaching it each time.
- No need to edit `validation_log_2026-09-01.md` itself — this prompt is enough context alongside it as-is.
