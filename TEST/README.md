# Duc's closed-loop plan (test branch)

Implements: camera-to-robot frame registration, continuous world-state tracking
with staleness, and an arm-pose drift check using an AprilTag on the end effector.
Reuses the same detection/pose pipeline as `vision_node.py` (pupil_apriltags +
`solvePnP` against the real RealSense calibration), nothing about that math changed.

## Files

- `tag_detector.py` -- camera + AprilTag detection, factored out of `vision_node.py`'s
  approach so it's shared instead of duplicated.
- `world_model.py` -- per-log pose belief with a last-seen timestamp, so stale
  (occluded) logs are distinguishable from currently-visible ones instead of either
  value silently going stale forever.
- `calibrate_camera_to_base.py` -- one-time script: teleop the arm around with an
  AprilTag on the gripper, solves the rigid transform between camera frame and robot
  base frame (Kabsch/SVD on point correspondences). Run this first.
- `closed_loop_node.py` -- ROS2 node: detects tags every frame, transforms log poses
  into robot frame, updates the world model, and publishes a drift metric comparing
  the camera-observed end-effector position to what the arm itself reports.

## Order to run

1. `python3 calibrate_camera_to_base.py` -- produces `camera_to_base.npz`.
2. `python3 closed_loop_node.py` (or `ros2 run` once wired into `setup.py`) --
   publishes `closed_loop/arm_drift` and `closed_loop/log_status`.

## Known open items, not yet done

- `END_EFFECTOR_TAG_ID = 99` is a placeholder. Confirm with the team which physical
  tag ID is actually mounted on the gripper, and that it doesn't collide with
  `log_database.py`'s range (currently 0-51).
- This only checks drift, it doesn't correct anything automatically. Hooking a
  correction into the orchestrator's FSM (replanning the next move, or retrying a
  placement) is a deliberate next step, not done here, on purpose -- see the
  conversation history for why raw vision shouldn't feed directly into motor
  commands without filtering.
- Arm orientation (roll/pitch/yaw) isn't used anywhere here, only position
  (`obs['state'][:3]`), since that's the only part of the WidowX's state vector
  format that's actually confirmed against `widowx_env.py` in this repo. Don't trust
  `obs['state'][3:6]` as roll/pitch/yaw until you verify it yourself.
- Doesn't touch camera angle or tag-on-notch placement, those are physical/mounting
  changes, separate from this code.
- Not yet added to `setup.py`'s entry points or built with colcon, these are plain
  scripts you run directly with `python3` for now.
