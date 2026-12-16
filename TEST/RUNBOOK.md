# Running everything

Terminal numbers below are just labels, open that many terminals and run each block in order.
Wait for the "wait for" line before moving to the next terminal.

## Terminal 1 -- container
```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
ENABLE_REALSENSE_NODE=false USB_CONNECTOR_CHART=$(pwd)/usb_connector_chart.yml docker compose up robonet
```
Wait for: `Interbotix 'xs_sdk' node is up!`, and no camera-retry lines (confirms the realsense
node didn't start, so the host can use the camera directly).

If it fails with `Failed to write configurations to all motors`: full power cycle the arm
(unplug the 12V supply, wait a few seconds, replug) before retrying this command.

## Terminal 2 -- arm server
```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
docker compose exec robonet bash -lic "widowx_env_service --server"
```
Wait for: `Action server is listening on port 5556`.

If it crashes with `TypeError: 'type' object is not subscriptable` (moviepy), run:
```bash
docker compose exec robonet bash -lic "pip install 'moviepy==1.0.3'"
```
then restart this terminal.

## Terminal 3 -- rosbridge (real joint states out over websocket)
```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
docker compose exec robonet bash -lic "roslaunch rosbridge_server rosbridge_websocket.launch"
```
Wait for: `Rosbridge WebSocket server started at ws://0.0.0.0:9090`.

If it fails with "neither a launch file... nor is rosbridge_server a launch file name": Terminal
1 got recreated (changing its env vars does that) and the apt install was wiped. Reinstall:
```bash
docker compose exec --user root robonet bash -lic "apt-get update && apt-get install -y ros-noetic-rosbridge-server"
```

## Terminal 4 -- joint bridge (real joint states -> ROS2, + workspace bounding box marker)
```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/TEST
python3 joint_bridge.py
```
If `roslibpy` isn't found here (this uses the system Python, not teleop_env):
```bash
pip install roslibpy --break-system-packages
```

## Terminal 5 -- RViz (live sim mirror)
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch interbotix_xsarm_descriptions xsarm_description.launch.py robot_model:=wx250s use_joint_pub:=false use_joint_pub_gui:=false
```
If this is a fresh RViz window, re-add the Marker display for the bounding box: **Add** ->
**By topic** -> `/wx250s/workspace_bounds` -> **Marker** -> OK.

## Terminal 6 -- teleop (only needed to actually move the real arm)
```bash
source /opt/ros/jazzy/setup.bash
source ~/teleop_env/bin/activate
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
python3 widowx_envs/widowx_envs/teleop.py --no-camera
```
Click the "Robot Camera" window before using the movement keys. Keep the arm's workspace clear,
it moves to its start pose on launch.

## Terminal 7 -- gripper-tag camera calibration
```bash
source ~/teleop_env/bin/activate
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/TEST
python3 calibrate_camera_to_base.py
```
Shows a live window. Controls: `space` = record a sample (needs both tags 53/54 visible),
`d` = done and save, `q` = quit without saving. Move the real arm with Terminal 6 between
samples, spread them across x/y/z, at least 3 samples, more and more spread is better.
Watch the printed mean residual at the end, more than a centimeter or two means redo it.

Produces `camera_to_base.npz`, needed by `closed_loop_node.py`.

## Terminal 8 -- closed-loop drift check (once camera_to_base.npz exists)
```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/TEST
python3 closed_loop_node.py
```
Publishes `closed_loop/arm_drift` (meters between camera-observed and arm-reported gripper
position) and `closed_loop/log_status` (fresh/stale/unseen per log).

# Known gotchas (all already hit once tonight)

- **Camera index wrong or RealSense not opening**: check `CAMERA_INDEX = 8` in `tag_detector.py`
  still matches reality: `ls -l /dev/v4l/by-id/ | grep -i realsense`, or scan all indices:
  ```bash
  python3 -c "
  import cv2
  for i in range(16):
      c = cv2.VideoCapture(i, cv2.CAP_V4L2)
      ok, f = c.read()
      print(i, f.shape if ok else '-')
      c.release()"
  ```
- **Container recreated wipes interactively-installed packages** (moviepy, rosbridge_server):
  any env var change to the `robonet` service (REALSENSE_SERIAL, ENABLE_REALSENSE_NODE, etc.)
  makes Compose recreate the container from the image, losing anything installed live into it.
  Only things baked into `widowx_envs/Dockerfile` itself survive a recreate.
- **`docker compose` command run from the wrong directory**: always `cd` into
  `bridge_data_robot-main` first, that's where `docker-compose.yml` lives.
- **`sudo` inside the container asks for a password**: `docker-compose.yml`'s `user: robonet:1002`
  bypasses normal group lookup, so the `sudo` group membership doesn't apply. Use
  `docker compose exec --user root robonet ...` instead of `sudo` for one-off admin commands.
- **Arm feels limp**: check `xs_sdk` actually started (`docker compose exec robonet bash -lic
  "rosnode list"` should include `/wx250s/xs_sdk`). If missing, Terminal 1 needs a restart, and
  if that fails with the motor-write error, a full power cycle of the arm.
