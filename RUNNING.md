# Running the Lincoln Log Placer

How to build, source and run everything on the lab laptop with the current setup.

There are three separate pieces:

| Piece | Runs where | What it does |
|---|---|---|
| `robonet` Docker container | Docker (ROS 1 Noetic) | Arm driver for the WidowX wx250s |
| `widowx_env_service --server` | inside the container | Accepts arm commands on port 5556 |
| `vision_node` | host (ROS 2 Jazzy) | Reads the RealSense and publishes `logs` |
| `lincoln_log_orchestrator_node` | host (ROS 2 Jazzy + `~/teleop_env`) | Subscribes to `logs` and drives the arm through the server |

The arm speaks ROS 1 inside the container. Our nodes speak ROS 2 on the host. They only talk through the TCP server on port 5556, not through ROS topics.

Paths below use `~/ros2_ws` (a link to `~/Documents/Sem3/CompRobo/ros2_ws`).

---

## 0. Plug in the hardware (before starting the container)

1. **Arm:** plug in the 12 V power supply, then plug the U2D2 USB cable into the laptop. The container finds the arm when it starts, so do this first.
2. **Camera:** plug the RealSense into a **USB 3** port with its original cable. `vision_node` opens it at 1920×1080, which needs USB 3. Check the link speed:
   ```bash
   lsusb -t        # the RealSense line should say 5000M, not 480M
   ```
3. Clear the space around the arm. It moves to its start pose when the server and the orchestrator start up.

---

## 1. Terminal 1: start the robot container

```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
USB_CONNECTOR_CHART=$(pwd)/usb_connector_chart.yml docker compose up robonet
```

- `REALSENSE_SERIAL` is read from the `.env` file in that folder. It is set to `000000000000`, which matches no camera, so the container leaves the RealSense free for `vision_node`. The container logs `...is NOT found` for the camera; that's expected.
- The container's startup script reinstalls `moviepy==1.0.3` if it's missing (2.x crashes the arm server).
- Wait for `Interbotix 'xs_sdk' node is up!`. Leave this terminal running.

## 2. Terminal 2: start the arm server (inside the container)

```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
docker compose exec robonet bash -lic "widowx_env_service --server"
```

Wait for `Action server is listening on port 5556`. Leave it running.

> To get a shell inside the running container (for debugging):
> `docker compose exec robonet bash`

---

## 3. Build and source our ROS 2 package (host)

Do this once per terminal session, and **rebuild after every edit to a `.py` file**. The package is installed as copies, not symlinks, so `ros2 run` keeps running the old code until you rebuild.

```bash
cd ~/ros2_ws
colcon build --packages-select lincoln_log_placer
source install/setup.bash
```

`~/.bashrc` already sources `/opt/ros/jazzy/setup.bash` and `~/ros2_ws/install/setup.bash`, and sets `ROS_DOMAIN_ID=13`. After a rebuild you still need to `source install/setup.bash` in any terminal that was already open.

---

## 4. Terminal 3: run the vision node

### First time with the camera plugged in: find its video index
The RealSense creates several `/dev/videoN` nodes, and only one of them is the color stream. `vision_node.py` has it hard-coded as `CAMERA_INDEX = 8`. To check:

```bash
ls -l /dev/v4l/by-id/ | grep -i realsense
python3 -c "
import cv2
for i in range(16):
    c = cv2.VideoCapture(i, cv2.CAP_V4L2)
    ok, f = c.read()
    print(i, f.shape if ok else '-')
    c.release()"
```

The color stream is the index that prints a `(h, w, 3)` shape and isn't the laptop's built-in webcam (`video0` and `video1`). If it isn't 8, change `CAMERA_INDEX` in `lincoln_log_placer/lincoln_log_placer/vision_node.py` and rebuild (step 3).

### Run it
```bash
ros2 run lincoln_log_placer vision_node
```

A `vision_node` window opens with the tags and logs drawn on it.

Check the output from another terminal:
```bash
ros2 topic echo /logs                                         # 11 floats per log
ros2 run rqt_image_view rqt_image_view /vision/image_annotated  # annotated feed
```

---

## 5. Terminal 4: run the orchestrator

The orchestrator needs **both** ROS 2 (`rclpy`) and the arm client libraries (`widowx_envs`, `edgeml`). Those libraries are only installed in `~/teleop_env`. So `ros2 run lincoln_log_placer lincoln_log_orchestrator_node` **fails** with `No module named 'widowx_envs'`. Run it with the venv's Python instead:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/teleop_env/bin/activate
PYTHONPATH=$PYTHONPATH:$HOME/.local/lib/python3.12/site-packages \
    python -m lincoln_log_placer.lincoln_log_orchestrator_node
```

- The extra `PYTHONPATH` entry lets the venv find `pupil_apriltags`. The orchestrator imports `vision_node` to unpack the `logs` message.
- Expect `Arm ready`, then `Orchestrator started`. If the server from step 2 isn't running, it prints `no arm server at localhost:5556, running without the arm` and carries on without the arm.

---

## 6. Keyboard teleop and reading the arm's position

Use these to drive the arm by hand and to measure positions in the robot frame (x forward, y left, z up, in meters; origin under the waist at the bottom of the arm's base). This is how `TAG_OFF_X/Y/Z` in `vision_node.py` were measured: put the gripper tip on the center of tag 52 and read the position.

Needs Terminals 1 and 2 running. **Stop the orchestrator first**: it and teleop would both send the arm commands.

### Terminal 4: print the arm's position
Prints the gripper's x, y, z, updated 5 times a second. If the server hasn't been initialized yet, it initializes it first (the arm moves to its start pose).

```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
source ~/teleop_env/bin/activate
python3 - <<'EOF'
import time, logging
from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs
c = WidowXClient("localhost", 5556); logging.getLogger().setLevel(logging.ERROR)
o = c.get_observation()
if o is None or len(o["state"]) == 0:
    p = dict(WidowXConfigs.DefaultEnvParams); p["camera_topics"] = []
    c.init(p, image_size=256)
while True:
    o = c.get_observation()
    if o is not None and len(o["state"]):
        x, y, z = o["state"][:3]
        print(f"x = {x:.3f}   y = {y:.3f}   z = {z:.3f}      ", end="\r", flush=True)
    time.sleep(0.2)
EOF
```

### Terminal 5: keyboard teleop
```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
source ~/teleop_env/bin/activate
python3 widowx_envs/widowx_envs/teleop.py --no-camera
```

Wait for the key list to print (10 to 20 seconds), then click the teleop window and use the keys:

| Key | Action |
|---|---|
| `w` / `s` | forward / backward |
| `a` / `d` | left / right |
| `z` / `c` | up / down |
| `i` / `k` | rotate yaw |
| `j` / `l` | rotate pitch |
| `n` / `m` | rotate roll |
| space | open / close gripper |
| `r` | reset the arm |
| `q` | quit |

The position Terminal 4 prints is the point midway between the two fingertips. That is the same point the orchestrator moves to the coordinates it computes.

### Faster: move the arm by hand
Turn the arm's motors off and move it yourself. **Hold the arm before running the first command: it drops as soon as the motors are off.**

```bash
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
# motors off
docker compose exec robonet bash -lic "rosservice call /wx250s/torque_enable \"{cmd_type: 'group', name: 'arm', enable: false}\""
# motors on (move the arm back near its start pose first)
docker compose exec robonet bash -lic "rosservice call /wx250s/torque_enable \"{cmd_type: 'group', name: 'arm', enable: true}\""
```

### Check a position: send the gripper somewhere
Moves the gripper to x, y, z with the gripper pointing down (pitch 1.57). For example, 5 cm above tag 52:

```bash
source ~/teleop_env/bin/activate
python3 -c "
from widowx_envs.widowx_env_service import WidowXClient
WidowXClient('localhost', 5556).move([0.098, -0.0435, 0.067, 0, 1.57, 0], blocking=True)"
```

If the arm doesn't move, Terminal 2 prints `no IK solution found`: the arm can't reach that pose.

### Measure `GROUND_Z` (the table's height in the arm frame)
The orchestrator works out every pickup and place height from `GROUND_Z` (top of `lincoln_log_orchestrator_node.py`) and won't start until it is set.
Measure it with the motors on: lower the gripper in small steps until the fingertips touch the table. Don't use motors-off for this: the arm drops.

```bash
source ~/teleop_env/bin/activate
python3 ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/tools/arm_move_and_read.py
```

1. Wait for the `>` prompt. If the arm wasn't initialized, it first moves to its start pose.
2. Type `0.05 -0.30 0.05` (5 cm up, over where the logs lie).
3. Keep lowering z by 0.005: `0.05 -0.30 0.045`, then `0.05 -0.30 0.04`, and so on. Switch to 0.002 steps when the fingertips get close.
4. Stop at the first z where both fingertips just touch the table. Use the z **you typed** as `GROUND_Z`, not the one the arm reports. The typed value already includes the motors' sag, and the sag is what matters for where the arm actually goes.
5. Do the same over the structure (for example `0.27 -0.04 ...`). If the two values differ by more than about 3 mm, use the structure's value: placement is more sensitive than pickup.
6. Type `q`, set `GROUND_Z` in `lincoln_log_orchestrator_node.py`, and rebuild (section 3).

---

## Shutting down

1. Ctrl+C the orchestrator (terminal 4), then `vision_node` (terminal 3).
2. Put the arm in its sleep pose:
   ```bash
   cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
   docker compose exec robonet bash -lic "go_sleep"
   ```
3. Ctrl+C the server (terminal 2), then the container (terminal 1).
4. Unplug the arm's power last, after it is in the sleep pose.

---

## Quick reference: other commands

```bash
# (from bridge_data_robot-main) neutral / sleep poses
docker compose exec robonet bash -lic "go_neutral"
docker compose exec robonet bash -lic "go_sleep"

# keyboard teleop instead of the orchestrator (keys and position reading: section 6)
source ~/teleop_env/bin/activate
python3 widowx_envs/widowx_envs/teleop.py --no-camera

# intrinsic camera calibration (chessboard) -> calibration.npz
cd ~/ros2_ws/src/sako_akil_duc_siddhant_comprobo_final/lincoln_log_placer/lincoln_log_placer
python3 calibration_demo.py --camera <N>
```

---

## Troubleshooting

**`vision_node`: `could not open /dev/videoN, publishing logs without a camera`**
- `CAMERA_INDEX` is wrong. See step 4.
- Or another program has the camera open: `realsense_feed.py`, `rqt`, a browser, or the container (see the next item).

**The container and `vision_node` both want the RealSense** *(untested: try this only if you hit it)*
The container starts its own RealSense node for the serial in `.env`. Only one program can stream the camera at a time. The orchestrator doesn't need the container's camera (it sets `camera_topics = []`). So you can start the container with a serial that matches no camera, and its camera node won't take the RealSense:
```bash
REALSENSE_SERIAL=000000000000 USB_CONNECTOR_CHART=$(pwd)/usb_connector_chart.yml docker compose up robonet
```
A serial typed on the command line overrides the one in `.env`. The container then logs `...is NOT found` for the camera; that's expected. The arm driver still starts.

**`vision_node`: `camera gave 640px wide frames, not 1920`**
The camera is on USB 2. Move it to a USB 3 port and check `lsusb -t`.

**Orchestrator: `No module named 'widowx_envs'` / `'edgeml'`**
You used `ros2 run` or the system `python3`. Use the command in step 5.

**Orchestrator: `No module named 'pupil_apriltags'`**
The `PYTHONPATH=...$HOME/.local/...` part of the step 5 command is missing.

**Server: `TypeError: 'type' object is not subscriptable` (moviepy)**
```bash
docker compose exec robonet bash -lic "pip install 'moviepy==1.0.3'"
```

**More container and camera errors** (USB access rules, wrong serial, Docker disk space): see `bridge_data_robot-main/STARTUP.md`.
