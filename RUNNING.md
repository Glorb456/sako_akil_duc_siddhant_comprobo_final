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

- `REALSENSE_SERIAL` is read from the `.env` file in that folder (`943222071518`), so you don't need to type it.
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

# keyboard teleop instead of the orchestrator (see bridge_data_robot-main/STARTUP.md for keys)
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
