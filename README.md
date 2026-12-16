# lincoln_log_placer

### Computational Robotic Final Project


## Setting up the Bridge

**0. Install Dependencies for Trossen WidowX Robotic Arm.** Follow the computational setup for connecting to the WidowX arm found [here](https://github.com/rail-berkeley/bridge_data_robot). 

Long link: https://github.com/rail-berkeley/bridge_data_robot

## Running

Replace `<ws>` with your ROS 2 workspace and `<venv>` with the Python venv that has `widowx_envs` and `edgeml` installed.

**1. Hardware.** Power the arm and plug in its U2D2 USB, then plug the RealSense into a USB 3 port. Do this before starting the container.

**2. Robot container (Terminal 1).** Starts the WidowX arm driver (ROS 1). Wait for `Interbotix 'xs_sdk' node is up!`.
```bash
cd <ws>/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
USB_CONNECTOR_CHART=$(pwd)/usb_connector_chart.yml docker compose up robonet
```

**3. Arm server (Terminal 2).** Accepts arm commands on port 5556. Wait for `Action server is listening on port 5556`.
```bash
cd <ws>/src/sako_akil_duc_siddhant_comprobo_final/bridge_data_robot-main
docker compose exec robonet bash -lic "widowx_env_service --server"
```

**4. Build (host).** Rebuild after every code change.
```bash
cd <ws>
colcon build --packages-select lincoln_log_placer
source install/setup.bash
```

**5. Vision node (Terminal 3).** Reads the RealSense and publishes `/logs`. If it can't open the camera, set `CAMERA_INDEX` in `vision_node.py` to the RealSense color stream's `/dev/videoN` index.
```bash
ros2 run lincoln_log_placer vision_node
```

**6. Orchestrator (Terminal 4).** Reads `/logs` and drives the arm. It needs the venv's Python, so `ros2 run` won't work. Set `GROUND_Z` in `lincoln_log_orchestrator_node.py` first.
```bash
source /opt/ros/jazzy/setup.bash
source <ws>/install/setup.bash
USER_SITE=$(python3 -m site --user-site)
source <venv>/bin/activate
PYTHONPATH=$PYTHONPATH:$USER_SITE python -m lincoln_log_placer.lincoln_log_orchestrator_node
```

**Shutting down.** Ctrl+C the orchestrator and vision node, then put the arm to sleep and Ctrl+C the server and container:
```bash
docker compose exec robonet bash -lic "go_sleep"
```

## Contributers
- Siddhant Kulkarni 
- Dionysus Lively
- Duc Nguyen
- Akil Pugalenthi

## Project Website
https://glorb456.github.io/sako_akil_duc_siddhant_comprobo_final/