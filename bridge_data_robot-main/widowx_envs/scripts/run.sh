#!/bin/bash

bash $(dirname "$0")/setup.sh || exit 1

python_node_string='python_node:=false'
camera_string='realsense:=true'

source /opt/ros/noetic/setup.bash
source ~/interbotix_ws/devel/setup.bash
source ~/myenv/bin/activate

# the image installs moviepy 2.x, which needs Python 3.9+ and crashes widowx_env_service on this
# container's Python 3.8. A recreated container starts with it again, so put 1.0.3 back every start
pip show moviepy 2>/dev/null | grep -q '^Version: 1.0.3$' || pip install -q 'moviepy==1.0.3'

# using 'exec' here is very important because roslaunch needs to do some cleanup after it exits
# so when the container is killed the SIGTERM needs to be passed to roslaunch
exec roslaunch widowx_controller widowx_rs.launch \
    ${video_stream_provider_string} camera_connector_chart:=/tmp/camera_connector_chart \
    serial_no_camera1:=${REALSENSE_SERIAL} \
    python_node:=false realsense:=true
