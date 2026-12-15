# Type x y z (meters, arm frame) and the gripper moves there pointing straight down, then prints where the
# arm actually ended up. Used to measure GROUND_Z in lincoln_log_orchestrator_node.py (RUNNING.md section 6).
# Needs the container and the arm server running, and the orchestrator stopped.
import logging
import time

import numpy as np
from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs

logging.getLogger().setLevel(logging.ERROR)
client = WidowXClient("localhost", 5556)


def arm_state():
    """The arm's (x y z roll pitch yaw gripper), or None while it is moving / not initialized"""
    obs = client.get_observation()
    return None if obs is None or len(obs["state"]) == 0 else obs["state"]


if arm_state() is None:
    print("initializing the arm (it moves to its start pose, ~10 s)...")
    params = dict(WidowXConfigs.DefaultEnvParams)
    params["camera_topics"] = []
    client.init(params, image_size=256)
    while arm_state() is None:
        time.sleep(1)

print("type: x y z   (e.g. 0.25 0 0.05), q to quit")
while True:
    line = input("> ").strip()
    if line == "q":
        break
    try:
        x, y, z = (float(v) for v in line.split())
    except ValueError:
        print("need 3 numbers")
        continue
    client.move(np.array([x, y, z, 0, np.pi / 2, 0]), blocking=True)  # gives up after 0.8 s, so wait below
    time.sleep(1)
    state = arm_state()
    while state is None:  # the server doesn't answer while the arm is moving
        time.sleep(0.5)
        state = arm_state()
    print(f"sent ({x:.3f}, {y:.3f}, {z:.3f})   arm is at ({state[0]:.3f}, {state[1]:.3f}, {state[2]:.3f})"
          f"   (if it didn't move, Terminal 2 says no IK solution: unreachable)")
