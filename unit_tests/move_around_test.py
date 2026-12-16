#!/usr/bin/env python3
import socket
import time
import numpy as np

from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs

ARM_IP = 'localhost'
ARM_PORT = 5556

WORKSPACE_MIN = np.array([0.1, -0.15, -0.1])
WORKSPACE_MAX = np.array([0.45, 0.25, 0.18])
MOVE_DURATION = 1.5
SETTLE_DELAY = 2.0
POSITION_TOLERANCE = 0.02

WAYPOINTS = [
    WORKSPACE_MIN,
    [WORKSPACE_MIN[0], WORKSPACE_MIN[1], WORKSPACE_MAX[2]],
    [WORKSPACE_MIN[0], WORKSPACE_MAX[1], WORKSPACE_MAX[2]],
    [WORKSPACE_MAX[0], WORKSPACE_MAX[1], WORKSPACE_MAX[2]],
    [WORKSPACE_MAX[0], WORKSPACE_MIN[1], WORKSPACE_MIN[2]],
    (WORKSPACE_MIN + WORKSPACE_MAX) / 2.0,
]


def connect_arm():
    socket.create_connection((ARM_IP, ARM_PORT), timeout=1).close()
    arm = WidowXClient(host=ARM_IP, port=ARM_PORT)
    env_params = dict(WidowXConfigs.DefaultEnvParams)
    env_params['camera_topics'] = []
    arm.init(env_params, image_size=256)
    return arm


def get_ee_position(arm):
    obs = arm.get_observation()
    return None if obs is None else np.array(obs['state'][:3], dtype=np.float64)


def main():
    arm = connect_arm()
    arm.reset()
    time.sleep(1.0)

    for i, waypoint in enumerate(WAYPOINTS):
        target = np.asarray(waypoint, dtype=np.float64)
        pose = np.concatenate([target, [0, 0, 0]])
        status = arm.move(pose, duration=MOVE_DURATION, blocking=True)
        time.sleep(SETTLE_DELAY)

        actual = get_ee_position(arm)
        error = None if actual is None else np.linalg.norm(actual - target)
        ok = error is not None and error <= POSITION_TOLERANCE
        print(f'waypoint {i}: target={target} actual={actual} error={error} status={status} ok={ok}')

    arm.reset()
    arm.stop()


if __name__ == '__main__':
    main()
