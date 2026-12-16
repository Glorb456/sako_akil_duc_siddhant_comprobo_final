#!/usr/bin/env python3
import socket
import time
import numpy as np

from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs

ARM_IP = 'localhost'
ARM_PORT = 5556
CENTER = np.array([0.3, 0.0, 0.15])
AMPLITUDE = np.array([0.0, 0.08, 0.05])
CYCLES = 3
STEPS_PER_CYCLE = 12
STEP_DELAY = 0.2


def connect_arm():
    socket.create_connection((ARM_IP, ARM_PORT), timeout=1).close()
    arm = WidowXClient(host=ARM_IP, port=ARM_PORT)
    env_params = dict(WidowXConfigs.DefaultEnvParams)
    env_params['camera_topics'] = []
    arm.init(env_params, image_size=256)
    return arm


def main():
    arm = connect_arm()
    arm.reset()
    time.sleep(1.0)

    for cycle in range(CYCLES):
        for i in range(STEPS_PER_CYCLE):
            theta = 2 * np.pi * i / STEPS_PER_CYCLE
            offset = AMPLITUDE * np.sin(theta)
            pose = np.concatenate([CENTER + offset, [0, 0, 0]])
            status = arm.move(pose, duration=STEP_DELAY, blocking=False)
            print(f'cycle {cycle} step {i}: pose={pose[:3]} status={status}')
            time.sleep(STEP_DELAY)

    arm.reset()
    arm.stop()


if __name__ == '__main__':
    main()
