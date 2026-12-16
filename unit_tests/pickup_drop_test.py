#!/usr/bin/env python3
import socket
import time
import numpy as np

from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs

ARM_IP = 'localhost'
ARM_PORT = 5556

PICKUP_XY = np.array([0.3, -0.1])
DROP_XY = np.array([0.3, 0.1])
APPROACH_Z = 0.15
GRASP_Z = 0.0

MOVE_DURATION = 1.5
SETTLE_DELAY = 1.5
GRIPPER_DELAY = 1.0
GRIPPER_OPEN = 1.0
GRIPPER_CLOSED = 0.0


def connect_arm():
    socket.create_connection((ARM_IP, ARM_PORT), timeout=1).close()
    arm = WidowXClient(host=ARM_IP, port=ARM_PORT)
    env_params = dict(WidowXConfigs.DefaultEnvParams)
    env_params['camera_topics'] = []
    arm.init(env_params, image_size=256)
    return arm


def move_to(arm, xy, z):
    pose = np.array([xy[0], xy[1], z, 0, 0, 0])
    status = arm.move(pose, duration=MOVE_DURATION, blocking=True)
    time.sleep(SETTLE_DELAY)
    return status


def main():
    arm = connect_arm()
    arm.reset()
    arm.move_gripper(GRIPPER_OPEN)
    time.sleep(1.0)

    print('approach pickup', move_to(arm, PICKUP_XY, APPROACH_Z))
    print('descend to pickup', move_to(arm, PICKUP_XY, GRASP_Z))

    arm.move_gripper(GRIPPER_CLOSED)
    time.sleep(GRIPPER_DELAY)
    print('gripper closed')

    print('lift', move_to(arm, PICKUP_XY, APPROACH_Z))
    print('approach drop', move_to(arm, DROP_XY, APPROACH_Z))
    print('descend to drop', move_to(arm, DROP_XY, GRASP_Z))

    arm.move_gripper(GRIPPER_OPEN)
    time.sleep(GRIPPER_DELAY)
    print('gripper opened')

    print('retreat', move_to(arm, DROP_XY, APPROACH_Z))

    arm.reset()
    arm.stop()


if __name__ == '__main__':
    main()
