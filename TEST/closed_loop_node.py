#!/usr/bin/env python3
import os
import socket
import numpy as np

from tag_detector import TagDetector
from world_model import WorldModel
from calibrate_camera_to_base import gripper_tcp_pose
from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs
from lincoln_log_placer.log_database import log_dict

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32, String

ARM_IP = 'localhost'
ARM_PORT = 5556
CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'camera_to_base.npz')
MAX_LOG_AGE_S = 2.0


class ClosedLoopNode(Node):

    def __init__(self):
        super().__init__('closed_loop_node')

        if not os.path.exists(CALIB_PATH):
            raise RuntimeError(f'{CALIB_PATH} not found, run calibrate_camera_to_base.py first')
        calib = np.load(CALIB_PATH)
        self.R, self.t = calib['R'], calib['t']

        self.detector = TagDetector()
        self.world = WorldModel(log_dict.keys())
        self.arm = None
        self.arm_ready = self._connect_arm()

        self.drift_pub = self.create_publisher(Float32, 'closed_loop/arm_drift', 10)
        self.status_pub = self.create_publisher(String, 'closed_loop/log_status', 10)
        self.create_timer(1.0 / 30.0, self.run_loop)
        self.get_logger().info(f'closed_loop_node up, tracking {len(log_dict)} logs, '
                                f'arm {"connected" if self.arm_ready else "NOT connected"}')

    def _connect_arm(self):
        try:
            socket.create_connection((ARM_IP, ARM_PORT), timeout=1).close()
        except OSError:
            self.get_logger().warn(f'no arm server at {ARM_IP}:{ARM_PORT}')
            return False
        self.arm = WidowXClient(host=ARM_IP, port=ARM_PORT)
        env_params = dict(WidowXConfigs.DefaultEnvParams)
        env_params['camera_topics'] = []
        self.arm.init(env_params, image_size=256)
        return True

    def to_robot_frame(self, p_cam):
        return self.R @ p_cam + self.t

    def to_robot_rotation(self, rot_cam):
        return self.R @ rot_cam

    def run_loop(self):
        frame = self.detector.read_frame()
        if frame is None:
            return
        tags = self.detector.detect(frame)

        for log_id, (id_a, id_b) in log_dict.items():
            if id_a not in tags or id_b not in tags:
                continue
            pos_a_cam, R_a = tags[id_a]
            pos_b_cam, R_b = tags[id_b]

            p1 = self.to_robot_frame(pos_a_cam)
            p2 = self.to_robot_frame(pos_b_cam)
            normal = self.to_robot_rotation(R_a[:, 2]) + self.to_robot_rotation(R_b[:, 2])
            normal /= np.linalg.norm(normal)

            self.world.update(log_id, p1, p2, normal)

        status = []
        for log_id in log_dict:
            belief = self.world.get(log_id)
            if belief is None:
                status.append(f'{log_id}:unseen')
            else:
                status.append(f'{log_id}:{"fresh" if belief.is_fresh(MAX_LOG_AGE_S) else "stale"}')
        self.status_pub.publish(String(data='\n'.join(status)))

        ee_cam, _ = gripper_tcp_pose(tags)
        if self.arm_ready and ee_cam is not None:
            ee_observed = self.to_robot_frame(ee_cam)
            obs = self.arm.get_observation()
            if obs is not None:
                ee_reported = np.array(obs['state'][:3], dtype=np.float64)
                self.drift_pub.publish(Float32(data=float(np.linalg.norm(ee_observed - ee_reported))))

    def get_log_pose(self, log_id, max_age_s=MAX_LOG_AGE_S):
        belief = self.world.get(log_id, max_age_s=max_age_s)
        return None if belief is None else (belief.midpoint, belief.normal)


def main(args=None):
    rclpy.init(args=args)
    node = ClosedLoopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.detector.release()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
