#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate',
               'gripper', 'left_finger', 'right_finger']
NEUTRAL = [0.0, -0.3, 0.6, 0.0, 0.3, 0.0, 0.0, 0.02, -0.02]
WIGGLE_JOINTS = {'waist': 0.4, 'shoulder': 0.2}
RATE_HZ = 30.0
PERIOD_S = 2.5


class SimWiggle(Node):
    def __init__(self):
        super().__init__('sim_wiggle_test')
        self.pub = self.create_publisher(JointState, '/wx250s/joint_states', 10)
        self.t0 = self.get_clock().now()
        self.create_timer(1.0 / RATE_HZ, self.tick)

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        phase = 2 * np.pi * t / PERIOD_S

        positions = list(NEUTRAL)
        for name, amplitude in WIGGLE_JOINTS.items():
            idx = JOINT_NAMES.index(name)
            positions[idx] = NEUTRAL[idx] + amplitude * np.sin(phase)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = positions
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimWiggle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
