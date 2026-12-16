#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate',
               'gripper', 'left_finger', 'right_finger']
NEUTRAL = [0.0, -0.3, 0.6, 0.0, 0.3, 0.0, 0.0, 0.02, -0.02]

WAYPOINTS = [
    {},
    {'waist': 1.2, 'shoulder': -0.5, 'elbow': 0.8, 'wrist_angle': 0.4},
    {'waist': -1.2, 'shoulder': -0.5, 'elbow': 0.8, 'wrist_angle': 0.4},
    {'waist': 0.0, 'shoulder': -0.9, 'elbow': 0.3, 'wrist_angle': -0.2},
    {'waist': 0.0, 'shoulder': 0.4, 'elbow': 1.1, 'wrist_angle': 0.9},
]

TRANSITION_S = 2.0
HOLD_S = 1.0
RATE_HZ = 30.0


def waypoint_to_positions(waypoint):
    positions = list(NEUTRAL)
    for name, value in waypoint.items():
        positions[JOINT_NAMES.index(name)] = value
    return positions


class SimMoveAround(Node):
    def __init__(self):
        super().__init__('sim_move_around_test')
        self.pub = self.create_publisher(JointState, '/wx250s/joint_states', 10)
        self.targets = [waypoint_to_positions(w) for w in WAYPOINTS]
        self.wp_index = 0
        self.phase_start = self.get_clock().now()
        self.transitioning = True
        self.create_timer(1.0 / RATE_HZ, self.tick)

    def current_start_end(self):
        start = self.targets[self.wp_index]
        end = self.targets[(self.wp_index + 1) % len(self.targets)]
        return start, end

    def tick(self):
        now = self.get_clock().now()
        elapsed = (now - self.phase_start).nanoseconds * 1e-9

        if self.transitioning:
            start, end = self.current_start_end()
            frac = min(elapsed / TRANSITION_S, 1.0)
            positions = [s + (e - s) * frac for s, e in zip(start, end)]
            if frac >= 1.0:
                self.transitioning = False
                self.phase_start = now
                self.wp_index = (self.wp_index + 1) % len(self.targets)
        else:
            positions = self.targets[self.wp_index]
            if elapsed >= HOLD_S:
                self.transitioning = True
                self.phase_start = now

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = JOINT_NAMES
        msg.position = positions
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimMoveAround()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
