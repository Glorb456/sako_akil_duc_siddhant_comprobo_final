#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate',
               'gripper', 'left_finger', 'right_finger']
NEUTRAL = [0.0, -0.3, 0.6, 0.0, 0.3, 0.0, 0.0, 0.02, -0.02]

OPEN = {'gripper': 0.0, 'left_finger': 0.028, 'right_finger': -0.028}
CLOSED = {'gripper': 1.2, 'left_finger': 0.01, 'right_finger': -0.01}
APPROACH_PICKUP = {'waist': 0.8, 'shoulder': -0.4, 'elbow': 0.7, 'wrist_angle': 0.3}
AT_PICKUP = {'waist': 0.8, 'shoulder': 0.1, 'elbow': 0.9, 'wrist_angle': 0.6}
APPROACH_DROP = {'waist': -0.8, 'shoulder': -0.4, 'elbow': 0.7, 'wrist_angle': 0.3}
AT_DROP = {'waist': -0.8, 'shoulder': 0.1, 'elbow': 0.9, 'wrist_angle': 0.6}

PHASES = [
    ('start', {}),
    ('approach pickup', {**APPROACH_PICKUP, **OPEN}),
    ('descend to pickup', {**AT_PICKUP, **OPEN}),
    ('grasp', {**AT_PICKUP, **CLOSED}),
    ('lift', {**APPROACH_PICKUP, **CLOSED}),
    ('approach drop', {**APPROACH_DROP, **CLOSED}),
    ('descend to drop', {**AT_DROP, **CLOSED}),
    ('release', {**AT_DROP, **OPEN}),
    ('retreat', {**APPROACH_DROP, **OPEN}),
    ('back to neutral', {}),
]

TRANSITION_S = 1.5
HOLD_S = 1.0
RATE_HZ = 30.0


def phase_to_positions(overrides):
    positions = list(NEUTRAL)
    for name, value in overrides.items():
        positions[JOINT_NAMES.index(name)] = value
    return positions


class SimPickupDrop(Node):
    def __init__(self):
        super().__init__('sim_pickup_drop_test')
        self.pub = self.create_publisher(JointState, '/wx250s/joint_states', 10)
        self.targets = [phase_to_positions(overrides) for _, overrides in PHASES]
        self.phase_index = 0
        self.phase_start = self.get_clock().now()
        self.transitioning = True
        self.get_logger().info(f'phase: {PHASES[0][0]}')
        self.create_timer(1.0 / RATE_HZ, self.tick)

    def tick(self):
        now = self.get_clock().now()
        elapsed = (now - self.phase_start).nanoseconds * 1e-9

        if self.transitioning:
            start = self.targets[self.phase_index]
            end = self.targets[(self.phase_index + 1) % len(self.targets)]
            frac = min(elapsed / TRANSITION_S, 1.0)
            positions = [s + (e - s) * frac for s, e in zip(start, end)]
            if frac >= 1.0:
                self.transitioning = False
                self.phase_start = now
                self.phase_index = (self.phase_index + 1) % len(self.targets)
                self.get_logger().info(f'phase: {PHASES[self.phase_index][0]}')
        else:
            positions = self.targets[self.phase_index]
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
    node = SimPickupDrop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
