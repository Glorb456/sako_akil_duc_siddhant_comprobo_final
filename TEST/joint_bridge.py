import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
import roslibpy

WORKSPACE_MIN = (0.1, -0.15, -0.1)
WORKSPACE_MAX = (0.45, 0.25, 0.18)


class JointBridge(Node):
    def __init__(self):
        super().__init__('joint_bridge')
        self.pub = self.create_publisher(JointState, '/wx250s/joint_states', 10)
        self.ros1 = roslibpy.Ros(host='localhost', port=9090)
        self.ros1.run()
        self.topic = roslibpy.Topic(self.ros1, '/wx250s/joint_states', 'sensor_msgs/JointState')
        self.topic.subscribe(self.on_message)

        self.marker_pub = self.create_publisher(Marker, '/wx250s/workspace_bounds', 10)
        self.create_timer(1.0, self.publish_bounds)

        self.get_logger().info('joint_bridge up, relaying /wx250s/joint_states from rosbridge')

    def publish_bounds(self):
        m = Marker()
        m.header.frame_id = 'wx250s/base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'workspace_bounds'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = (WORKSPACE_MIN[0] + WORKSPACE_MAX[0]) / 2.0
        m.pose.position.y = (WORKSPACE_MIN[1] + WORKSPACE_MAX[1]) / 2.0
        m.pose.position.z = (WORKSPACE_MIN[2] + WORKSPACE_MAX[2]) / 2.0
        m.pose.orientation.w = 1.0
        m.scale.x = WORKSPACE_MAX[0] - WORKSPACE_MIN[0]
        m.scale.y = WORKSPACE_MAX[1] - WORKSPACE_MIN[1]
        m.scale.z = WORKSPACE_MAX[2] - WORKSPACE_MIN[2]
        m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.6, 1.0, 0.15
        self.marker_pub.publish(m)

    def on_message(self, msg):
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = msg['name']
        out.position = msg['position']
        out.velocity = msg.get('velocity', [])
        out.effort = msg.get('effort', [])
        self.pub.publish(out)

    def destroy_node(self):
        self.topic.unsubscribe()
        self.ros1.terminate()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JointBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
