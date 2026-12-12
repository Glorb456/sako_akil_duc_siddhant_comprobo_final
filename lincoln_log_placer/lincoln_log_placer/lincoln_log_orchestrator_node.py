# a finite state machine that switches between looking for log, picking up the log,
# moving towards the current structure, and placing the log on the structure
# localizes the robot in space, knows the current state of the log tower
# subscribes to : 'logs' (Float32MultiArray from vision_node)
# controls the arm : the WidowX runs ROS 1 inside the robonet docker container, so it can't be
#   reached with ROS 2 topics. Instead this node talks to the container's movement server
#   (`widowx_env_service --server`, port 5556) with WidowXClient, the same way teleop.py does.
#   See bridge_data_robot-main/STARTUP.md for starting the container and server.

from rclpy.executors import ExternalShutdownException
from time import sleep
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs, WidowXStatus
from lincoln_log_placer.vision_node import log, logs_from_msg

ARM_IP = "localhost"  # IP of the computer running the robonet container
ARM_PORT = 5556


class lincoln_log_orchestrator_node(Node):

    def __init__(self):
        super().__init__("lincoln_log_orchestrator_node")

        self.log_list = []  # latest list of log objects from vision_node
        self.gripper_open = 1.0  # 1.0 is open, 0.0 is closed

        self.arm = None
        self.arm_ready = self.start_arm()

        self.target_height

        self.state = 0
        # 0: Searching for log
        # 1: Pick up log
        # 2: Place log
        # 3: Done

        self.log_list = []
        # informs next log and

        self.next_avail_struct_pos = 0
        # When facing structure from the front
        # 0:left
        # 1:right
        # 2:back
        # 3:front
        self.curr_layer = 0
        # 0 means 2 baseplates and 2 regular logs

        self.next_log_pos = None

        self.create_timer(0.1, self.run_loop)
        self.create_subscription(Float32MultiArray, "logs", self.process_logs, 10)
        self.get_logger().info("Orchestrator started")

    def run_loop(self):  # Siddhant
        if self.state == 0:
            self.process_logs()
            if self.log_list.size == 0:
                self.state == 0
        elif self.state == 1:
            if self.next_log_pose is not None:
                # Get position from code
                self.move_arm_to_position()  # move to logs position
                self.set_gripper(0.0)  # close gripper
                self.arm.reset()
            else:
                self.state = 0
        elif self.state == 2:
            if self.next_log_pose is not None:
                self.move_arm_to_position()  # move to logs position
            else:
                self.state = 0
        elif self.state == 3:
            self.pick_up_log()
        elif self.state == 4:
            self.arm.reset()
            if self.curr_layer > self.target_height:
                self.state = 5
        elif self.state == 5:
            self.arm.stop()
            # shut down all of the nodes

    def start_arm(self):
        """Connect to the arm's movement server and move the arm to its start pose,
        returns False if the server isn't running"""
        # check the server is up first: if WidowXClient fails to connect, it freezes the
        # whole program when it gets cleaned up
        try:
            socket.create_connection((ARM_IP, ARM_PORT), timeout=1).close()
        except OSError:
            self.get_logger().warn(
                f"no arm server at {ARM_IP}:{ARM_PORT}, running without the arm"
            )
            return False
        self.arm = WidowXClient(host=ARM_IP, port=ARM_PORT)

        env_params = dict(WidowXConfigs.DefaultEnvParams)
        env_params["camera_topics"] = (
            []
        )  # the camera is plugged into this computer, not the robot
        if self.arm.init(env_params, image_size=256) == WidowXStatus.NO_CONNECTION:
            self.get_logger().warn(
                "arm server did not answer init, running without the arm"
            )
            return False

        # step actions are relative to the pose recorded by a reset, so reset once first
        self.wait_for_arm()
        self.arm.reset()
        self.wait_for_arm()
        self.get_logger().info("Arm ready")
        return True

    def wait_for_arm(self):
        """Block until the server answers again (it is silent while the arm is moving)"""
        sleep(1)
        while self.arm.get_observation() is None:
            sleep(1)

    def move_arm(self, dx, dy, dz):
        """Move the gripper by (dx, dy, dz) meters from where it is now"""
        if self.arm_ready:
            self.arm.step_action(np.array([dx, dy, dz, 0, 0, 0, self.gripper_open]))
        # TODO, add yaw argument and possibly replace with helper function to make robot go straight to x, y, z coords

    def set_gripper(self, is_open):
        """Open (1.0) or close (0.0) the gripper"""
        self.gripper_open = is_open
        if self.arm_ready:
            self.arm.step_action(np.array([0, 0, 0, 0, 0, 0, self.gripper_open]))

    def process_logs(self, msg):
        """Unpack the 'logs' message into a list of log objects"""
        self.log_list = logs_from_msg(msg)

    # helper functions

    def get_arm_pose(self, msg):  # Duc
        # returns self.arm.get_observation returns (x y x roll pitch yaw gripper) or None
        pass

    def camera_to_arm(self, msg):  # Sako
        # transforms one (x y z) point from camera frame into robot arm frame with R @ p + t, using the rotation R and translation t from the camera to arm calibration
        pass
        # TODO

    def compute_grasp_pose(self, msg):  # Akil
        # takes a log in robot arm frame and returns the (x y z yaw) the gripper needs to grab it: center is the midpoint of the two tags moved down by the log radius along vec, yaw is perpendicular to the log so the gripper closes across it
        pass

    def move_arm_to_position(self, x, y, z, roll, pitch, yaw):  # Duc
        # based on the position of log given by next_log_pickup, move and orient the endifector to x, y, z and yaw of log
        if self.arm_ready:
            self.arm.move(np.array([x, y, z, roll, pitch, yaw]), blocking=True)

    def next_log_place(self, msg):  # Akil
        # determines the coordinates in robot frame for where log needs to go
        pass
        # TODO

    # FSM states

    def next_log_pickup(self, msg):  # Siddhant
        # determines the next log to pick up's id
        pass
        # TODO

    def log_to_robot_location(self, msg):  # Sako
        # turns a whole log object from camera frame into robot arm frame: p1 and p2 go through camera_to_arm, vec only gets rotated (no translation since it is a direction), in_structure and visible are kept
        pass

    def pick_up_log(self, msg):  # Duc
        # uses stored log pose information to orient and pick up log
        pass

    def place_log(self, msg):  # Duc
        # uses structure height (calculated from constant lincoln log height and next log position) to direct arm to place log

        pass


def main(args=None):
    rclpy.init(args=args)
    node = lincoln_log_orchestrator_node()
    try:
        rclpy.spin(node)

    # cleanly resets and shuts down arm
    except (KeyboardInterrupt, ExternalShutdownException):
        node.arm.reset()
        node.arm.stop()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
