# a finite state machine that loops between looking for a log, picking it up, and placing it
# on the structure, until the structure is tall enough and it is done
#   look for log -> move to & pick up log -> move to location & place log -> (look for log again | done)
# localizes the robot in space, knows the current state of the log tower
# subscribes to : 'logs' (Float32MultiArray from vision_node)
# controls the arm : the WidowX runs ROS 1 inside the robonet docker container, so it can't be
#   reached with ROS 2 topics. Instead this node talks to the container's movement server
#   (`widowx_env_service --server`, port 5556) with WidowXClient, the same way teleop.py does.
#   See bridge_data_robot-main/STARTUP.md for starting the container and server.

from copy import copy
import socket
from time import sleep
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32MultiArray
from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs, WidowXStatus
from lincoln_log_placer.vision_node import log, logs_from_msg

ARM_IP = "localhost"  # IP of the computer running the robonet container
ARM_PORT = 5556
TARGET_HEIGHT = (
    2  # number of layers to build before it is done  #TODO pick the real height
)

# FSM states
LOOK_FOR_LOG = 0  # wait until there is a log to pick up
PICK_UP_LOG = 1  # move to & pick up log
PLACE_LOG = 2  # move to location & place log
DONE = 3  # structure finished, stop the arm


class lincoln_log_orchestrator_node(Node):

    def __init__(self):
        super().__init__("lincoln_log_orchestrator_node")

        self.log_list = []  # latest list of log objects from vision_node (camera frame)
        self.last_seen_logs = (
            {}
        )  # log number -> log where it was last seen (camera frame)
        self.next_log = None  # number of the log being picked up and placed
        self.gripper_open = 1.0  # 1.0 is open, 0.0 is closed

        self.arm = None
        self.arm_ready = self.start_arm()
        self.cam_to_arm = (
            self.calibrate_camera_to_arm()
        )  # (R, t) from camera frame to arm frame

        self.target_height = TARGET_HEIGHT
        self.state = LOOK_FOR_LOG

        self.next_avail_struct_pos = 0
        # When facing structure from the front
        # 0:left
        # 1:right
        # 2:back
        # 3:front
        self.curr_layer = 0
        # 0 means 2 baseplates and 2 regular logs

        self.create_timer(0.1, self.run_loop)
        self.create_subscription(Float32MultiArray, "logs", self.process_logs, 10)
        self.get_logger().info("Orchestrator started")

    def run_loop(self):  # Siddhant
        """One step of the FSM, follows the whiteboard diagram"""
        if self.state == LOOK_FOR_LOG:
            # look for log: wait until there is a log that is not in the structure yet
            self.next_log = self.next_log_pickup()
            if self.next_log is not None:
                self.state = PICK_UP_LOG
        elif self.state == PICK_UP_LOG:
            # code for moving arm and picking log up
            self.set_gripper(1.0)  # open gripper
            robot_log = self.log_to_robot_location(self.last_seen_logs[self.next_log])
            grasp_pose = self.compute_grasp_pose(robot_log)
            if grasp_pose is None:
                self.get_logger().warn(
                    f"no grasp pose for log {self.next_log}, looking again",
                    throttle_duration_sec=2.0,
                )
                self.state = LOOK_FOR_LOG
                return
            # Getting values from grasp
            x = grasp_pose[0]
            y = grasp_pose[1]
            z = grasp_pose[2]
            yaw = grasp_pose[3]

            # move to above the log, lower onto it, close gripper, go to neutral
            self.move_arm_to_position(x, y, z + 0.04, 0, 0, yaw)  # move above log
            self.move_arm_to_position(x, y, z + 0.01, 0, 0, yaw)  # lower onto log
            self.set_gripper(0.0)  # close gripper
            self.go_to_neutral()

            # Switching to next state
            self.state = PLACE_LOG

        elif self.state == PLACE_LOG:
            # robot frame placement loc -> calculate robot placement location -> execute placement -> neutral pos
            place_loc = self.next_log_place()
            place_pose = self.compute_place_pose(place_loc)
            if place_pose is None:
                self.get_logger().warn(
                    f"no place pose for log {self.next_log}", throttle_duration_sec=2.0
                )
                return
            self.place_log(place_pose)
            self.go_to_neutral()

            # the log is in the structure now, move on to the next spot
            self.last_seen_logs[self.next_log].in_structure = 1.0
            self.next_log = None
            self.next_avail_struct_pos += 1
            if self.next_avail_struct_pos > 3:
                self.next_avail_struct_pos = 0
                self.curr_layer += 1

            if self.curr_layer >= self.target_height:
                self.state = DONE
            else:
                self.state = LOOK_FOR_LOG

        elif self.state == DONE:
            if self.arm_ready:
                self.arm.stop()
                self.arm_ready = False
                self.get_logger().info("Structure done")
            # TODO shut down all of the nodes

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
        # TODO, add yaw argument (or use move_arm_to_position to go straight to x, y, z coords)

    def process_logs(self, msg):
        """Unpack the 'logs' message into a list of log objects and remember where each was last seen"""
        self.log_list = logs_from_msg(msg)
        self.store_log_positions(self.log_list)

    # helper functions

    def set_gripper(self, is_open):
        """Open (1.0) or close (0.0) the gripper"""
        self.gripper_open = is_open
        if self.arm_ready:
            self.arm.step_action(np.array([0, 0, 0, 0, 0, 0, self.gripper_open]))

    def go_to_neutral(self):  # Duc
        # moves the arm back to its neutral pose (self.arm.reset() then self.wait_for_arm()) after a pickup or placement,
        # out of the camera's view so the next log can be seen
        pass
        # TODO

    def get_arm_pose(self):  # Duc
        # returns self.arm.get_observation returns (x y x roll pitch yaw gripper) or None
        pass

    def move_arm_to_position(self, x, y, z, roll=0, pitch=0, yaw=0):  # Duc
        # move and orient the end effector to x, y, z and yaw in robot arm frame
        self.arm.move(np.array([x, y, z, roll, pitch, yaw]), blocking=True)

    def calibrate_camera_to_arm(self):  # Sako
        # arm to camera calibration: finds the rotation R and translation t from camera frame to robot arm frame
        # (or loads them from a saved file) and returns (R, t)
        pass
        # TODO

    def camera_to_arm(self, point):  # Sako
        # transforms one (x y z) point from camera frame into robot arm frame with R @ p + t, using the rotation R and translation t from self.cam_to_arm
        pass
        # TODO

    def log_to_robot_location(self, cam_log):  # Sako
        # turns a whole log object from camera frame into robot arm frame: p1 and p2 go through camera_to_arm, vec only gets rotated (no translation since it is a direction), in_structure and visible are kept
        pass

    def store_log_positions(self, logs):  # Siddhant
        for log_id, observed_log in enumerate(logs, start=1):
            if observed_log.visible != 1.0:
                continue
            stored_log = copy(observed_log)
            previous_log = self.last_seen_logs.get(log_id)
            if previous_log is not None:
                stored_log.in_structure = previous_log.in_structure
            self.last_seen_logs[log_id] = stored_log

    def next_log_pickup(self):  # Siddhant
        baseplate_ids = (1, 2)
        needs_baseplate = self.curr_layer == 0 and self.next_avail_struct_pos < 2
        for log_id, seen_log in self.last_seen_logs.items():
            if not seen_log.in_structure and (log_id in baseplate_ids) == needs_baseplate:
                return log_id
        return None

    def compute_grasp_pose(self, robot_log):  # Akil
        # calculate robot pickup location: takes a log in robot arm frame and returns the (x y z roll pitch yaw) the gripper needs to grab it: center is the midpoint of the two tags moved down by the log radius along vec, yaw is perpendicular to the log so the gripper closes across it
        pass

    def next_log_place(self):  # Akil
        # robot frame placement loc: determines the coordinates in robot frame for where the log needs to go,
        # from self.next_avail_struct_pos and self.curr_layer
        pass
        # TODO

    def compute_place_pose(self, place_loc):  # Akil
        # calculate robot placement location: takes the placement location from next_log_place and returns the (x y z yaw)
        # the gripper needs to be at to set the log down there (yaw lines the log up with its side of the structure)
        pass
        # TODO

    # FSM actions

    def pick_up_log(self, grasp_pose):  # Duc
        # execute pickup: opens the gripper, moves above grasp_pose, lowers onto the log and closes the gripper
        # (uses move_arm_to_position and set_gripper)
        pass

    def place_log(self, place_pose):  # Duc
        # execute placement: moves above place_pose, lowers the log onto the structure and opens the gripper
        # (uses move_arm_to_position and set_gripper)
        pass


def main(args=None):
    rclpy.init(args=args)
    node = lincoln_log_orchestrator_node()
    try:
        rclpy.spin(node)

    # cleanly resets and shuts down arm
    except (KeyboardInterrupt, ExternalShutdownException):
        if node.arm_ready:
            node.arm.reset()
            node.arm.stop()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
