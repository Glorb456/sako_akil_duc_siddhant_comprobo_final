#a finite state machine that switches between looking for log, picking up the log,
#moving towards the current structure, and placing the log on the structure
#localizes the robot in space, knows the current state of the log tower
#subscribes to : 'logs' (Float32MultiArray from vision_node)
#controls the arm : the WidowX runs ROS 1 inside the robonet docker container, so it can't be
#   reached with ROS 2 topics. Instead this node talks to the container's movement server
#   (`widowx_env_service --server`, port 5556) with WidowXClient, the same way teleop.py does.
#   See bridge_data_robot-main/STARTUP.md for starting the container and server.

import socket
from time import sleep
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs, WidowXStatus
from vision_node import log

from lincoln_log_placer.vision_node import logs_from_msg

ARM_IP = 'localhost'  # IP of the computer running the robonet container
ARM_PORT = 5556


class lincoln_log_orchestrator_node(Node):

    def __init__(self):
        super().__init__('lincoln_log_orchestrator_node')

        self.log_list = []  # latest list of log objects from vision_node
        self.gripper_open = 1.0  # 1.0 is open, 0.0 is closed

        self.arm = None
        self.arm_ready = self.start_arm()

        self.state = 0
        # 0: Searching for log
        # 1: Picking up log
        # 2: Moving towards log
        # 3: Placing log on structure 
        # 4: Resetting 

        self.log_list = []
        #informs next log and 



        self.create_subscription(Float32MultiArray, 'logs', self.process_logs, 10)
        self.get_logger().info('Orchestrator started')

    def start_arm(self):
        """ Connect to the arm's movement server and move the arm to its start pose,
            returns False if the server isn't running """
        # check the server is up first: if WidowXClient fails to connect, it freezes the
        # whole program when it gets cleaned up
        try:
            socket.create_connection((ARM_IP, ARM_PORT), timeout=1).close()
        except OSError:
            self.get_logger().warn(f'no arm server at {ARM_IP}:{ARM_PORT}, running without the arm')
            return False
        self.arm = WidowXClient(host=ARM_IP, port=ARM_PORT)

        env_params = dict(WidowXConfigs.DefaultEnvParams)
        env_params['camera_topics'] = []  # the camera is plugged into this computer, not the robot
        if self.arm.init(env_params, image_size=256) == WidowXStatus.NO_CONNECTION:
            self.get_logger().warn('arm server did not answer init, running without the arm')
            return False

        # step actions are relative to the pose recorded by a reset, so reset once first
        self.wait_for_arm()
        self.arm.reset()
        self.wait_for_arm()
        self.get_logger().info('Arm ready')
        return True

    def wait_for_arm(self):
        """ Block until the server answers again (it is silent while the arm is moving) """
        sleep(1)
        while self.arm.get_observation() is None:
            sleep(1)

    def move_arm(self, dx, dy, dz):
        """ Move the gripper by (dx, dy, dz) meters from where it is now """
        if self.arm_ready:
            self.arm.step_action(np.array([dx, dy, dz, 0, 0, 0, self.gripper_open]))

    def set_gripper(self, is_open):
        """ Open (1.0) or close (0.0) the gripper """
        self.gripper_open = is_open
        if self.arm_ready:
            self.arm.step_action(np.array([0, 0, 0, 0, 0, 0, self.gripper_open]))

    def process_logs(self, msg):
        """ Unpack the 'logs' message into a list of log objects """
        self.log_list = logs_from_msg(msg)

    def camera_to_arm(self, msg):
        pass
        #TODO

    def next_log_pickup(self, msg):
        #determines the next log's id 
        pass

    def next_log_place(self, msg):
        # determines the coordinates in robot frame for where log needs to go
        pass 

    def log_to_robot_location(self, msg):
        pass

    def rebuild_log_object(self, msg):
        pass

    def move_arm_to_position(self, x, y, zmsg):
        pass

    



def main(args=None):
    rclpy.init(args=args)
    node = lincoln_log_orchestrator_node()
    rclpy.spin(node)
    if node.arm is not None:
        node.arm.stop()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
