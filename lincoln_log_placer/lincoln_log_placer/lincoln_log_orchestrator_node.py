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
    4  # number of layers to build before it is done  #TODO pick the real height
)
GRIPPER_DOWN = np.pi / 2  # pitch for move(): its roll/pitch/yaw are absolute, and pitch pi/2 points the gripper down
BASEPLATE_IDS = (1, 2)  # baseplate logs: never picked up, they define where the structure is
BASEPLATE_MAX_STAGGER = 0.03  # meters: baseplates further apart than this along their length aren't side by side
BASEPLATE_MAX_ANGLE = 15  # degrees: baseplates further than this from parallel aren't believed

# Heights (meters, arm frame). Vision's z is too noisy (+-2 cm) for a log this small, so it is not used:
# every z the arm goes to is GROUND_Z plus fixed steps. Vision is only used for x, y and yaw.
GROUND_Z = -0.014  # the z the arm reports with its fingertips touching the table, measured 2026-12-14 with teleop
#   (RUNNING.md section 6). If the gripper hits the table, the motors' sag needs adding: see the check there
GRASP_HEIGHT = 0.005  # TODO tune: how far above GROUND_Z the gripper closes on a log lying on the table
BASE_STEP = .0081  # a log on the first course (across the baseplates) sits this much higher than a log on the table
STACK_STEP = .009  # each course after that sits this much higher than the one below it
DROP_HEIGHT = 0.005  # let go of the log this much higher than where it should end up
APPROACH_HEIGHT = 0.04  # go to this far above the pickup/place height first, then straight down
REACH_TOLERANCE = 0.03  # a move that ends further than this from its target failed (usually "no IK solution")

# FSM states
LOOK_FOR_LOG = 0  # wait until there is a log to pick up
PICK_UP_LOG = 1  # move to & pick up log
PLACE_LOG = 2  # move to location & place log
DONE = 3  # structure finished, stop the arm
STATE_NAMES = {LOOK_FOR_LOG: "LOOK_FOR_LOG", PICK_UP_LOG: "PICK_UP_LOG", PLACE_LOG: "PLACE_LOG", DONE: "DONE"}
STATE_LOG_PERIOD = 2.0  # seconds between "current state" debug messages


class lincoln_log_orchestrator_node(Node):

    def __init__(self):
        super().__init__("lincoln_log_orchestrator_node")
        if GROUND_Z is None:  # stop before the arm moves: without it every pickup/place height is a guess
            raise RuntimeError("GROUND_Z is not set: measure it (RUNNING.md section 6) and set it at the "
                               "top of lincoln_log_orchestrator_node.py")
        self.get_logger().info(
            f"heights: ground {GROUND_Z:.4f}, pickup {GROUND_Z + GRASP_HEIGHT:.4f}, "
            f"first course {GROUND_Z + GRASP_HEIGHT + BASE_STEP:.4f}, +{STACK_STEP} per course after that"
        )

        self.log_list = []  # latest list of log objects from vision_node (camera frame)
        self.last_seen_logs = (
            {}
        )  # log number -> log where it was last seen (camera frame)
        self.next_log = None  # number of the log being picked up and placed
        self.unreachable_logs = set()  # logs the arm couldn't get to: not tried again
        self.gripper_open = 1.0  # 1.0 is open, 0.0 is closed

        self.arm = None
        self.arm_ready = self.start_arm()
        self.cam_to_arm = (
            self.calibrate_camera_to_arm()
        )  # (R, t) from camera frame to arm frame

        self.target_height = TARGET_HEIGHT
        self.state = LOOK_FOR_LOG

        # positions in one layer, when facing the structure from the robot:
        # 0:left  (on baseplate 1's line, parallel to the baseplates)
        # 1:right (on baseplate 2's line, parallel to the baseplates)
        # 2:back  (far end, perpendicular to the baseplates)
        # 3:front (near end, perpendicular to the baseplates)
        # layer 0 already has the baseplates at 0 and 1, so the first log goes to 2
        self.next_avail_struct_pos = 2
        self.curr_layer = 0
        # 0 means 2 baseplates and 2 regular logs
        self.structure = None  # where the structure is, worked out from the baseplates (see structure_frame)

        self.create_timer(0.1, self.run_loop)
        self.create_subscription(Float32MultiArray, "logs", self.process_logs, 10)
        self.get_logger().info(f"Orchestrator started in state {STATE_NAMES[self.state]}")

    def set_state(self, new_state):
        """Change the FSM state and log the transition"""
        if new_state != self.state:
            self.get_logger().info(f"state {STATE_NAMES[self.state]} -> {STATE_NAMES[new_state]}")
        self.state = new_state

    def run_loop(self):  # Siddhant
        """One step of the FSM, follows the whiteboard diagram"""
        self.get_logger().info(f"current state: {STATE_NAMES[self.state]}",
                               throttle_duration_sec=STATE_LOG_PERIOD)
        if self.state == LOOK_FOR_LOG:
            # look for log: wait until there is a log that is not in the structure yet
            self.next_log = self.next_log_pickup()
            if self.next_log is not None:
                self.get_logger().info(f"[LOOK_FOR_LOG] picked log {self.next_log}")
                self.set_state(PICK_UP_LOG)
            else:
                self.get_logger().info(
                    f"[LOOK_FOR_LOG] no log to pick up yet, logs seen so far: {sorted(self.last_seen_logs)}",
                    throttle_duration_sec=STATE_LOG_PERIOD,
                )
        elif self.state == PICK_UP_LOG:
            # code for moving arm and picking log up
            self.get_logger().info("[PICK_UP_LOG] opening gripper")
            self.set_gripper(1.0)  # open gripper
            robot_log = self.log_to_robot_location(self.last_seen_logs[self.next_log])
            grasp_pose = self.compute_grasp_pose(robot_log)
            if grasp_pose is None:
                self.get_logger().warn(
                    f"no grasp pose for log {self.next_log}, looking again",
                    throttle_duration_sec=2.0,
                )
                self.set_state(LOOK_FOR_LOG)
                return
            # Getting values from grasp
            x = grasp_pose[0]
            y = grasp_pose[1]
            z = grasp_pose[2]
            yaw = grasp_pose[3]
            self.get_logger().info(
                f"[PICK_UP_LOG] log {self.next_log} grasp pose x={x:.3f} y={y:.3f} z={z:.3f} "
                f"yaw={np.degrees(yaw):.0f}deg"
            )

            # move to above the log, lower onto it, close gripper, go to neutral.
            # If the arm can't get there, don't close the gripper in mid-air: skip this log
            self.get_logger().info("[PICK_UP_LOG] moving above log")
            reached = self.move_arm_to_position(x, y, z + APPROACH_HEIGHT, 0, GRIPPER_DOWN, yaw)  # move above log
            if reached:
                self.get_logger().info("[PICK_UP_LOG] lowering onto log")
                reached = self.move_arm_to_position(x, y, z, 0, GRIPPER_DOWN, yaw)  # lower onto log
            if not reached:
                self.get_logger().error(
                    f"[PICK_UP_LOG] arm couldn't reach log {self.next_log}, skipping it from now on")
                self.unreachable_logs.add(self.next_log)
                self.go_to_neutral()
                self.set_state(LOOK_FOR_LOG)
                return
            self.get_logger().info("[PICK_UP_LOG] closing gripper")
            self.set_gripper(0.0)  # close gripper
            self.get_logger().info("[PICK_UP_LOG] going to neutral")
            self.go_to_neutral()
            # Switching to next state
            self.set_state(PLACE_LOG)

        elif self.state == PLACE_LOG:
            # robot frame placement loc -> calculate robot placement location -> execute placement -> neutral pos
            place_loc = self.next_log_place()
            place_pose = self.compute_place_pose(place_loc)
            if place_pose is None:
                self.get_logger().warn(
                    f"no place pose for log {self.next_log}", throttle_duration_sec=2.0
                )
                return
            if not self.place_log(place_pose):
                # couldn't get to the spot: keep holding the log and stop, rather than drop it somewhere wrong
                self.get_logger().error(
                    f"[PLACE_LOG] arm couldn't reach the spot for log {self.next_log}, stopping (log still held)")
                self.go_to_neutral()
                self.set_state(DONE)
                return
            self.go_to_neutral()

            # the log is in the structure now, move on to the next spot
            self.last_seen_logs[self.next_log].in_structure = 1.0
            self.next_log = None
            self.next_avail_struct_pos += 1
            if self.next_avail_struct_pos > 3:
                self.next_avail_struct_pos = 0
                self.curr_layer += 1

            self.get_logger().info(
                f"[PLACE_LOG] placed, next spot {self.next_avail_struct_pos} on layer {self.curr_layer}"
            )
            if self.curr_layer >= self.target_height:
                self.set_state(DONE)
            else:
                self.set_state(LOOK_FOR_LOG)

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
        # the first init takes ~10 s, longer than the client's 0.8 s timeout, so it always returns
        # NO_CONNECTION even when it works: don't check it, wait_for_arm below waits for the server instead
        self.arm.init(env_params, image_size=256)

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
            self.arm.move_gripper(self.gripper_open)
            self.wait_for_arm()  # wait for the moves queued before it to finish
            sleep(1)  # the gripper command returns before the fingers finish moving

    def go_to_neutral(self):  # Duc
        # moves the arm back to its neutral pose after a pickup or placement,
        # out of the camera's view so the next log can be seen
        # (not self.arm.reset(): it opens the gripper first and would drop the log)
        self.move_arm_to_position(0.3, 0.0, 0.15, 0, GRIPPER_DOWN, 0)  # same spot reset() goes to

    def get_arm_pose(self):  # Duc
        # returns self.arm.get_observation returns (x y x roll pitch yaw gripper) or None
        if not self.arm_ready:
            return None
        obs = self.arm.get_observation()
        return None if obs is None else obs["state"]

    def move_arm_to_position(self, x, y, z, roll=0, pitch=0, yaw=0):  # Duc
        # move and orient the end effector to x, y, z and yaw in robot arm frame.
        # Returns True if the arm got there (or there is no arm), False if it didn't
        if not self.arm_ready:
            return True
        if z < GROUND_Z:  # GROUND_Z is the floor: never send the gripper below the table
            self.get_logger().warn(f"move target z={z:.3f} is below GROUND_Z={GROUND_Z:.3f}, using GROUND_Z")
            z = GROUND_Z
        if pitch == GRIPPER_DOWN:
            yaw = self.least_twist_yaw(x, y, yaw)
        self.arm.move(np.array([x, y, z, roll, pitch, yaw]), blocking=True)
        self.wait_for_arm()  # move() gives up after 0.8 s while the arm is still moving
        # the server silently skips poses it can't reach ("no IK solution found"), so check where the arm ended up
        pose = self.get_arm_pose()
        if pose is None:
            return True  # can't tell, assume it worked
        error = np.linalg.norm(np.array(pose[:3]) - np.array([x, y, z]))
        msg = (f"move target ({x:.3f}, {y:.3f}, {z:.3f}) yaw {np.degrees(yaw):.0f}deg, arm reached "
               f"({pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.3f}), off by {error * 100:.1f} cm")
        if error > REACH_TOLERANCE:
            self.get_logger().warn(msg + ": didn't get there (Terminal 2 says if it was 'no IK solution')")
            return False
        self.get_logger().info(msg)
        return True

    def least_twist_yaw(self, x, y, yaw):
        # a log looks the same turned 180 deg, so the gripper can grab it at yaw or yaw + 180 deg. Pick the one
        # closest to the direction the arm points (waist angle): the wrist then turns less than 90 deg, which
        # the arm's IK solves much more often
        waist = np.arctan2(y, x)
        twist = (yaw - waist + np.pi / 2) % np.pi - np.pi / 2  # wrist turn, in [-90, 90) deg
        return waist + twist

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
        return cam_log  # for now vision_node already publishes the logs in the robot frame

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
        # returns the number of the next log to pick up, or None if there isn't one.
        # logs 1 and 2 are the baseplate logs: they stay where they are and are never picked up
        for log_id, seen_log in self.last_seen_logs.items():
            if log_id in BASEPLATE_IDS or log_id in self.unreachable_logs:
                continue
            if not seen_log.in_structure:
                return log_id
        return None

    def compute_grasp_pose(self, robot_log):  # Akil
        # calculate robot pickup location: takes a log in robot arm frame and returns the (x y z yaw) the gripper
        # closes at to grab it: x, y is the midpoint of the two tags, z is the fixed table pickup height
        # (the log lies on the table, vision's z is ignored), yaw makes the gripper close across the log
        mid = (np.array(robot_log.p1) + np.array(robot_log.p2)) / 2.0
        vec = np.array(robot_log.p1) - np.array(robot_log.p2)
        # with the gripper pointing down the fingers close along its y axis, so yaw = the log's heading
        # makes them close across the log. A log looks the same both ways round: keep yaw in [-90, 90) deg
        yaw = (np.arctan2(vec[1], vec[0]) + np.pi / 2) % np.pi - np.pi / 2
        return (mid[0], mid[1], GROUND_Z + GRASP_HEIGHT, yaw)

    def structure_frame(self):  # Akil
        # works out where the structure is from the two baseplate logs (robot frame), once, and remembers it:
        #   u      : unit vector along the baseplates (xy)
        #   lines  : {0: xy of baseplate 1's line, 1: xy of baseplate 2's line}   (parallel positions)
        #   ends   : {2: xy of the far end, 3: xy of the near end}                (perpendicular positions)
        # (no height: heights come from GROUND_Z, see next_log_place)
        # returns None until both baseplates have been seen
        if self.structure is not None:
            return self.structure
        if any(b not in self.last_seen_logs for b in BASEPLATE_IDS):
            self.get_logger().warn(
                f"[PLACE_LOG] baseplates {BASEPLATE_IDS} not both seen yet (seen: {sorted(self.last_seen_logs)})",
                throttle_duration_sec=2.0,
            )
            return None
        b1, b2 = (self.last_seen_logs[b] for b in BASEPLATE_IDS)
        m1 = (np.array(b1.p1) + np.array(b1.p2)) / 2.0  # baseplate midpoints
        m2 = (np.array(b2.p1) + np.array(b2.p2)) / 2.0
        d1 = (np.array(b1.p1) - np.array(b1.p2))[:2]  # baseplate directions (xy)
        d2 = (np.array(b2.p1) - np.array(b2.p2))[:2]
        if np.dot(d1, d2) < 0:
            d2 = -d2  # point both the same way before averaging
        u = (d1 + d2) / np.linalg.norm(d1 + d2)  # along the baseplates
        w = np.array([-u[1], u[0]])  # across the baseplates
        center = (m1[:2] + m2[:2]) / 2.0
        half_span = abs(np.dot(m1[:2] - m2[:2], w)) / 2.0  # half the gap between the baseplates
        # sanity check: the baseplates should be parallel and side by side (not shifted along their length).
        # If not, vision has one of them wrong (or they really are misplaced): don't build on it, check again
        # next loop with newer positions
        stagger = abs(np.dot(m1[:2] - m2[:2], u))
        angle = np.degrees(np.arccos(np.clip(abs(np.dot(d1, d2)) / (np.linalg.norm(d1) * np.linalg.norm(d2)), 0, 1)))
        if stagger > BASEPLATE_MAX_STAGGER or angle > BASEPLATE_MAX_ANGLE:
            self.get_logger().warn(
                f"[PLACE_LOG] baseplates don't line up, not placing: baseplate {BASEPLATE_IDS[0]} at "
                f"({m1[0]:.3f}, {m1[1]:.3f}), baseplate {BASEPLATE_IDS[1]} at ({m2[0]:.3f}, {m2[1]:.3f}), "
                f"shifted {stagger * 100:.1f} cm along their length, {angle:.0f}deg from parallel",
                throttle_duration_sec=2.0,
            )
            return None
        side1 = np.sign(np.dot(m1[:2] - center, w))  # which side of the center baseplate 1 is on
        far = np.sign(np.dot(center, u)) or 1.0  # +u points away from the robot (at 0, 0) if this is +1
        self.structure = {
            "u": u,
            "lines": {0: center + side1 * half_span * w, 1: center - side1 * half_span * w},
            "ends": {2: center + far * half_span * u, 3: center - far * half_span * u},
        }
        self.get_logger().info(
            f"[PLACE_LOG] structure center ({center[0]:.3f}, {center[1]:.3f}), "
            f"baseplate yaw {np.degrees(np.arctan2(u[1], u[0])):.0f}deg, "
            f"gap between baseplates {2 * half_span * 100:.1f} cm, "
            f"baseplate {BASEPLATE_IDS[0]} at ({m1[0]:.3f}, {m1[1]:.3f}), baseplate {BASEPLATE_IDS[1]} at "
            f"({m2[0]:.3f}, {m2[1]:.3f}) (shifted {stagger * 100:.1f} cm, {angle:.0f}deg from parallel)"
        )
        return self.structure

    def next_log_place(self):  # Akil
        # robot frame placement loc: determines the coordinates in robot frame for where the log needs to go,
        # from self.next_avail_struct_pos and self.curr_layer.
        # returns (x, y, gripper z with the log resting in place, yaw of the log) or None
        s = self.structure_frame()
        if s is None:
            return None
        pos = self.next_avail_struct_pos
        yaw = np.arctan2(s["u"][1], s["u"][0])  # along the baseplates
        if pos in (0, 1):  # left / right: parallel to the baseplates, on top of their lines
            xy = s["lines"][pos]
            perpendicular = False
        else:  # back / front: across the baseplates
            xy = s["ends"][pos]
            yaw += np.pi / 2
            perpendicular = True
        yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2  # a log looks the same both ways round: keep yaw in [-90, 90) deg
        # baseplates are course 0, the logs across them course 1, the next parallel pair course 2, ...
        # course 1 sits BASE_STEP higher than a log on the table, each course after that STACK_STEP higher.
        # Same gripper-to-log height as the pickup, so the log is held the same way it was picked up
        course = 2 * self.curr_layer + (1 if perpendicular else 0)
        z = GROUND_Z + GRASP_HEIGHT + BASE_STEP + (course - 1) * STACK_STEP
        self.get_logger().info(
            f"[PLACE_LOG] log {self.next_log} -> layer {self.curr_layer} position {pos} course {course} "
            f"({'perpendicular' if perpendicular else 'parallel'} to baseplates): "
            f"x={xy[0]:.3f} y={xy[1]:.3f} z={z:.3f} yaw={np.degrees(yaw):.0f}deg"
        )
        return (xy[0], xy[1], z, yaw)

    def compute_place_pose(self, place_loc):  # Akil
        # calculate robot placement location: takes the placement location from next_log_place and returns the (x y z yaw)
        # the gripper needs to be at to set the log down there (yaw lines the log up with its side of the structure).
        # Adds DROP_HEIGHT so the log is let go of a little above where it should end up
        if place_loc is None:
            return None
        x, y, z, yaw = place_loc
        return (x, y, z + DROP_HEIGHT, yaw)

    # FSM actions

    def pick_up_log(self, grasp_pose):  # Duc
        # execute pickup: opens the gripper, moves above grasp_pose, lowers onto the log and closes the gripper
        # (uses move_arm_to_position and set_gripper)
        pass

    def place_log(self, place_pose):  # Duc
        # execute placement: moves above place_pose, lowers the log onto the structure and opens the gripper
        # (uses move_arm_to_position and set_gripper). The pickup in reverse: same heights as the pickup
        # (compute_place_pose already added DROP_HEIGHT)
        # Returns False (without letting go) if the arm can't get to the spot
        x, y, z, yaw = place_pose
        self.get_logger().info("[PLACE_LOG] moving above spot")
        if not self.move_arm_to_position(x, y, z + APPROACH_HEIGHT, 0, GRIPPER_DOWN, yaw):  # move above spot
            return False
        self.get_logger().info("[PLACE_LOG] lowering onto structure")
        if not self.move_arm_to_position(x, y, z, 0, GRIPPER_DOWN, yaw):  # lower (DROP_HEIGHT above resting)
            return False
        self.get_logger().info("[PLACE_LOG] opening gripper")
        self.set_gripper(1.0)  # let go
        self.get_logger().info("[PLACE_LOG] lifting away")
        self.move_arm_to_position(x, y, z + APPROACH_HEIGHT, 0, GRIPPER_DOWN, yaw)  # straight up before going to neutral
        return True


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
