#finds every lincoln log the camera can see from the two apriltags mounted in its divot,
#and publishes all the logs every timestep
#   p1, p2 : centers of the log's two tags, in meters in the camera frame
#            (x right, y down, z out of the lens, as seen in the published image)
#   vec    : unit normal pointing out of the divot (average of the two tags' normals)
#   which two tags belong to which log comes from log_database.py
#reads from : the RealSense color stream (/dev/videoN) at 1080p. Tags are found in the raw frame
#   (undistorting the whole image blurs small tags), then only their corners are corrected with the calibration
#publishes to : 'logs' (Float32MultiArray)
#   every log is packed as 11 floats in a row:
#   [p1x, p1y, p1z, p2x, p2y, p2z, vecx, vecy, vecz, in_structure, visible]
#   in_structure and visible are 1.0 (true) or 0.0 (false)
#   log number n lives at data[11*(n-1) : 11*(n-1) + 11]
#publishes to : 'vision/image_annotated' (Image), the camera feed with the tags and logs drawn on
#   it also pops up in a window when SHOW_WINDOW is True, or view it with:
#   ros2 run rqt_image_view rqt_image_view /vision/image_annotated

import os
os.environ.setdefault('OPENCV_LOG_LEVEL', 'ERROR')  # hide warnings about camera nodes that can't capture
import time  # noqa: E402
import numpy as np  # noqa: E402
import cv2 as cv  # noqa: E402
from pupil_apriltags import Detector  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from std_msgs.msg import Float32MultiArray  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402

from lincoln_log_placer.log_database import log_dict  # noqa: E402

FLOATS_PER_LOG = 11

# the camera opens at the resolution saved in this file. calibration_1080p.npz is the RealSense's
# factory calibration at 1920x1080 (needs USB 3); calibration.npz is ours from calibration_demo.py at 640x480
CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'calibration_1080p.npz')
CAMERA_INDEX = 8      # /dev/videoN of the RealSense color stream; check with: ls -l /dev/v4l/by-id/
TAG_SIZE = 0.015      # meters, edge of the black square of one tag
FLIP_180 = True       # the camera is mounted upside down
ARROW_LENGTH = 0.03   # meters, length of the normal arrow drawn on the image
SHOW_WINDOW = True    # also show the annotated feed in a popup window

ROBOT_FRAME_TAG_ID = 52 # id of robot tag (to find robot frame) assumed to be oriented in same x,y orientation as the arm
# TODO measure: where the robot tag's center is in the robot frame (x forward, y left, z up, origin on the
# waist axis at the bottom of the arm's base). The tag's x axis must point robot-forward and its y axis robot-left
# measured 2026-12-14 by touching the gripper tip to the tag's center and reading the arm's position
TAG_OFF_X = .095 # meters the tag is offset in x direction from robot's true origin
TAG_OFF_Y = -.043 # in y direction
TAG_OFF_Z = .017 # vertically
# how the robot tag is turned relative to the arm: rotates tag-frame coordinates into robot axes
# (radians, about the vertical axis). 0 means the tag's x axis points robot-forward and its y axis robot-left.
# The window draws the resulting robot axes on the tag: red must point forward along the arm, green
# to the arm's left. If they don't, change this by np.pi / 2: each +np.pi / 2 turns the drawn arrows 90 deg
# clockwise (as seen in the window).
# 2026-12-14: the tag was moved and turned; with -np.pi / 2 red pointed to the arm's left, so now 0.
# Whenever the tag moves, also re-measure TAG_OFF_X/Y/Z above
ROBOT_TAG_YAW = 0.0


def rot_z(angle):
    """ Rotation matrix about the vertical (z) axis """
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])



class log():
    def __init__(self, p1, p2, vec, in_structure=0.0, visible=0.0):
        self.p1 = p1    # (x, y, z) of one end of the log
        self.p2 = p2    # (x, y, z) of the other end of the log
        self.vec = vec  # (x, y, z) direction of the log
        self.in_structure = in_structure  # 1.0 if the log is part of the structure, else 0.0
        self.visible = visible            # 1.0 if the camera currently sees the log, else 0.0
        self.log_id = 0
        #TODO send the log's ID as well

    def to_list(self):
        """ Flatten the log into
            [p1x, p1y, p1z, p2x, p2y, p2z, vecx, vecy, vecz, in_structure, visible] """
        return [float(v) for v in (*self.p1, *self.p2, *self.vec, self.in_structure, self.visible)] #flattens the tuples so no list of tuples


def logs_from_msg(msg):
    """ Turn a 'logs' Float32MultiArray back into a list of log objects,
        reading FLOATS_PER_LOG (11) floats per log
        (use this in any node that subscribes to 'logs') """
    logs = []
    for i in range(0, len(msg.data), FLOATS_PER_LOG):
        d = msg.data[i:i + FLOATS_PER_LOG]
        logs.append(log((d[0], d[1], d[2]), (d[3], d[4], d[5]), (d[6], d[7], d[8]), d[9], d[10]))
    return logs


class vision_node(Node):

    def __init__(self):
        super().__init__('vision_node')

        #one log object per log in log_database.py, log number n is at index n-1
        self.log_list = []
        for i in range(max(log_dict)):
            self.log_list.append(log((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))

        # camera matrix and distortion coefficients from calibration.npz
        calib = np.load(CALIB_PATH)
        self.mtx = calib['mtx']
        self.dist = calib['dist']
        w, h = int(calib['width']), int(calib['height'])
        self.frame_size = np.array([w - 1, h - 1])

        # fx, fy, cx, cy for drawing 3D points onto the image.
        # rotating the image 180 degrees moves the image center to (w-1-cx, h-1-cy)
        fx, fy, cx, cy = self.mtx[0, 0], self.mtx[1, 1], self.mtx[0, 2], self.mtx[1, 2]
        if FLIP_180:
            cx, cy = (w - 1) - cx, (h - 1) - cy
        self.camera_params = (fx, fy, cx, cy)

        self.detector = Detector(families='tag36h11', quad_decimate=1.0, nthreads=4)  # 4 cores, ~2x faster at 1080p
        self.draw_scale = w / 640  # make text and lines bigger on bigger frames
        # corners of one tag in its own frame (x right, y up, z out of the tag face)
        s = TAG_SIZE / 2
        self.tag_corners_3d = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)

        # transformation info for camera to robot arm
        self.pos_origin = None
        self.r_mat_origin = None
        self.robot_tag_corners = None    # pixel corners of the robot tag when last seen (for drawing)
        self.robot_tag_seen_time = None  # time.time() when the robot tag was last seen

        # open the camera at the resolution it was calibrated at
        self.cap = cv.VideoCapture(CAMERA_INDEX, cv.CAP_V4L2)
        self.cap.set(cv.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv.CAP_PROP_BUFFERSIZE, 1)  # always read the newest frame, not an old queued one
        if not self.cap.isOpened():
            self.get_logger().warn(f'could not open /dev/video{CAMERA_INDEX}, publishing logs without a camera')
        elif int(self.cap.get(cv.CAP_PROP_FRAME_WIDTH)) != w:
            self.get_logger().warn(f'camera gave {int(self.cap.get(cv.CAP_PROP_FRAME_WIDTH))}px wide frames, not {w}: '
                                   'positions will be wrong (is the camera on USB 3?)')

        self.bridge = CvBridge()
        self.logs_pub = self.create_publisher(Float32MultiArray, 'logs', 10)
        self.image_pub = self.create_publisher(Image, 'vision/image_annotated', 10)
        self.create_timer(1.0 / 30.0, self.run_loop)  # as fast as the camera (30 fps) or the detector allows
        if SHOW_WINDOW:
            cv.namedWindow('vision_node', cv.WINDOW_NORMAL)  # resizable, 1080p is bigger than most screens
            cv.resizeWindow('vision_node', 960, 540)
        self.get_logger().info(f'Vision node started, tracking {len(log_dict)} logs')

    def read_frame(self):
        """ Grab a frame from the camera and turn it right side up,
            returns None if there is no frame """
        if not self.cap.isOpened():
            return None
        ok, frame = self.cap.read()
        if not ok:
            return None
        if FLIP_180:
            frame = cv.rotate(frame, cv.ROTATE_180)
        return frame

    def tag_pose(self, corners):
        """ Turn a tag's 4 pixel corners into its center (meters, camera frame) and the
            unit normal out of its face, correcting for lens distortion """
        corners = corners[[1, 0, 3, 2]]  # pupil_apriltags lists corners the other way round
        if FLIP_180:
            corners = self.frame_size - corners  # back to where they are on the upside-down sensor
        # remove lens distortion: gives each corner as (x/z, y/z) in the sensor's frame
        ideal = cv.undistortPoints(corners.reshape(-1, 1, 2), self.mtx, self.dist).reshape(-1, 2)
        if FLIP_180:
            ideal = -ideal  # rotate 180 degrees to match the right-side-up image
        ok, rvec, tvec = cv.solvePnP(self.tag_corners_3d, ideal, np.eye(3), None,
                                     flags=cv.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None, None
        R, _ = cv.Rodrigues(rvec)
        return tvec.ravel(), R # returns the position of the tag and the rotation matrix for orientation (will use only z-axis except for robot frame tag)

    # so i this currently returns the position in the camera frame and now I need to transform that into the frame of a specific tag, including the poses

    def detect_tags(self, frame):
        """ Return {tag_id: (center, normal, pixel_center, pixel_corners)} for every tag in
            the frame. center is in meters in the camera frame and normal is a unit vector
            pointing out of the front of the tag """
        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        tags = {}
        # pos_origin / r_mat_origin keep the robot tag's last pose: the camera doesn't move, and the arm
        # can block the tag
        for d in self.detector.detect(gray):
            center, r_mat = self.tag_pose(d.corners)
            if center is None:
                continue
            if d.tag_id == ROBOT_FRAME_TAG_ID:
                self.pos_origin, self.r_mat_origin = center, r_mat
                self.robot_tag_corners, self.robot_tag_seen_time = d.corners, time.time()
                self.get_logger().info(f'robot tag {ROBOT_FRAME_TAG_ID} seen at {np.round(center, 3)} m (camera frame)',
                                       throttle_duration_sec=2.0)
                continue
            normal = r_mat[:,2] # extract the normal orientation of the tag (its z-axis in camera's reference frame)
            if np.dot(normal, center) > 0:
                normal = -normal  # point it out of the tag face, toward the camera if currently facing away
            tags[d.tag_id] = [center, normal, d.center, d.corners] # list of the position (m), orientation (unitless), and center and corners in pixels

            # self.get_logger().info(f'num items for each tags detected {[len(sublist) for sublist in tags.values()]}') # recognizes tag

        # NOTE: moved transformation to draw function
        # # translate the tags to robot frame and rotate them to obtain tag positions in the robot frame
        # if self.pos_origin is not None:
        #     for id, tag in tags.items():
        #         tags[id][0] = (r_mat_origin.T @ (tag[0]-pos_origin)).T # - np.array([TAG_OFF_X, TAG_OFF_Y, TAG_OFF_Z]).T).T # subtract the position of the origin in the cam frame and operate 
        #         # self.get_logger().info('Frame Changed') # recognizes tag
        #         #on the tag position with inverse rot_matrix for the robot tag
        
        # self.get_logger().info(f'num items for each tag detected tags after frame change {[len(sublist) for sublist in tags.values()]}')

        # tag orientations are largely useless, all are expected to point upwards

        return tags # TODO account for when the robot tag is not detected

    def update_logs(self, tags):
        """ Update every log whose two tags are both visible, mark the rest not visible
            (they keep their last known position) """
        for log_num, (id_a, id_b) in log_dict.items():
            l = self.log_list[log_num - 1]
            if id_a not in tags or id_b not in tags:
                l.visible = 0.0
                continue
            center_a, normal_a = tags[id_a][0], tags[id_a][1]
            center_b, normal_b = tags[id_b][0], tags[id_b][1]
            normal = (normal_a + normal_b) / np.linalg.norm(normal_a + normal_b)

            # NOTE: rotation of the log (parallel line) is what's needed for end affector orientation, not the direction the tag faces
            log_vec = center_a - center_b # vector between the two points of the log, if the arm faces the same direction and is in correct position then it can pick up log
            # log_angle = np.arctan(log_vec) # obtain log angle, but quadrant is irrelevent 

            l.p1 = tuple(center_a)
            l.p2 = tuple(center_b)
            # l.vec = tuple(normal) # this should be replaces with log_dif
            l.vec = tuple(log_vec) # store the heading vector of the log
            l.visible = 1.0
            # TODO: decide when a log counts as in_structure

    def project(self, point):
        """ Turn a 3D point in the camera frame into a pixel (u, v) """
        fx, fy, cx, cy = self.camera_params
        return (int(fx * point[0] / point[2] + cx), int(fy * point[1] / point[2] + cy))

    def draw(self, frame, tags):
        """ Draw each tag's outline and id, and for each visible log a line between its
            two tags, its midpoint and an arrow along its normal """
        k = self.draw_scale
        thick = max(1, round(2 * k))  # line thickness
        for tag_id, (_, _, _, corners) in tags.items():
            corners = corners.astype(int)
            cv.polylines(frame, [corners], True, (0, 255, 0), thick)
            cv.putText(frame, f'ID {tag_id}', (corners[:, 0].min(), corners[:, 1].min() - int(8 * k)),
                       cv.FONT_HERSHEY_SIMPLEX, 0.5 * k, (0, 255, 0), max(1, round(k)), cv.LINE_AA)

        # robot tag: blue outline, the ROBOT's x axis in red and y axis in green (these should point
        # forward along the arm and to the arm's left), and whether it is seen right now
        if self.pos_origin is None:
            status, color = f'ROBOT TAG {ROBOT_FRAME_TAG_ID} NEVER SEEN: logs not published', (0, 0, 255)
        else:
            age = time.time() - self.robot_tag_seen_time
            status = f'robot tag {ROBOT_FRAME_TAG_ID} ' + ('seen' if age < 0.5 else f'last seen {age:.0f}s ago')
            color = (0, 200, 0) if age < 0.5 else (0, 165, 255)
            cv.polylines(frame, [self.robot_tag_corners.astype(int)], True, (255, 0, 0), thick)
            origin_px = self.project(self.pos_origin)
            for axis, axis_color in ((0, (0, 0, 255)), (1, (0, 255, 0))):
                tip = self.pos_origin + 0.05 * self.cam_to_robot_rot()[axis, :]  # 5 cm along the robot's axis
                cv.arrowedLine(frame, origin_px, self.project(tip), axis_color, thick, tipLength=0.2)
        cv.putText(frame, status, (int(10 * k), int(25 * k)), cv.FONT_HERSHEY_SIMPLEX, 0.6 * k, color,
                   max(1, round(k)), cv.LINE_AA)

        for log_num, (id_a, id_b) in log_dict.items():
            l = self.log_list[log_num - 1]
            if not l.visible:
                continue
            midpoint = (np.array(l.p1) + np.array(l.p2)) / 2.0


            arrow_tip = midpoint + ARROW_LENGTH * np.array(l.vec)
            # self.get_logger().info(f'Midpoint in rob frame {midpoint}') # NOTE: testing
            mid_px = self.project(midpoint)

            # find the actual position of the midpoint in the robot frame if the robot tag is in view
            midpoint_rob_frame = midpoint
            if self.pos_origin is not None:
                midpoint_rob_frame = self.calibrate_camera_to_arm(midpoint)
                self.get_logger().info(f'log {log_num} midpoint camera {np.round(midpoint, 3)} '
                                       f'robot {np.round(midpoint_rob_frame, 3)}') # NOTE: testing



            cv.line(frame, self.project(l.p1), self.project(l.p2), (0, 200, 255), thick)
            cv.arrowedLine(frame, mid_px, self.project(arrow_tip), (255, 0, 255), thick, tipLength=0.3)
            cv.circle(frame, mid_px, int(5 * k), (0, 0, 255), -1)
            cv.putText(frame, f'log {log_num} ({midpoint_rob_frame[0]:.2f}, {midpoint_rob_frame[1]:.2f}, {midpoint_rob_frame[2]:.2f})',
                       (mid_px[0] - int(40 * k), mid_px[1] + int(30 * k)), cv.FONT_HERSHEY_SIMPLEX,
                       0.5 * k, (0, 0, 255), max(1, round(k)), cv.LINE_AA)

    def calibrate_camera_to_arm(self, cam_midpoint):
        """translate the logs midpoint to robot frame to obtain tag positions in the robot frame"""
        # position relative to the robot tag, then add where the tag is in the robot frame
        return self.cam_to_robot_rot() @ (cam_midpoint-self.pos_origin) + np.array([TAG_OFF_X, TAG_OFF_Y, TAG_OFF_Z])

    def cam_to_robot_rot(self):
        """ Rotation from camera frame to robot frame: camera -> robot tag frame, then turn by ROBOT_TAG_YAW """
        return rot_z(ROBOT_TAG_YAW) @ self.r_mat_origin.T

    def run_loop(self):
        """ Find the logs in the latest camera frame, then publish them every timestep """
        frame = self.read_frame()
        if frame is None:
            for l in self.log_list:
                l.visible = 0.0
        else:
            tags = self.detect_tags(frame)
            self.update_logs(tags)
            self.draw(frame, tags)
            if self.image_pub.get_subscription_count() > 0:  # a 1080p image is 6 MB, only send it if someone listens
                self.image_pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
            if SHOW_WINDOW:
                cv.imshow('vision_node', frame)
                cv.waitKey(1)  # lets the window redraw

        msg = Float32MultiArray()
        for l in self.log_list:
            if self.pos_origin is None:
                # robot tag not seen yet: don't publish camera frame positions as if they were robot ones
                msg.data.extend(log(l.p1, l.p2, l.vec, l.in_structure, 0.0).to_list())
                continue
            # publish in the robot frame: points get moved, the direction vector only gets rotated
            robot_log = log(tuple(self.calibrate_camera_to_arm(np.array(l.p1))),
                            tuple(self.calibrate_camera_to_arm(np.array(l.p2))),
                            tuple(self.cam_to_robot_rot() @ np.array(l.vec)), l.in_structure, l.visible)
            msg.data.extend(robot_log.to_list()) # package the log data for publishing
        self.logs_pub.publish(msg) # publish the log data in a ragged array


def main(args=None):
    rclpy.init(args=args)
    node = vision_node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    node.cap.release()
    cv.destroyAllWindows()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
