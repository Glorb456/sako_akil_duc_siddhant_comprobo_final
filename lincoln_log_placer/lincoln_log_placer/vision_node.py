#constantly sends data to vision node on the coordinates of different features we are searching for
#possible uses HSV to determine what is a lincoln log and what is not, and maybe
#an april tag in the middle of the lincoln log structure to determine where to put the logs
#reads from : the camera plugged into this computer (/dev/videoN, same as calibration_demo.py),
#   undistorted with calibration.npz
#publishes to : 'logs' (Float32MultiArray)
#   every log is packed as 11 floats in a row:
#   [p1x, p1y, p1z, p2x, p2y, p2z, vecx, vecy, vecz, in_structure, visible]
#   in_structure and visible are 1.0 (true) or 0.0 (false)
#   so log i lives at data[11*i : 11*i + 11]

import os
import numpy as np
import cv2 as cv
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

FLOATS_PER_LOG = 11

# made by calibration_demo.py, sits next to this file
CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'calibration.npz')
CAMERA_INDEX = 2  # /dev/videoN of the camera; calibration_demo.py lists the connected ones


class log():
    def __init__(self, p1, p2, vec, in_structure=0.0, visible=0.0):
        self.p1 = p1    # (x, y, z) of one end of the log
        self.p2 = p2    # (x, y, z) of the other end of the log
        self.vec = vec  # (x, y, z) direction of the log
        self.in_structure = in_structure  # 1.0 if the log is part of the structure, else 0.0
        self.visible = visible            # 1.0 if the camera currently sees the log, else 0.0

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

        #create list of logs in and out of structure
        numlogs = 10
        self.log_list = []
        for i in range(numlogs):
            self.log_list.append(log((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))

        # camera matrix and distortion coefficients from calibration.npz
        calib = np.load(CALIB_PATH)
        self.mtx = calib['mtx']
        self.dist = calib['dist']
        self.calib_size = (int(calib['width']), int(calib['height']))

        # open the camera at the resolution it was calibrated at
        self.cap = cv.VideoCapture(CAMERA_INDEX, cv.CAP_V4L2)
        self.cap.set(cv.CAP_PROP_FRAME_WIDTH, self.calib_size[0])
        self.cap.set(cv.CAP_PROP_FRAME_HEIGHT, self.calib_size[1])
        if not self.cap.isOpened():
            self.get_logger().warn(f'could not open /dev/video{CAMERA_INDEX}, publishing logs without a camera')
        self.frame = None  # latest undistorted camera frame

        self.logs_pub = self.create_publisher(Float32MultiArray, 'logs', 10)
        self.create_timer(0.1, self.run_loop)
        self.get_logger().info('Vision node started')

    def read_frame(self):
        """ Grab a frame from the camera and undistort it with the calibration,
            returns None if there is no frame """
        if not self.cap.isOpened():
            return None
        ok, raw = self.cap.read()
        if not ok:
            return None
        return cv.undistort(raw, self.mtx, self.dist)

    def run_loop(self):
        """ Read the camera, then publish the current list of logs every timestep """
        self.frame = self.read_frame()
        # TODO: find the logs in self.frame and update self.log_list

        msg = Float32MultiArray()
        for l in self.log_list:
            msg.data.extend(l.to_list())
        self.logs_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = vision_node()
    rclpy.spin(node)
    node.cap.release()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
