#!/usr/bin/env python3
""" Detects the pair of AprilTags mounted on a Lincoln Log (one near each end,
    both facing the same way) and publishes the log's pose: position is the
    midpoint between the two tags, orientation is the average of the two tags'
    measured orientations.

    Tag detection uses pupil_apriltags (the real AprilTag 3 library), ported
    over from apriltag_viewer_v2.py. Per-tag pose estimation (solvePnP, the
    rotation matrix, translation into the camera frame) is ported from
    apriltag_viewer_v1.py unchanged.

    Publishes:
      log_pose/image_annotated (sensor_msgs/Image)   -- live feed with the
          midpoint drawn as a line between the two tag centers
      log_pose/log_pose        (geometry_msgs/PoseStamped) -- the log's pose
          in the camera frame
"""
import os
os.environ.setdefault('OPENCV_LOG_LEVEL', 'ERROR')

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from pupil_apriltags import Detector  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402

from lincoln_log_placer.log_database import log_dict  # noqa: E402


def rotation_matrix_to_quaternion(R):
    """ 3x3 rotation matrix -> (w, x, y, z) quaternion, Shepperd's method. """
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return np.array([w, x, y, z])


def average_quaternions(q1, q2):
    """ Average two quaternions representing the pair of tags' orientations.
        q and -q represent the identical rotation, so without checking which
        hemisphere q2 is on, a naive sum can partially cancel instead of
        blending; this flips q2 onto q1's hemisphere first. """
    if np.dot(q1, q2) < 0:
        q2 = -q2
    q = q1 + q2
    return q / np.linalg.norm(q)


class LogPoseNode(Node):
    def __init__(self):
        super().__init__('log_pose_node')

        self.declare_parameter('camera_index', 8)
        self.declare_parameter('frame_width', 1280)
        self.declare_parameter('frame_height', 720)
        self.declare_parameter('tag_family', 'tag36h11')
        self.declare_parameter('tag_size', 0.015)      # meters, printed black-square edge
        self.declare_parameter('hfov_deg', 62.2)       # used only without calib_path
        self.declare_parameter('calib_path', '')
        self.declare_parameter('flip_180', True)

        self.tag_size = self.get_parameter('tag_size').value
        # log number -> (tag_id_a, tag_id_b), the single source of truth for which
        # two tags are mounted on the same log (see log_database.py)
        self.log_pairs = log_dict
        self.flip_180 = self.get_parameter('flip_180').value
        self.hfov = np.radians(self.get_parameter('hfov_deg').value)

        self.K, self.D = None, np.zeros(5)
        calib_path = self.get_parameter('calib_path').value
        if calib_path:
            data = np.load(calib_path)
            self.K, self.D = data['mtx'], data['dist'].ravel()

        self.detector = Detector(families=self.get_parameter('tag_family').value, quad_decimate=1.0)

        cam_idx = self.get_parameter('camera_index').value
        self.cap = cv2.VideoCapture(cam_idx)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.get_parameter('frame_width').value)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.get_parameter('frame_height').value)
        if not self.cap.isOpened():
            raise SystemExit(f'could not open camera index {cam_idx}')

        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, 'log_pose/image_annotated', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'log_pose/log_pose', 10)

        self.timer = self.create_timer(1.0 / 30.0, self.on_timer)
        self.get_logger().info(f'log_pose_node up, camera {cam_idx}, tracking {len(self.log_pairs)} logs')

    def intrinsics(self, w, h):
        """ Calibrated K/D if given, else a pinhole guess from the assumed FOV
            (ported from apriltag_viewer_v1.py). """
        if self.K is not None:
            return self.K, self.D
        f = (w / 2) / np.tan(self.hfov / 2)
        return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], dtype=np.float64), np.zeros(5)

    def estimate_tag_pose(self, corners, K, D):
        """ solvePnP against the tag's known physical size -> rotation matrix and
            translation in the camera frame. Ported from apriltag_viewer_v1.py;
            only the corner source changed (pupil_apriltags instead of cv2.aruco). """
        s = self.tag_size / 2
        obj_pts = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, corners.astype(np.float32), K, D,
                                       flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None, None
        R, _ = cv2.Rodrigues(rvec)
        return R, tvec.ravel()

    def on_timer(self):
        ret, frame = self.cap.read()
        if not ret:
            return
        if self.flip_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)

        h, w = frame.shape[:2]
        K, D = self.intrinsics(w, h)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        detections = {d.tag_id: d for d in self.detector.detect(gray)}
        now = self.get_clock().now().to_msg()

        for tag_id, tag in detections.items():
            pts = tag.corners.astype(int)
            cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
            cv2.putText(frame, f'ID {tag_id}', tuple(pts[0] + [0, -10]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        for log_id, (id_a, id_b) in self.log_pairs.items():
            if id_a not in detections or id_b not in detections:
                continue
            tag_a, tag_b = detections[id_a], detections[id_b]

            R_a, t_a = self.estimate_tag_pose(tag_a.corners, K, D)
            R_b, t_b = self.estimate_tag_pose(tag_b.corners, K, D)
            if R_a is None or R_b is None:
                continue

            midpoint = (t_a + t_b) / 2.0
            q_avg = average_quaternions(rotation_matrix_to_quaternion(R_a),
                                         rotation_matrix_to_quaternion(R_b))

            pose_msg = PoseStamped()
            pose_msg.header.stamp = now
            # log number baked into frame_id since one topic carries every log's pose
            pose_msg.header.frame_id = f'log_{log_id}_camera'
            pose_msg.pose.position.x = float(midpoint[0])
            pose_msg.pose.position.y = float(midpoint[1])
            pose_msg.pose.position.z = float(midpoint[2])
            pose_msg.pose.orientation.w = float(q_avg[0])
            pose_msg.pose.orientation.x = float(q_avg[1])
            pose_msg.pose.orientation.y = float(q_avg[2])
            pose_msg.pose.orientation.z = float(q_avg[3])
            self.pose_pub.publish(pose_msg)

            # draw the midpoint vector: a line between the two tag centers, in pixels
            center_a, center_b = tag_a.center.astype(int), tag_b.center.astype(int)
            mid_px = (center_a + center_b) // 2
            cv2.line(frame, tuple(center_a), tuple(center_b), (0, 200, 255), 2)
            cv2.circle(frame, tuple(mid_px), 6, (0, 0, 255), -1)
            cv2.putText(frame, f'log {log_id} [{id_a},{id_b}] dist={np.linalg.norm(midpoint):.2f}m',
                        tuple(mid_px + np.array([10, -10])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)

        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = now
        self.image_pub.publish(img_msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LogPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
