import os
os.environ.setdefault('OPENCV_LOG_LEVEL', 'ERROR')
import numpy as np  # noqa: E402
import cv2 as cv  # noqa: E402
from pupil_apriltags import Detector  # noqa: E402

CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           '..', 'lincoln_log_placer', 'lincoln_log_placer', 'calibration_1080p.npz')
CAMERA_INDEX = 8
TAG_SIZE = 0.015
FLIP_180 = True


class TagDetector:
    def __init__(self, calib_path=CALIB_PATH, camera_index=CAMERA_INDEX,
                 tag_size=TAG_SIZE, flip_180=FLIP_180):
        calib = np.load(calib_path)
        self.mtx = calib['mtx']
        self.dist = calib['dist']
        w, h = int(calib['width']), int(calib['height'])
        self.frame_size = np.array([w - 1, h - 1])
        self.flip_180 = flip_180

        self.detector = Detector(families='tag36h11', quad_decimate=1.0, nthreads=4)
        s = tag_size / 2
        self.tag_corners_3d = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)

        self.cap = cv.VideoCapture(camera_index, cv.CAP_V4L2)
        self.cap.set(cv.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f'could not open /dev/video{camera_index}')
        elif int(self.cap.get(cv.CAP_PROP_FRAME_WIDTH)) != w:
            raise RuntimeError(f'camera gave {int(self.cap.get(cv.CAP_PROP_FRAME_WIDTH))}px wide frames, not {w}')

    def read_frame(self):
        ok, frame = self.cap.read()
        if not ok:
            return None
        return cv.rotate(frame, cv.ROTATE_180) if self.flip_180 else frame

    def _tag_pose(self, corners):
        corners = corners[[1, 0, 3, 2]]
        if self.flip_180:
            corners = self.frame_size - corners
        ideal = cv.undistortPoints(corners.reshape(-1, 1, 2), self.mtx, self.dist).reshape(-1, 2)
        if self.flip_180:
            ideal = -ideal
        ok, rvec, tvec = cv.solvePnP(self.tag_corners_3d, ideal, np.eye(3), None,
                                     flags=cv.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None, None
        R, _ = cv.Rodrigues(rvec)
        return tvec.ravel(), R

    def _detect_raw(self, frame):
        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        return self.detector.detect(gray)

    def detect(self, frame):
        tags = {}
        for d in self._detect_raw(frame):
            pos, R = self._tag_pose(d.corners)
            if pos is not None:
                tags[d.tag_id] = (pos, R)
        return tags

    def detect_with_corners(self, frame):
        tags = {}
        for d in self._detect_raw(frame):
            pos, R = self._tag_pose(d.corners)
            if pos is not None:
                tags[d.tag_id] = (pos, R, d.corners)
        return tags

    def release(self):
        self.cap.release()
