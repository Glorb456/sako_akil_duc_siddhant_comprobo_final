""" Ros2 node that overlays AprilTag detections and pose estimates on a live feed from a camera
    plugged into this computer. Lists the connected cameras and asks which one to use.
    usage: python3 apriltag_node.py [--camera N] [--family 36h11] [--tag-size 0.1] [--calib calib.npz]
    press q in the window to quit. """
import rclpy
from rclpy.node import Node
import argparse
import glob
import os
import re
import time
import scipy
from std_msgs.msg import Float32MultiArray


# hide OpenCV's warnings about /dev/video nodes that can't capture (set before importing cv2)
os.environ.setdefault('OPENCV_LOG_LEVEL', 'ERROR')
import cv2 as cv  # noqa: E402
import numpy as np

FAMILIES = {
    '16h5': cv.aruco.DICT_APRILTAG_16h5,
    '25h9': cv.aruco.DICT_APRILTAG_25h9,
    '36h10': cv.aruco.DICT_APRILTAG_36h10,
    '36h11': cv.aruco.DICT_APRILTAG_36h11,
}


def list_cameras():
    """ Return [(index, name, (w, h))] for every /dev/videoN that opens and gives a frame.
        One physical camera can show up as several nodes (e.g. a RealSense has color,
        depth and IR), and metadata-only nodes are skipped because they give no frames. """
    found = []
    nodes = sorted(glob.glob('/dev/video*'), key=lambda p: int(re.sub(r'\D', '', p) or 0))
    for path in nodes:
        idx = int(re.sub(r'\D', '', path))
        try:
            with open(f'/sys/class/video4linux/video{idx}/name') as f:
                name = f.read().strip()
        except OSError:
            name = 'unknown'
        cap = cv.VideoCapture(idx, cv.CAP_V4L2)
        ok, frame = cap.read() if cap.isOpened() else (False, None)
        cap.release()
        if ok and frame is not None:
            found.append((idx, name, (frame.shape[1], frame.shape[0])))
    return found


def choose_camera():
    """ Print the working cameras and ask which one to use; returns its index """
    print('looking for cameras...')
    cams = list_cameras()
    if not cams:
        raise SystemExit('no working cameras found (check the cable, or whether another program has it open)')
    print('connected cameras:')
    for n, (idx, name, (w, h)) in enumerate(cams):
        print(f'  [{n}] /dev/video{idx}  {name}  {w}x{h}')
    if len(cams) == 1:
        print('only one camera, using it')
        return cams[0][0]
    while True:
        choice = input(f'which camera? [0-{len(cams) - 1}]: ').strip()
        if choice.isdigit() and int(choice) < len(cams):
            return cams[int(choice)][0]
        print('not a valid choice')


class apriltag_vision_node(Node):
    """
    April tag pose estimation ros2 node
    """
    def __init__(self, args):
        super().__init__('apriltag_viewer') # name of the node
        self.family = args.family
        self.tag_size = args.tag_size
        self.hfov = np.radians(args.hfov)
        self.K, self.D, self.calib_source = None, np.zeros(5), None

        if args.calib:
            data = np.load(args.calib)
            self.K, self.D = data['mtx'], data['dist'].ravel() # define the intrinsic matrix and distorion calibration parameters
            self.calib_source = 'file'

        params = cv.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv.aruco.CORNER_REFINE_APRILTAG
        self.detector = cv.aruco.ArucoDetector(
            cv.aruco.getPredefinedDictionary(FAMILIES[args.family]), params)

        # connect to the appropriate camera
        cam_idx = args.camera if args.camera is not None else choose_camera()
        self.cap = cv.VideoCapture(cam_idx, cv.CAP_V4L2)
        self.timer = self.create_timer(1.0/30.0, self.timer_callback) # 30 hz (max fps) callback
        if not self.cap.isOpened():
            raise SystemExit(f'could not open /dev/video{cam_idx}')
        print(f'using /dev/video{cam_idx}, press q in the window to quit')

        # create the pose information publisher
        self.logs_pub = self.create_publisher(Float32MultiArray, 'logs', 10)

    def intrinsics(self, w, h):
        """ Return (K, D, source) for the camera, falling back to a pinhole guess
            from the assumed horizontal FOV if there is no calibration """
        if self.K is not None:
            return self.K, self.D, self.calib_source
        f = (w / 2) / np.tan(self.hfov / 2)
        return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]]), np.zeros(5), 'approx'

    def annotate(self, img):
        """ Draw each detected tag's outline, id, axes and pose onto img, plus an info panel """
        # TODO: assign these calib params the main loop or __init__ since there is no need to rerun after first time
        camera_to_world_transform = np.eye(4)
        T[:3, :3] = scipy.spatial.transform.Rotation.from_euler('YXZ', [30, 30], degrees=True).as_matrix() # make a rotation matrix with correct pan tilt and twist

        # TODO: Measure the x,y,z location of the origin of arm (world frame) to find the following parameters
        T[:3, 3] = [0.0, 0.3048, 0.0] # include transformation to make camera origin the world origin
        
        h, w = img.shape[:2]
        K, D, src = self.intrinsics(w, h) # NOTE: should not change and even be assigned in main
        gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        s = self.tag_size / 2 # half the size of an April tag
        obj_pts = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32) # object points for the april tags in the tag frame
        panel = [f'tag{self.family}  tags: {0 if ids is None else len(ids)}  intrinsics: {src}']

        # overlaying april tag detecting information on the image
        for c, tag_id in zip(corners if ids is not None else [], ids.ravel() if ids is not None else []):
            # # returns a rotation vector and a translation vector translating the object points to camera frame
            # success, rvec, tvec = cv.solvePnP(
            #     obj_pts, 
            #     pts,
            #     cam_matrix = K,  # intrinsic calibration parameters
            #     dist_coeffs = D, # distortion parameters
            #     flags = cv.SOLVEPNP_IPPE_SQUARE 
            #     )

            # # if the estimation is successful translate the object points to camera frame
            # if success:
            #     # convert rotation vector to 3x3 rotation matrix
            #     R, _ = cv.Rodrigues(rvec)

            #     # Calculate each corner's 3D position relative to the camera
            #     corners_3d_cam = (R @ obj_pts.T).T + tvec.T # translate so that each col is a point


            pts = c.reshape(4, 2) # points in the camera frame
            center = pts.mean(axis=0)
            area = cv.contourArea(pts)
            sides = [np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]
            top = pts[1] - pts[0]
            spin = np.degrees(np.arctan2(top[1], top[0]))

            cv.polylines(img, [pts.astype(int)], True, (0, 255, 0), 2)
            for i, (p, col) in enumerate(zip(pts, [(0, 0, 255), (0, 255, 255), (255, 0, 0), (255, 0, 255)])):
                cv.circle(img, tuple(p.astype(int)), 4, col, -1)
                cv.putText(img, str(i), tuple((p + 5).astype(int)), cv.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
            cv.circle(img, tuple(center.astype(int)), 3, (255, 255, 255), -1)
            cv.putText(img, f'ID {tag_id}', tuple((pts[0] + [0, -10]).astype(int)),
                       cv.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            panel.append(f'ID {tag_id}: center=({center[0]:.0f},{center[1]:.0f})px  '
                         f'area={area:.0f}px^2  side={np.mean(sides):.1f}px  spin={spin:.0f}deg')

            # estimate the pose of the april tags using SOLVEPNP_IPPE_SQUARE
            success, rvec, tvec = cv.solvePnP(obj_pts, pts, K, D, flags=cv.SOLVEPNP_IPPE_SQUARE) # NOTE: this outputs rotation matrix and tranlation mat for the middle of the april tags
            if success:
                cv.drawFrameAxes(img, K, D, rvec, tvec, self.tag_size / 2)
                R, _ = cv.Rodrigues(rvec)

                # ZYX euler angles of the tag in the camera frame while handling edge cases
                ypr_arr = scipy.spatial.transform.Rotation.from_matrix(R).as_euler('zyx', degrees=True)
                yaw = ypr_arr[0]
                pitch = ypr_arr[1]
                roll = ypr_arr[2]

                # facing_dir = R[:,2] # roll of the orientation tag in vector format in the camera reference frame

                # yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
                # pitch = np.degrees(np.arcsin(-np.clip(R[2, 0], -1, 1)))
                # roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
                t = tvec.ravel()
                bearing = np.degrees(np.arctan2(t[0], t[2]))
                panel.append(f'    xyz=({t[0]:+.2f},{t[1]:+.2f},{t[2]:+.2f})m  dist={np.linalg.norm(t):.2f}m  '
                             f'bearing={bearing:+.0f}deg  rpy=({roll:+.0f},{pitch:+.0f},{yaw:+.0f})deg')

                # TODO: finish this publisher and include the orientation
                # publish pose information for each tag
                # msg = Float32MultiArray()
                # msg.data = [ # TODO: make the message here as specified in vision setup
                # self.logs_pub.publish(msg)

        line_h = 16
        overlay = img.copy()
        width = max(cv.getTextSize(l, cv.FONT_HERSHEY_SIMPLEX, 0.42, 1)[0][0] for l in panel) + 12 # find the longest line by size
        cv.rectangle(overlay, (0, 0), (min(width, w), line_h * len(panel) + 8), (0, 0, 0), -1)
        cv.addWeighted(overlay, 0.6, img, 0.4, 0, img)
        for i, line in enumerate(panel):
            cv.putText(img, line, (6, line_h * (i + 1)), cv.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
        return img

    def timer_callback(self):
        """
        timer callback to execute the april tag recognition and annotation
        """
        ok, frame = self.cap.read() # read the camera frame
        if not ok:
            return # exit callback if no frame
        annotated = self.annotate(frame)
        cv.imshow('AprilTag Viewer', annotated)
        if cv.waitKey(1) & 0xFF == ord('q'):
            self.destroy_node()

    def destroy_node(self):
        self.cap.release()
        cv.destroyAllWindows()
        super().destroy_node()



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', type=int, help='/dev/videoN index to use; skips the prompt')
    parser.add_argument('--family', default='36h11', choices=FAMILIES)
    parser.add_argument('--tag-size', type=float, default=0.1, help='black square edge length in meters')
    parser.add_argument('--hfov', type=float, default=62.2, help='assumed horizontal FOV (deg) if uncalibrated')
    parser.add_argument('--calib', help='.npz with mtx and dist (e.g. np.savez from calibration_demo.py)')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = apriltag_vision_node(args)
    
    # last_frame_time = time.monotonic()
    # frame = None
    try:
        rclpy.spin(node)
        # while True:
        #     ok, new_frame = cap.read()
        #     if ok:
        #         frame, last_frame_time = new_frame, time.monotonic()
        #     if frame is None:
        #         img = np.zeros((240, 480, 3), np.uint8)
        #         cv.putText(img, f'waiting for /dev/video{cam_idx} ...', (10, 120),
        #                    cv.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        #     else:
        #         img = node.annotate(frame.copy())
        #         age = time.monotonic() - last_frame_time
        #         if age > 2:
        #             cv.putText(img, f'STALE: no new frames for {age:.0f}s', (6, img.shape[0] - 10),
        #                        cv.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        #     cv.imshow('apriltags', img)
        #     if cv.waitKey(1) & 0xFF == ord('q'):
        #         break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
