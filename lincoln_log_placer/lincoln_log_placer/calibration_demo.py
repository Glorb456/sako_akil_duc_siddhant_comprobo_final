""" Captures chessboard images from a camera plugged into this computer, then calibrates
    the camera from them and saves the camera matrix and distortion coefficients to
    calibration.npz (pass it to apriltag_viewer.py with --calib).
    usage: python3 calibration_demo.py [--camera N] [--count 15] [--skip-capture]
    capture keys:
        SPACE: save the current frame if the chessboard is detected
        f: save the current frame even if the board isn't detected
        c: stop capturing and calibrate now
        q/ESC: quit without calibrating """

import argparse
import os

# hide OpenCV's warnings about /dev/video nodes that can't capture (set before importing cv2)
os.environ.setdefault('OPENCV_LOG_LEVEL', 'ERROR')
import numpy as np  # noqa: E402
import cv2 as cv  # noqa: E402

try:
    from lincoln_log_placer.apriltag_viewer import choose_camera
except ImportError:  # run directly as a script from this folder
    from apriltag_viewer import choose_camera

HERE = os.path.dirname(os.path.abspath(__file__))
IMAGE_DIR = os.path.join(HERE, 'images')
OUT_PATH = os.path.join(HERE, 'calibration.npz')
ROWS, COLS = 7, 10  # inner corners of the chessboard

criteria = (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_MAX_ITER, 30, 0.001)


def list_images():
    if not os.path.isdir(IMAGE_DIR):
        return []
    return sorted(os.path.join(IMAGE_DIR, f) for f in os.listdir(IMAGE_DIR) if f.endswith('.jpg'))


def capture(cam_idx, count):
    """ Show a live preview from the camera and save chessboard frames to IMAGE_DIR.
        Returns False if the user quit, True if calibration should go ahead. """
    os.makedirs(IMAGE_DIR, exist_ok=True)
    existing = list_images()
    if existing:
        # images from a different camera or resolution would ruin the calibration
        ans = input(f'{len(existing)} images already in {IMAGE_DIR}. keep them? [y/N]: ').strip().lower()
        if ans != 'y':
            for f in existing:
                os.remove(f)
            existing = []
    saved = len(existing)
    next_num = saved

    cap = cv.VideoCapture(cam_idx, cv.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f'could not open /dev/video{cam_idx}')
    print(f'using /dev/video{cam_idx}; saving to {IMAGE_DIR}. SPACE=save, f=force save, c=calibrate, q=quit')

    flags = cv.CALIB_CB_ADAPTIVE_THRESH + cv.CALIB_CB_NORMALIZE_IMAGE + cv.CALIB_CB_FAST_CHECK
    try:
        while saved < count:
            ok, raw = cap.read()
            if not ok:
                cv.waitKey(30)
                continue
            gray = cv.cvtColor(raw, cv.COLOR_BGR2GRAY)
            found, corners = cv.findChessboardCorners(gray, (ROWS, COLS), flags)

            preview = raw.copy()
            if found:
                cv.drawChessboardCorners(preview, (ROWS, COLS), corners, found)
            status = 'BOARD FOUND' if found else 'no board'
            color = (0, 200, 0) if found else (0, 0, 255)
            cv.putText(preview, f'{status} | saved {saved}/{count}', (10, 30),
                       cv.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            cv.imshow('calibration capture', preview)

            key = cv.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                return False
            if key == ord('c'):
                break
            if key == ord(' ') and not found:
                print('board not detected; move it or press f to force-save')
            elif key == ord(' ') or key == ord('f'):
                while os.path.exists(path := os.path.join(IMAGE_DIR, f'calib_{next_num:02d}.jpg')):
                    next_num += 1
                cv.imwrite(path, raw)
                saved += 1
                print(f'saved {path} ({saved}/{count})')
    finally:
        cap.release()
        cv.destroyAllWindows()
    return True


def calibrate():
    # chessboard corner positions in board units, like (0,0,0), (1,0,0), ...
    objp = np.zeros((ROWS*COLS, 3), np.float32)
    objp[:, :2] = np.mgrid[0:ROWS, 0:COLS].T.reshape(-1, 2)

    objpoints = []  # 3d point in real world space
    imgpoints = []  # 2d points in image plane.

    images = list_images()

    for fname in images:
        img = cv.imread(fname)
        gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)

        ret, corners = cv.findChessboardCorners(gray, (ROWS, COLS), None)
        print(f'{os.path.basename(fname)}: {"board found" if ret else "no board"}')

        if ret:
            objpoints.append(objp)

            corners2 = cv.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            imgpoints.append(corners2)

            cv.drawChessboardCorners(img, (ROWS, COLS), corners2, ret)
            cv.imshow('img', img)
            cv.waitKey(500)

    cv.destroyAllWindows()

    if len(objpoints) < 10:
        raise SystemExit(f'only {len(objpoints)} boards detected in {len(images)} images; need 10+')

    ret, mtx, dist, rvecs, tvecs = cv.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)

    h, w = img.shape[:2]
    np.savez(OUT_PATH, mtx=mtx, dist=dist, width=w, height=h)
    print(f'saved {OUT_PATH}')

    # reprojection error
    mean_error = 0
    for i in range(len(objpoints)):
        imgpoints2, _ = cv.projectPoints(objpoints[i], rvecs[i], tvecs[i], mtx, dist)
        error = cv.norm(imgpoints[i], imgpoints2, cv.NORM_L2)/len(imgpoints2)
        mean_error += error

    print("total error: {}".format(mean_error/len(objpoints)))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--camera', type=int, help='/dev/videoN index to use; skips the prompt')
    p.add_argument('--count', type=int, default=15, help='stop capturing after this many saved images')
    p.add_argument('--skip-capture', action='store_true', help='just calibrate from the images already saved')
    args, _ = p.parse_known_args()

    if not args.skip_capture:
        cam_idx = args.camera if args.camera is not None else choose_camera()
        if not capture(cam_idx, args.count):
            return
    calibrate()


if __name__ == '__main__':
    main()
