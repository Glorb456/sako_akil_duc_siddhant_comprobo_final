#!/usr/bin/env python3
import os
import socket
import cv2 as cv
import numpy as np

from tag_detector import TagDetector
from widowx_envs.widowx_env_service import WidowXClient, WidowXConfigs

ARM_IP = 'localhost'
ARM_PORT = 5556
GRIPPER_TAG_IDS = (53, 54)
GRIPPER_FORWARD_OFFSET = 0.050575
OUT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'camera_to_base.npz')
MIN_SAMPLES = 3


def gripper_tcp_pose(tags, id_left=GRIPPER_TAG_IDS[0], id_right=GRIPPER_TAG_IDS[1],
                      forward_offset=GRIPPER_FORWARD_OFFSET):
    if id_left not in tags or id_right not in tags:
        return None, None
    pos_l, R_l = tags[id_left][:2]
    pos_r, R_r = tags[id_right][:2]
    midpoint = (pos_l + pos_r) / 2.0
    normal = R_l[:, 2] + R_r[:, 2]
    normal = normal / np.linalg.norm(normal)
    return midpoint + forward_offset * normal, normal


def connect_arm():
    socket.create_connection((ARM_IP, ARM_PORT), timeout=1).close()
    arm = WidowXClient(host=ARM_IP, port=ARM_PORT)
    env_params = dict(WidowXConfigs.DefaultEnvParams)
    env_params['camera_topics'] = []
    arm.init(env_params, image_size=256)
    return arm


def get_ee_position(arm):
    obs = arm.get_observation()
    return None if obs is None else np.array(obs['state'][:3], dtype=np.float64)


def solve_rigid_transform(cam_pts, robot_pts):
    cam_pts, robot_pts = np.asarray(cam_pts), np.asarray(robot_pts)
    cam_centroid, robot_centroid = cam_pts.mean(axis=0), robot_pts.mean(axis=0)
    cam_c, robot_c = cam_pts - cam_centroid, robot_pts - robot_centroid

    U, _, Vt = np.linalg.svd(cam_c.T @ robot_c)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    t = robot_centroid - R @ cam_centroid
    return R, t


def draw(frame, tags, cam_pos, n_samples):
    for tag_id, (_, _, corners) in tags.items():
        corners = corners.astype(int)
        color = (0, 200, 0) if tag_id in GRIPPER_TAG_IDS else (255, 150, 0)
        cv.polylines(frame, [corners], True, color, 2)
        cv.putText(frame, f'ID {tag_id}', (corners[:, 0].min(), corners[:, 1].min() - 8),
                   cv.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv.LINE_AA)

    ok = cam_pos is not None
    status = f'tags {GRIPPER_TAG_IDS}: {"BOTH VISIBLE" if ok else "not both visible"}'
    color = (0, 200, 0) if ok else (0, 0, 255)
    cv.putText(frame, status, (10, 25), cv.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv.LINE_AA)
    cv.putText(frame, f'samples: {n_samples}  [space]=record  [d]=done  [q]=quit',
               (10, 50), cv.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv.LINE_AA)


def main():
    print(f'Connecting to arm server at {ARM_IP}:{ARM_PORT} ...')
    arm = connect_arm()
    print('Opening camera ...')
    detector = TagDetector()

    cam_pts, robot_pts = [], []
    cv.namedWindow('calibrate_camera_to_base', cv.WINDOW_NORMAL)

    try:
        while True:
            frame = detector.read_frame()
            if frame is None:
                continue
            tags = detector.detect_with_corners(frame)
            cam_pos, _ = gripper_tcp_pose(tags)

            draw(frame, tags, cam_pos, len(cam_pts))
            cv.imshow('calibrate_camera_to_base', frame)
            key = cv.waitKey(1) & 0xFF

            if key == ord('q'):
                cam_pts, robot_pts = [], []  # discard, don't save on quit
                break
            if key == ord('d'):
                break
            if key == ord(' '):
                if cam_pos is None:
                    print('  tags not both visible, not recorded')
                    continue
                ee_robot = get_ee_position(arm)
                if ee_robot is None:
                    print('  arm did not report a position, not recorded')
                    continue
                cam_pts.append(cam_pos)
                robot_pts.append(ee_robot)
                print(f'  recorded [{len(cam_pts)}]: camera={cam_pos}, robot={ee_robot}')
    finally:
        detector.release()
        cv.destroyAllWindows()

    if len(cam_pts) < MIN_SAMPLES:
        print(f'Only got {len(cam_pts)} samples, need at least {MIN_SAMPLES}. Not saving.')
        return

    R, t = solve_rigid_transform(cam_pts, robot_pts)
    residuals = [np.linalg.norm((R @ c + t) - r) for c, r in zip(cam_pts, robot_pts)]
    print(f'\nResiduals (m): {[f"{r:.4f}" for r in residuals]}, mean {np.mean(residuals):.4f}')

    np.savez(OUT_PATH, R=R, t=t)
    print(f'Saved {OUT_PATH}')


if __name__ == '__main__':
    main()
