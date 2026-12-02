#!/usr/bin/env python3
"""Live RealSense color + depth feed with OpenCV.

Run:  ~/realsense-venv/bin/python realsense_feed.py
Keys: q / Esc = quit, s = save snapshot

On USB 3, color and depth both come from librealsense.
On USB 2, librealsense can only deliver depth (640x480 @ 6 fps), so color is
read straight from the camera's V4L2 video node and the depth image is
reprojected onto it here (the same thing rs.align does).
"""
import glob
import os
import sys
import time

import cv2
import numpy as np
import pyrealsense2 as rs

# USB 3: color+depth from librealsense, highest bandwidth first. (width, height, fps)
CONFIGS = [
    (848, 480, 30),
    (640, 480, 30),
    (640, 480, 15),
]
# USB 2: depth only from librealsense. 15 fps and up time out on USB 2.
USB2_DEPTH_CONFIGS = [
    (640, 480, 6),
    (480, 270, 6),
]
# USB 2: color via V4L2.
USB2_COLOR = (640, 480, 15)


def find_device():
    ctx = rs.context()
    if len(ctx.devices) == 0:
        sys.exit("No RealSense device found. Check the cable / try another USB port.")
    dev = ctx.devices[0]
    usb = dev.get_info(rs.camera_info.usb_type_descriptor)
    print(f"Found {dev.get_info(rs.camera_info.name)} on USB {usb}")
    return dev, usb.startswith("2")


def start_pipeline(dev, configs, with_color):
    serial = dev.get_info(rs.camera_info.serial_number)
    for w, h, fps in configs:
        pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(serial)
        if with_color:
            cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        try:
            profile = pipeline.start(cfg)
            pipeline.wait_for_frames(8000)  # make sure frames actually arrive
            what = "color+depth" if with_color else "depth"
            print(f"Streaming {what} at {w}x{h} @ {fps} fps")
            return pipeline, profile
        except RuntimeError as e:
            print(f"  {w}x{h}@{fps} failed: {e}")
            try:
                pipeline.stop()
            except RuntimeError:
                pass
    sys.exit("Could not start any stream configuration.")


def find_color_node():
    """The RealSense RGB camera is USB interface x:1.3; its index-0 node is the
    video stream (index 1 is metadata)."""
    for d in sorted(glob.glob("/sys/class/video4linux/video*")):
        try:
            with open(f"{d}/name") as f:
                name = f.read()
            with open(f"{d}/index") as f:
                index = f.read().strip()
            intf = os.path.basename(os.path.realpath(f"{d}/device"))
        except OSError:
            continue
        if "RealSense" in name and intf.endswith(":1.3") and index == "0":
            return "/dev/" + os.path.basename(d)
    return None


def profile_for(dev, stream, w, h):
    """A w x h profile of `stream` read from the device's sensor list, used for
    its calibration (intrinsics/extrinsics) rather than for streaming."""
    for sensor in dev.query_sensors():
        for p in sensor.get_stream_profiles():
            if p.stream_type() != stream:
                continue
            vp = p.as_video_stream_profile()
            if vp.width() == w and vp.height() == h:
                return vp
    sys.exit(f"No {stream} calibration for {w}x{h}.")


class DepthToColorAligner:
    """Reprojects a depth image into the color camera's view, like rs.align,
    for when the color frames don't come from librealsense."""

    def __init__(self, depth_profile, color_profile, depth_scale):
        di = depth_profile.get_intrinsics()
        self.ci = color_profile.get_intrinsics()
        ex = depth_profile.get_extrinsics_to(color_profile)
        u, v = np.meshgrid(np.arange(di.width), np.arange(di.height))
        self.rx = ((u - di.ppx) / di.fx).ravel()
        self.ry = ((v - di.ppy) / di.fy).ravel()
        self.R = np.array(ex.rotation).reshape(3, 3).T  # librealsense is column-major
        self.t = np.array(ex.translation)[:, None]
        self.scale = depth_scale

    def align(self, depth):
        ci = self.ci
        d = depth.ravel()
        valid = d > 0
        raw = d[valid]
        z = raw * self.scale
        pts = self.R @ np.stack([self.rx[valid] * z, self.ry[valid] * z, z]) + self.t
        u = np.floor(pts[0] / pts[2] * ci.fx + ci.ppx).astype(np.int32)
        v = np.floor(pts[1] / pts[2] * ci.fy + ci.ppy).astype(np.int32)
        out = np.zeros((ci.height, ci.width), np.uint16)
        # The depth camera's field of view is wider, so one depth pixel covers
        # more than one color pixel: write each into a 2x2 block to avoid holes.
        for du in (0, 1):
            for dv in (0, 1):
                uu, vv = u + du, v + dv
                m = (uu >= 0) & (uu < ci.width) & (vv >= 0) & (vv < ci.height)
                out[vv[m], uu[m]] = raw[m]
        return out


class Usb3Source:
    def __init__(self, dev):
        self.pipeline, profile = start_pipeline(dev, CONFIGS, with_color=True)
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        self.align = rs.align(rs.stream.color)  # align depth pixels to color pixels

    def read(self):
        frames = self.align.process(self.pipeline.wait_for_frames(5000))
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        if not color_frame or not depth_frame:
            return None, None
        return np.asanyarray(color_frame.get_data()), np.asanyarray(depth_frame.get_data())

    def stop(self):
        self.pipeline.stop()


class Usb2Source:
    def __init__(self, dev):
        self.pipeline, profile = start_pipeline(dev, USB2_DEPTH_CONFIGS, with_color=False)
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()

        node = find_color_node()
        if node is None:
            self.pipeline.stop()
            sys.exit("Could not find the RealSense color camera under /dev/video*.")
        w, h, fps = USB2_COLOR
        self.cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        if not self.cap.read()[0]:
            self.stop()
            sys.exit(f"Could not read color frames from {node}.")
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f"Streaming color from {node} at {w}x{h} (V4L2)")

        # Calibration comes from the sensor lists: the running pipeline's depth
        # profile can't report extrinsics to a color stream it isn't running.
        d = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        self.aligner = DepthToColorAligner(
            profile_for(dev, rs.stream.depth, d.width(), d.height()),
            profile_for(dev, rs.stream.color, w, h),
            self.depth_scale)
        self.depth = None  # latest aligned depth; depth arrives slower than color

    def read(self):
        ok, color = self.cap.read()
        if not ok:
            raise RuntimeError("Lost the color stream.")
        frames = self.pipeline.poll_for_frames()
        if frames:
            depth_frame = frames.get_depth_frame()
            if depth_frame:
                self.depth = self.aligner.align(np.asanyarray(depth_frame.get_data()))
        if self.depth is None:
            return None, None
        return color, self.depth

    def stop(self):
        self.cap.release()
        self.pipeline.stop()


def main():
    dev, usb2 = find_device()
    if usb2:
        print("Camera is on USB 2: using depth from librealsense (6 fps) and\n"
              "color from V4L2. Use a USB 3 port and cable for full performance.")
        source = Usb2Source(dev)
    else:
        source = Usb3Source(dev)

    t0, frames_shown = time.time(), 0
    fps_txt = ""
    try:
        while True:
            color, depth = source.read()
            if color is None:
                continue

            depth_vis = cv2.applyColorMap(
                cv2.convertScaleAbs(depth, alpha=0.03), cv2.COLORMAP_JET)

            # distance at image center
            h, w = depth.shape
            dist_m = depth[h // 2, w // 2] * source.depth_scale
            for img in (color, depth_vis):
                cv2.drawMarker(img, (w // 2, h // 2), (255, 255, 255),
                               cv2.MARKER_CROSS, 20, 2)
            cv2.putText(color, f"center: {dist_m:.2f} m  {fps_txt}", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            cv2.imshow("RealSense (color | depth)", np.hstack((color, depth_vis)))

            frames_shown += 1
            if time.time() - t0 >= 1.0:
                fps_txt = f"{frames_shown / (time.time() - t0):.1f} fps"
                t0, frames_shown = time.time(), 0

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s"):
                ts = time.strftime("%Y%m%d_%H%M%S")
                cv2.imwrite(f"rs_color_{ts}.png", color)
                cv2.imwrite(f"rs_depth_{ts}.png", depth)  # raw 16-bit depth
                print(f"Saved rs_color_{ts}.png / rs_depth_{ts}.png")
    finally:
        source.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
