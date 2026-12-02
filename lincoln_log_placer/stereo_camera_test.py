import pyrealsense2 as rs
import numpy as np
import cv2

# 1. Configure depth and color streams
pipeline = rs.pipeline()
config = rs.config()

# D457 supports up to 1280x720 at 30fps for both depth and RGB
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

# 2. Start streaming
profile = pipeline.start(config)

# Get the depth scale (converts raw integer depth units to meters, typically 0.001)
depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()

# Align depth frames to the color camera's viewpoint
align = rs.align(rs.stream.color)

try:
    while True:
        # Wait for a coherent pair of frames: depth and color
        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)

        depth_frame = aligned_frames.get_depth_frame()
        color_frame = aligned_frames.get_color_frame()
        if not depth_frame or not color_frame:
            continue

        # Convert images to numpy arrays
        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())

        # Convert raw depth values to real-world meters
        depth_meters = depth_image * depth_scale

        # Example: Get the exact distance at the center pixel (x=320, y=240)
        h, w = depth_image.shape
        center_x, center_y = w // 2, h // 2

        # You can use either depth_frame.get_distance(x, y) or the numpy array:
        center_dist = depth_frame.get_distance(center_x, center_y)

        # Draw a crosshair and display the distance on the RGB image
        cv2.circle(color_image, (center_x, center_y), 5, (0, 255, 0), -1)
        cv2.putText(
            color_image,
            f"Distance: {center_dist:.2f} m",
            (center_x + 10, center_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )

        # Apply a colormap to the depth image for visualization
        depth_colormap = cv2.applyColorMap(
            cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET
        )

        # Stack both images horizontally and display
        images = np.hstack((color_image, depth_colormap))
        cv2.imshow("RealSense D457 (Color + Depth)", images)

        # Press 'q' or ESC to quit
        key = cv2.waitKey(1)
        if key & 0xFF == ord("q") or key == 27:
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
