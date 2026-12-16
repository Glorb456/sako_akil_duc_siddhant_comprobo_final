import cv2
import numpy as np
import pyrealsense2 as rs

ctx = rs.context()
device = ctx.query_devices()[0]
sensors = device.query_sensors()

color_sensor = next(s for s in sensors if s.get_info(rs.camera_info.name) == 'RGB Camera')
ir_sensor = next(s for s in sensors if s.get_info(rs.camera_info.name) == 'Stereo Module')


def find_profile(sensor, stream, index, w, h, fps, fmt):
    for p in sensor.get_stream_profiles():
        vp = p.as_video_stream_profile()
        if (p.stream_type() == stream and p.stream_index() == index and vp.width() == w
                and vp.height() == h and p.fps() == fps and p.format() == fmt):
            return p
    raise RuntimeError(f'no matching profile for {stream}, index {index}, {w}x{h}@{fps}')


color_profile = find_profile(color_sensor, rs.stream.color, 0, 1280, 720, 30, rs.format.bgr8)
ir1_profile = find_profile(ir_sensor, rs.stream.infrared, 1, 640, 480, 30, rs.format.y8)
ir2_profile = find_profile(ir_sensor, rs.stream.infrared, 2, 640, 480, 30, rs.format.y8)

latest = {}


def color_cb(frame):
    latest['color'] = np.asanyarray(frame.as_video_frame().get_data())


def ir_cb(frame):
    idx = frame.as_video_frame().get_profile().stream_index()
    latest[f'ir{idx}'] = np.asanyarray(frame.as_video_frame().get_data())


color_sensor.open(color_profile)
color_sensor.start(color_cb)

ir_sensor.open([ir1_profile, ir2_profile])
ir_sensor.set_option(rs.option.enable_auto_exposure, 0)
ir_sensor.set_option(rs.option.exposure, 8000)
ir_sensor.start(ir_cb)

try:
    while True:
        if 'color' in latest and 'ir1' in latest and 'ir2' in latest:
            ir1_bgr = cv2.resize(cv2.cvtColor(latest['ir1'], cv2.COLOR_GRAY2BGR), (960, 720))
            ir2_bgr = cv2.resize(cv2.cvtColor(latest['ir2'], cv2.COLOR_GRAY2BGR), (960, 720))
            combined = np.hstack([latest['color'], ir1_bgr, ir2_bgr])
            cv2.imshow('color | ir-left | ir-right', combined)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
finally:
    color_sensor.stop()
    color_sensor.close()
    ir_sensor.stop()
    ir_sensor.close()
    cv2.destroyAllWindows()
