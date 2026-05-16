import cv2
import numpy as np
import pyrealsense2 as rs


pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

pipeline.start(config)

frames = pipeline.wait_for_frames()
color = frames.get_color_frame()
depth = frames.get_depth_frame()

color_image = np.asanyarray(color.get_data())
depth_image = np.asanyarray(depth.get_data())

cv2.imshow("color", color_image)
cv2.waitKey(0)

pipeline.stop()
