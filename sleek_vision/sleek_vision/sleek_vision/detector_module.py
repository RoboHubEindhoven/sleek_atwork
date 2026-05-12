# Copyright (C) 2025  RoboHub Eindhoven
#
# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# version 2 as published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# detector_module.py

import pyrealsense2 as rs_real
import sleek_vision.pyrealsense2_spoofed as rs_spoofed
import numpy as np
import cv2
from ultralytics import YOLO
import ultralytics.utils as ultralytics_utils
import logging
from collections import deque
import os.path

def ClassNameToRoboCupID(name: str):
    match name.lower().replace(" ", "").replace("_", ""):
        # Basic Object Set
        case "smallblackprofile":   return 11  # F20_20_B
        case "smallgrayprofile":    return 12  # F20_20_G
        case "largeblackprofile":   return 13  # S40_40_B
        case "largegrayprofile":    return 14  # S40_40_G
        case "screw":               return 15  # M20_100
        case "smallnut":            return 16  # M20
        case "largenut":            return 17  # M30
        case "roundprofile":        return 18  # R20

        # Advanced Object Set
        case "axis":                return 20  # Axis2
        case "bearing":             return 21  # Bearing2
        case "housing":             return 22
        case "motor":               return 23  # Motor2
        case "spacer":              return 24
        case "screwdriver":         return 25
        case "wrench":              return 26
        case "drill":               return 27
        case "allenkey":            return 28

        # Rockin Set
        case "bearingbox":          return 31
        case "bearingrockin":       return 32
        case "axisrockin":          return 33
        case "distancetube":        return 34
        case "motorrockin":         return 35

        # Container Set
        case "containerred":        return 40
        case "containerblue":       return 41

        # Cavity Set
        case "f2020h":              return 50
        case "f2020v":              return 51
        case "f2020f":              return 52
        case "s4040h":              return 53
        case "s4040v":              return 54
        case "s4040f":              return 55
        case "m20h":                return 56
        case "m20v":                return 57
        case "m20f":                return 58
        case "m20100h":             return 59
        case "m20100v":             return 60
        case "m20100f":             return 61
        case "m30h":                return 62
        case "m30v":                return 63
        case "m30f":                return 64
        case "r20h":                return 65
        case "r20v":                return 66
        case "r20f":                return 67

        # Error
        case _:                     return -1

class Detector():
    def __init__(self, spoof_camera: bool = False):
        # Select the spoofed or real realsense lib
        if spoof_camera == True:
            self.rs = rs_spoofed
        else:
            self.rs = rs_real

        # Disable YOLO information output
        ultralytics_utils.LOGGER.setLevel(logging.WARN)

        # === Angle history ===
        self.angle_history = dict()
        self.last_angle = dict()
        self.angle_threshold = 0.5 # minimum change to update the angle
        self.angle_history_count = 1

        # === self.model path ===
        dir = os.path.dirname(__file__)
        model_path = os.path.join(dir, '..','assets','models','improved_model.pt')
        self.model = YOLO(model_path, task="detect")

        # === Configure the RealSense camera ===
        self.pipeline = self.rs.pipeline()
        self.config = self.rs.config()
        self.config.enable_stream(self.rs.stream.color, 640, 480, self.rs.format.bgr8, 30)
        self.config.enable_stream(self.rs.stream.depth, 640, 480, self.rs.format.z16, 30)
        self.pipeline.start(self.config)

        # Get camera intrinsics
        self.profile = self.pipeline.get_active_profile()
        self.color_stream = self.profile.get_stream(self.rs.stream.color)
        self.intrinsics = self.color_stream.as_video_stream_profile().get_intrinsics()
        self.depth_sensor = self.profile.get_device().first_depth_sensor()
        self.depth_scale = self.depth_sensor.get_depth_scale()
        self.align = self.rs.align(self.rs.stream.color)  # Align depth to color

    def detect(self):
        detected_objects = list()

        try:
            frames = self.pipeline.wait_for_frames()
            aligned_frames = self.align.process(frames)

            depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()

            if not depth_frame or not color_frame:
                raise LookupError

            # Convert frames to numpy arrays
            depth_image = np.asanyarray(depth_frame.get_data())
            color_image = np.asanyarray(color_frame.get_data())

            # === model object detection ===
            results = self.model.predict(color_image)

            for result in results:
                for box in result.boxes:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    cx = int((x1 + x2) / 2)
                    cy = int((y1 + y2) / 2)
                    class_id = int(box.cls[0])
                    class_name = self.model.names[class_id]

                    # Get depth and deproject to 3D coordinates
                    depth = depth_frame.get_distance(cx, cy)
                    coords = self.rs.rs2_deproject_pixel_to_point(self.intrinsics, [cx, cy], depth)
                    X, Y, Z = coords

                    # Crop detected object region
                    obj_crop = color_image[y1:y2, x1:x2]
                    if obj_crop.size == 0:
                        continue

                    # Preprocessing
                    gray = cv2.cvtColor(obj_crop, cv2.COLOR_BGR2GRAY)
                    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
                    _, mask = cv2.threshold(blurred, 50, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

                    ys, xs = np.where(mask == 255)
                    pts = np.vstack((xs, ys)).T.astype(np.float32)

                    angle_deg = None
                    if len(pts) > 10:
                        # PCA to estimate orientation angle
                        mean = np.mean(pts, axis=0)
                        centered = pts - mean
                        cov = np.cov(centered.T)
                        eigvals, eigvecs = np.linalg.eig(cov)
                        major_axis = eigvecs[:, np.argmax(eigvals)]

                        angle_rad = np.arctan2(major_axis[1], major_axis[0])
                        angle_deg_raw = (np.degrees(angle_rad) + 360) % 180  # raw angle

                        # --- SMOOTHING + HYSTERESIS + ROUNDING ---
                        object_id = ClassNameToRoboCupID(class_name)

                        # Create deque when object id is first detected
                        if self.angle_history.get(object_id) is None:
                            self.angle_history[object_id] = deque(maxlen=self.angle_history_count)

                        self.angle_history.get(object_id).append(angle_deg_raw)
                        smoothed = sum(self.angle_history.get(object_id)) / len(self.angle_history.get(object_id))

                        if self.last_angle.get(object_id) is None or abs(smoothed - self.last_angle.get(object_id)) > self.angle_threshold:
                            self.last_angle[object_id] = smoothed

                        final_angle = round(self.last_angle.get(object_id))  # round to 1°

                        # store object
                        detected_object = (object_id, X, Y, Z, final_angle)

                        if object_id != -1:
                            detected_objects.append(detected_object)

        except Exception as e:
            print(f"[ERROR] {e}")

        # Return objects
        return detected_objects