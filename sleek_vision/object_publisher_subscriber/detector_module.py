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

import pyrealsense2 as rs
import numpy as np
import cv2
from ultralytics import YOLO
from collections import deque

# === Angles and coordinates history ===
angle_history = deque(maxlen=5)
coord_history = deque(maxlen=5)
last_angle = None
stable_counter = 0
last_stable = None

# === Model path ===
model = YOLO('/home/robohub/extra_coomunication_RoboHub/src/object_publisher_subscriber/object_publisher_subscriber/models/my_model.pt')

# === Camera configuration ===
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
pipeline.start(config)
align = rs.align(rs.stream.color)

profile = pipeline.get_active_profile()
color_stream = profile.get_stream(rs.stream.color)
intrinsics = color_stream.as_video_stream_profile().get_intrinsics()

# === Smoothening  ===
def smoothed_coords(x, y, z, angle):
    coord_history.append((x, y, z, angle))
    arr = np.array(coord_history)
    return tuple(np.mean(arr, axis=0))


# === Stability check (ослабленный) ===
def confirm_stable(x, y, z, angle, threshold=0.03, min_stable_count=3):
    global stable_counter, last_stable
    current = np.array([x, y, z, angle])

    if last_stable is None:
        last_stable = current
        return False

    if np.linalg.norm(current - last_stable) < threshold:
        stable_counter += 1
    else:
        stable_counter = 0

    last_stable = current
    return stable_counter >= min_stable_count


def detect_one_object():
    global last_angle

    frames = pipeline.wait_for_frames()
    aligned_frames = align.process(frames)
    depth_frame = aligned_frames.get_depth_frame()
    color_frame = aligned_frames.get_color_frame()

    if not depth_frame or not color_frame:
        return None

    depth_image = np.asanyarray(depth_frame.get_data())
    color_image = np.asanyarray(color_frame.get_data())

    results = model(color_image)
    for result in results:
        for box in result.boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)
            class_id = int(box.cls[0])
            class_name = model.names[class_id]
            depth = depth_frame.get_distance(cx, cy)
            coords = rs.rs2_deproject_pixel_to_point(intrinsics, [cx, cy], depth)
            X, Y, Z = coords

            obj_crop = color_image[y1:y2, x1:x2]
            if obj_crop.size == 0:
                continue

            gray = cv2.cvtColor(obj_crop, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            _, mask = cv2.threshold(blurred, 50, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

            ys, xs = np.where(mask == 255)
            pts = np.vstack((xs, ys)).T.astype(np.float32)

            if len(pts) > 10:
                mean = np.mean(pts, axis=0)
                centered = pts - mean
                cov = np.cov(centered.T)
                eigvals, eigvecs = np.linalg.eig(cov)
                major_axis = eigvecs[:, np.argmax(eigvals)]
                angle_rad = np.arctan2(major_axis[1], major_axis[0])
                angle_deg_raw = (np.degrees(angle_rad) + 360) % 180

                angle_history.append(angle_deg_raw)
                smoothed_angle = sum(angle_history) / len(angle_history)
                last_angle = smoothed_angle  # Убираем "жесткий фильтр"
                final_angle = round(smoothed_angle / 5) * 5
            else:
                final_angle = 0  # Если угол не найден — пусть будет 0

            # === Фильтрация и стабилизация координат ===
            smoothed_x, smoothed_y, smoothed_z, smoothed_angle = smoothed_coords(X, Y, Z, final_angle)

            if confirm_stable(smoothed_x, smoothed_y, smoothed_z, smoothed_angle):
                print(f"[DEBUG] Detected: {class_name}, XYZ: ({smoothed_x:.2f}, {smoothed_y:.2f}, {smoothed_z:.2f}), Angle: {smoothed_angle:.2f}")
                return (smoothed_x, smoothed_y, smoothed_z, smoothed_angle)
            else:
                print(f"[DEBUG] Object not stable yet: ({smoothed_x:.2f}, {smoothed_y:.2f}, {smoothed_z:.2f}, angle: {smoothed_angle:.2f})")

    return None
