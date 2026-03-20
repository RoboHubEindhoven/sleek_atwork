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

import pyrealsense2 as rs
import numpy as np
import cv2
from ultralytics import YOLO
import os
import sys
from collections import deque

angle_history = deque(maxlen=5)
last_angle = None
angle_threshold = 2  # минимальное изменение для обновления угла

# === Load the local model ===
model_path = "/home/robohub/extra_coomunication_RoboHub/src/object_publisher_subscriber/object_publisher_subscriber/improved_model/my_model.pt"
if not os.path.exists(model_path):
    print(f"[ERROR] Model not found: {model_path}")
    sys.exit(1)

model = YOLO(model_path)

# === Configure the RealSense camera ===
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
pipeline.start(config)

# Get camera intrinsics
profile = pipeline.get_active_profile()
color_stream = profile.get_stream(rs.stream.color)
intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()
print(f"[INFO] Depth scale: {depth_scale}")

align = rs.align(rs.stream.color)  # Align depth to color

try:
    while True:
        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)

        depth_frame = aligned_frames.get_depth_frame()
        color_frame = aligned_frames.get_color_frame()

        if not depth_frame or not color_frame:
            continue

        # Convert frames to numpy arrays
        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())

        # === model object detection ===
        results = model(color_image)

        for result in results:
            for box in result.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)
                class_id = int(box.cls[0])
                class_name = model.names[class_id]

                # Get depth and deproject to 3D coordinates
                depth = depth_frame.get_distance(cx, cy)
                coords = rs.rs2_deproject_pixel_to_point(intrinsics, [cx, cy], depth)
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
                    angle_deg_raw = (np.degrees(angle_rad) + 360) % 180  # необработанный угол

                    # --- СГЛАЖИВАНИЕ + ГИСТЕРЕЗИС + ОКРУГЛЕНИЕ ---
                    angle_history.append(angle_deg_raw)
                    smoothed = sum(angle_history) / len(angle_history)

                    if last_angle is None or abs(smoothed - last_angle) > angle_threshold:
                        last_angle = smoothed

                    final_angle = round(last_angle / 5) * 5  # округление до 5°

                    # === ВИЗУАЛИЗАЦИЯ ===
                    center_x = int(x1 + mean[0])
                    center_y = int(y1 + mean[1])
                    length = 50
                    p1 = (
                        int(center_x + length * major_axis[0]),
                        int(center_y + length * major_axis[1])
                    )
                    p2 = (center_x, center_y)
                    cv2.line(color_image, p1, p2, (0, 0, 255), 2)

                    # Draw angle value
                    cv2.putText(color_image, f"Angle: {final_angle:.1f} deg",
                                (center_x + 10, center_y - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

                    print(f"       Orientation angle: {final_angle:.1f} deg")

                # Visualization
                cv2.rectangle(color_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(color_image, f"{class_name}", (x1, y1 - 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
                cv2.putText(color_image, f"Z: {Z:.2f} m", (x1, y1 - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                cv2.putText(color_image, f"X: {X:.2f} Y: {Y:.2f}", (x1, y2 + 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

                # Print data to terminal
                print(f"[INFO] {class_name}:")
                print(f"       Coordinates (X, Y, Z): ({X:.3f}, {Y:.3f}, {Z:.3f}) m")

        # Show result in a window
        cv2.imshow("Custom YOLO model + Depth + Angle", color_image)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

except Exception as e:
    print(f"[ERROR] {e}")

finally:
    print("[INFO] Stopping camera.")
    pipeline.stop()
    cv2.destroyAllWindows()
