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
import time
from inference_sdk import InferenceHTTPClient

# Roboflow API клиент
CLIENT = InferenceHTTPClient(
    api_url="https://serverless.roboflow.com",
    api_key=""
)

# Настройка RealSense
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

print("[INFO] Запуск камеры...")
pipeline.start(config)

# Получаем профиль и масштаб глубины
profile = pipeline.get_active_profile()
depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()
print(f"[INFO] Масштаб глубины: {depth_scale}")

# Получаем параметры калибровки камеры
color_stream = profile.get_stream(rs.stream.color)
intrinsics = color_stream.as_video_stream_profile().get_intrinsics()

try:
    while True:
        frames = pipeline.wait_for_frames()
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()

        if not depth_frame or not color_frame:
            continue

        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data())

        # Сохраняем кадр
        img_path = "frame.jpg"
        cv2.imwrite(img_path, color_image)

        # Отправляем изображение в Roboflow
        result = CLIENT.infer(img_path, model_id="custom-workflow-object-detection-ng0ri/8")

        for prediction in result["predictions"]:
            x = int(prediction["x"])
            y = int(prediction["y"])
            w = int(prediction["width"])
            h = int(prediction["height"])
            class_name = prediction["class"]

            x1 = int(x - w / 2)
            y1 = int(y - h / 2)
            x2 = int(x + w / 2)
            y2 = int(y + h / 2)

            # Получаем глубину
            depth = depth_frame.get_distance(x, y)
            coords = rs.rs2_deproject_pixel_to_point(intrinsics, [x, y], depth)
            X, Y, Z = coords

            # Вырезаем объект
            obj_crop = color_image[y1:y2, x1:x2]
            if obj_crop.size == 0:
                continue

            # Градации серого, размытие, бинаризация
            gray = cv2.cvtColor(obj_crop, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            _, mask = cv2.threshold(blurred, 50, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

            # Получаем координаты всех белых пикселей
            ys, xs = np.where(mask == 255)
            pts = np.vstack((xs, ys)).T.astype(np.float32)

            if len(pts) > 10:
                # PCA
                mean = np.mean(pts, axis=0)
                centered = pts - mean
                cov = np.cov(centered.T)
                eigvals, eigvecs = np.linalg.eig(cov)
                major_axis = eigvecs[:, np.argmax(eigvals)]

                angle_rad = np.arctan2(major_axis[1], major_axis[0])
                angle_deg = (np.degrees(angle_rad) + 360) % 180

                # Центр объекта
                center = tuple(np.round(mean).astype(int))

                # Визуализация PCA-оси
                length = 50
                p1 = (int(center[0] + length * major_axis[0]), int(center[1] + length * major_axis[1]))
                p2 = (int(center[0]), int(center[1]))
                cv2.line(obj_crop, p1, p2, (0, 0, 255), 2)

                # Подпись с углом
                cv2.putText(obj_crop, f"Angle: {angle_deg:.1f} deg", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

            # Вставка обратно в изображение
            color_image[y1:y2, x1:x2] = obj_crop

            # Рисуем прямоугольник и подпись с координатами
            cv2.rectangle(color_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = f"{class_name} ({X:.2f}, {Y:.2f}, {Z:.2f}) m"
            cv2.putText(color_image, label, (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)

        # Отображаем результат
        cv2.imshow("3D Detection + Angle", color_image)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

except Exception as e:
    print(f"[ERROR] {e}")

finally:
    print("[INFO] Остановка камеры.")
    pipeline.stop()
    cv2.destroyAllWindows()