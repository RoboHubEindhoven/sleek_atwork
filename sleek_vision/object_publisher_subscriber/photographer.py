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

import numpy as np
import pyrealsense2 as rs
import cv2
import time
import os

# Папка для сохранения фото
save_path = "improve_model_images"
os.makedirs(save_path, exist_ok=True)

try:
    # Настройка камеры
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    print("[INFO] Запускаю pipeline...")
    pipeline.start(config)
    print("[INFO] Pipeline запущен!")

    # Кол-во снимков
    num_photos = 10
    delay = 10  # секунд

    for i in range(num_photos):
        print(f"[INFO] Ожидание {delay} секунд перед снимком #{i+1}...")
        time.sleep(delay)

        # Получаем кадры
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        if not color_frame:
            print("[WARNING] Кадр не получен!")
            continue

        # Преобразуем в numpy и сохраняем
        color_image = np.asanyarray(color_frame.get_data())
        filename = os.path.join(save_path, f"accelerate_model_{i+1}.png")
        cv2.imwrite(filename, color_image)
        print(f"[INFO] Снимок сохранён: {filename}")

    print("[INFO] Съёмка завершена!")

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
