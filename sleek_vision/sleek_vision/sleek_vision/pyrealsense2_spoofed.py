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

from enum import Enum, auto

import cv2
import random
import os.path

def rs2_deproject_pixel_to_point(intrinsics, coords, distance, *args):
    seed = coords[0] + coords[1]
    random.seed(seed)
    x = random.uniform(0, 1) 
    y = random.uniform(0, 1)

    return (x, y, distance)

class frame():
    @staticmethod
    def get_depth_frame():
        return frame()
    
    @staticmethod
    def get_color_frame():
        return frame()
    
    @staticmethod
    def get_data():
        dir = os.path.dirname(__file__)
        img_path = os.path.join(dir, '..','assets','spoofed.png')

        return cv2.imread(img_path)
    
    @staticmethod
    def get_distance(x, y, *args):
        seed = x + y
        random.seed(seed)
        d = random.uniform(0.2, 1)
        return d

class align():
    def __init__(self, *args):
        pass

    @classmethod
    def process(*args):
        return frame()

class format(Enum):
    bgr8 = auto()
    z16 = auto()

class stream():
    def __init__(self):
        pass

    class color():
        pass

    class depth():
        pass

    @staticmethod
    def as_video_stream_profile():
        return profile()

class intrinsics():
    pass

class config():
    @staticmethod
    def enable_stream(*args):
        pass

class device():
    def __init__(self):
        pass

    @staticmethod
    def first_depth_sensor():
        return device()
    
    @staticmethod
    def get_depth_scale():
        return 0.001

class profile():
    def __init__(self):
        pass

    @staticmethod
    def get_device(*args):
        return device()

    @staticmethod
    def get_stream(*args):
        return stream()
    
    @staticmethod
    def get_intrinsics():
        return intrinsics()

class pipeline():
    def __init__(self):    
        pass

    @staticmethod
    def get_active_profile():
        return profile()
    
    @staticmethod
    def start(*args):
        pass

    @staticmethod
    def wait_for_frames():
        return frame()
