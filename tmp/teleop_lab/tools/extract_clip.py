#!/usr/bin/env python3
"""Extract a raw I420 clip from a bag's sensor_msgs/Image topic."""

import argparse

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

parser = argparse.ArgumentParser()
parser.add_argument('bag')
parser.add_argument('out')
parser.add_argument('--topic', default='/camera/camera/color/image_raw')
parser.add_argument('--start', type=float, default=100.0)
parser.add_argument('--seconds', type=float, default=60.0)
args = parser.parse_args()

reader = rosbag2_py.SequentialReader()
reader.open(
    rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
    rosbag2_py.ConverterOptions('cdr', 'cdr'),
)
reader.set_filter(rosbag2_py.StorageFilter(topics=[args.topic]))
first = None
count = 0
with open(args.out, 'wb') as out:
    while reader.has_next():
        _, data, stamp = reader.read_next()
        first = first or stamp
        t = (stamp - first) / 1e9
        if t < args.start:
            continue
        if t > args.start + args.seconds:
            break
        msg = deserialize_message(data, Image)
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        code = cv2.COLOR_RGB2YUV_I420 if msg.encoding == 'rgb8' else cv2.COLOR_BGR2YUV_I420
        out.write(cv2.cvtColor(frame, code).tobytes())
        count += 1
print(f'{count} frames {msg.width}x{msg.height} {msg.encoding}')
