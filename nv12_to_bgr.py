#!/usr/bin/env python3
"""Convert packed NV12 ROS 2 images, including HASCO's plane-height format."""

import cv2
import numpy as np
import rclpy
import time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class Nv12ToBgr(Node):
    def __init__(self):
        super().__init__('nv12_to_bgr')
        self.declare_parameter('input_topic', '/Data_Cam_Global')
        self.declare_parameter('output_topic', '/Data_Cam_Global_bgr')
        self.declare_parameter('output_width', 800)
        self.declare_parameter('output_height', 640)
        self.declare_parameter('max_fps', 5.0)
        self.output_width = int(self.get_parameter('output_width').value)
        self.output_height = int(self.get_parameter('output_height').value)
        max_fps = float(self.get_parameter('max_fps').value)
        if self.output_width <= 0 or self.output_height <= 0 or max_fps <= 0:
            raise ValueError('Output dimensions and max_fps must be positive')
        self.period = 1.0 / max_fps
        self.last_publish = float('-inf')
        cv2.setNumThreads(1)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = self.create_publisher(
            Image, self.get_parameter('output_topic').value, output_qos)
        self.subscription = self.create_subscription(
            Image, self.get_parameter('input_topic').value, self.convert, qos)
        self.received = 0
        self.get_logger().info('NV12 converter ready; waiting for images')

    def convert(self, msg):
        now = time.monotonic()
        if now - self.last_publish < self.period:
            return
        try:
            if msg.encoding.lower() != 'nv12':
                raise ValueError(f'Expected nv12, received {msg.encoding}')
            width, stride = int(msg.width), int(msg.step)
            if width <= 0 or width % 2 or stride < width:
                raise ValueError(f'Invalid width/step: {width}/{stride}')
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            if raw.size % stride:
                raise ValueError('Image data does not contain complete rows')
            rows = raw.size // stride
            # HASCO reports Y+UV plane rows as msg.height. Standard producers
            # report only the visible Y-plane height. Accept both conventions.
            if rows == msg.height:
                if rows % 3:
                    raise ValueError('Packed NV12 plane height must divide by 3')
                height = rows * 2 // 3
            elif msg.height % 2 == 0 and rows == msg.height * 3 // 2:
                height = int(msg.height)
            else:
                raise ValueError(f'Unexpected height/data: {msg.height}/{rows} rows')
            packed = np.ascontiguousarray(raw.reshape(rows, stride)[:, :width])
            bgr = cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_NV12)
            bgr = cv2.resize(bgr, (self.output_width, self.output_height),
                             interpolation=cv2.INTER_AREA)
            output = Image()
            output.header = msg.header
            output.height = self.output_height
            output.width = self.output_width
            output.encoding = 'bgr8'
            output.is_bigendian = 0
            output.step = self.output_width * 3
            output.data = bgr.tobytes()
            self.publisher.publish(output)
            self.last_publish = now
            self.received += 1
            if self.received == 1:
                self.get_logger().info(
                    f'Publishing BGR images: {self.output_width}x{self.output_height}, '
                    f'max {1.0 / self.period:g} FPS (input {width}x{height})')
        except (ValueError, cv2.error) as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = Nv12ToBgr()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
