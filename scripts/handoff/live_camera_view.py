"""Show the live stereo pair (left | right) in one OpenCV window.

Run inside a container that shares the live simulation's IPC/network namespace
and ROS domain, with DISPLAY pointing at the WSLg X server.
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

import cv2


def _to_bgr(msg):
    channels = 1 if msg.encoding in ('mono8', '8UC1') else 3
    row = int(msg.step)
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if row * int(msg.height) > raw.size:
        return None
    rows = raw.reshape(int(msg.height), row)[:, :int(msg.width) * channels]
    img = rows.reshape(int(msg.height), int(msg.width), channels)
    if channels == 1:
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if msg.encoding in ('rgb8', '8UC3'):
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img.copy()


class StereoView(Node):
    def __init__(self):
        super().__init__('b0_live_camera_view')
        self.name = 'B0 stereo (left | right)'
        cv2.namedWindow(self.name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.name, 1280, 380)
        self.left = None
        self.right = None
        self.create_subscription(Image, '/bluerov2/stereo/left/image_color',
                                 self.on_left, qos_profile_sensor_data)
        self.create_subscription(Image, '/bluerov2/stereo/right/image_color',
                                 self.on_right, qos_profile_sensor_data)

    def _update(self):
        if self.left is None or self.right is None:
            return
        try:
            left = cv2.resize(self.left, (640, 360))
            right = cv2.resize(self.right, (640, 360))
            pair = np.hstack((left, right))
            cv2.line(pair, (640, 0), (640, 360), (255, 255, 255), 1)
            cv2.putText(pair, 'LEFT', (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 255, 0), 2)
            cv2.putText(pair, 'RIGHT', (652, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 255, 0), 2)
            cv2.imshow(self.name, pair)
            if cv2.waitKey(1) & 0xff == 27:  # ESC
                rclpy.shutdown()
        except cv2.error:
            pass

    def on_left(self, msg):
        img = _to_bgr(msg)
        if img is not None:
            self.left = img
            self._update()

    def on_right(self, msg):
        img = _to_bgr(msg)
        if img is not None:
            self.right = img
            self._update()


def main():
    rclpy.init()
    node = StereoView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
