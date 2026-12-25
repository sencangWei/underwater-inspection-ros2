"""Show the live left stereo camera and Echo FLS image in OpenCV windows.

Run inside a container that shares the live simulation's network namespace and
ROS domain, with DISPLAY pointing at the WSLg X server.  ESC or closing both
windows exits.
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


class CameraView(Node):
    def __init__(self):
        super().__init__('b0_live_camera_view')
        self.names = ('B0 left camera', 'B0 Echo FLS')
        for name in self.names:
            cv2.namedWindow(name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.names[0], 960, 540)
        cv2.resizeWindow(self.names[1], 512, 512)
        self.create_subscription(Image, '/bluerov2/stereo/left/image_color',
                                 self.on_camera, qos_profile_sensor_data)
        self.create_subscription(Image, '/bluerov2/optical_acoustic_fls/image',
                                 self.on_fls, qos_profile_sensor_data)

    def _show(self, name, msg):
        try:
            img = _to_bgr(msg)
            if img is None:
                return
            cv2.imshow(name, img)
            if cv2.waitKey(1) & 0xff == 27:  # ESC
                rclpy.shutdown()
        except cv2.error:
            pass

    def on_camera(self, msg):
        self._show(self.names[0], msg)

    def on_fls(self, msg):
        self._show(self.names[1], msg)


def main():
    rclpy.init()
    node = CameraView()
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
