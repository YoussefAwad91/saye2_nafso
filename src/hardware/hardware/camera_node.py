"""Publish pictures from a USB webcam or a video file, each marked with the time it was taken."""

# The car's own Camera Module 2 uses the camera_ros package instead.
# ros2 run hardware camera_node --ros-args -p device:=0              USB webcam
# ros2 run hardware camera_node --ros-args -p device:=/path/road.avi  video file, played in a loop
# A webcam has another view: set camera_hfov_rad for the lane detector.

import os
import time

import cv2
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

SIZE = (640, 480)       # what the lane detector is set up for


class CameraNode(Node):
    """Publish bgr8 pictures, and open the camera again when it stops answering."""

    def __init__(self):
        super().__init__('camera_node')
        self.device = str(self.declare_parameter(
            'device', '0', ParameterDescriptor(dynamic_typing=True)).value)
        self.frames_per_s = self.declare_parameter('frames_per_s', 30.0).value
        self.frame_id = self.declare_parameter('frame_id', 'camera_link').value
        self.publisher = self.create_publisher(
            Image, self.declare_parameter('image_topic', 'camera/image_raw').value,
            qos_profile_sensor_data)
        self.is_file = os.path.isfile(self.device)
        self.camera = cv2.VideoCapture()
        # A webcam sets its own pace, because reading waits for the next picture. A file does not.
        self.create_timer(1.0 / self.frames_per_s if self.is_file else 0.001, self.take_picture)

    def open_camera(self):
        self.camera.open(int(self.device) if self.device.isdigit() else self.device,
                         cv2.CAP_ANY if self.is_file else cv2.CAP_V4L2)
        for name, value in ((cv2.CAP_PROP_FRAME_WIDTH, SIZE[0]),
                            (cv2.CAP_PROP_FRAME_HEIGHT, SIZE[1]),
                            (cv2.CAP_PROP_FPS, self.frames_per_s), (cv2.CAP_PROP_BUFFERSIZE, 1)):
            self.camera.set(name, value)

    def take_picture(self):
        if not self.camera.isOpened():
            self.open_camera()
        good, frame = self.camera.read()
        if not good:
            self.camera.release()
            if self.is_file:
                self.get_logger().info(f'"{self.device}" ended or is not a video. Starting again')
            else:
                self.get_logger().error(f'No picture from camera "{self.device}": missing, or in '
                                        'use by another program. Trying again')
            time.sleep(1.0)
            return
        if frame.shape[1::-1] != SIZE:
            frame = cv2.resize(frame, SIZE, interpolation=cv2.INTER_AREA)
        age = time.monotonic() - self.camera.get(cv2.CAP_PROP_POS_MSEC) * 1e-3
        if self.is_file or not 0.0 <= age <= 1.0:
            age = 0.0       # Files and some webcams give no time: use the moment of reading.
        message = Image(height=SIZE[1], width=SIZE[0], encoding='bgr8', step=3 * SIZE[0])
        message.header.frame_id = self.frame_id
        message.header.stamp = (self.get_clock().now() - Duration(seconds=age)).to_msg()
        message.data = frame.tobytes()
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.camera.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
