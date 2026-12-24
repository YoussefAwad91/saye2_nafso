#!/usr/bin/env python3
"""Save one 640 x 480 picture that uses the camera's whole view.

    python3 pi/take_picture.py [picture.jpg]

The sensor's own 640 x 480 mode shows only the middle of the view, so this reads the
full-view 1640 x 1232 mode and shrinks it.
"""
import os
import signal
import subprocess
import sys
import time


def ros(path):
    """The Pi camera, through the same ROS program the car uses. Needs ROS: source /opt/ros/jazzy/setup.bash"""
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    camera = subprocess.Popen(
        ['ros2', 'run', 'camera_ros', 'camera_node', '--ros-args', '-p', 'width:=640', '-p', 'height:=480',
         '-p', 'sensor_mode:="1640:1232"', '-p', 'format:=RGB888'], start_new_session=True)
    rclpy.init()
    node, pictures = rclpy.create_node('take_picture'), []
    node.create_subscription(Image, '/camera/image_raw', pictures.append, qos_profile_sensor_data)
    try:
        end = time.monotonic() + 20
        while len(pictures) < 30:       # let the brightness settle
            rclpy.spin_once(node, timeout_sec=.2)
            if camera.poll() is not None or time.monotonic() > end:
                raise RuntimeError('camera_ros gave no pictures; its own messages are above')
        cv2.imwrite(path, CvBridge().imgmsg_to_cv2(pictures[-1], 'bgr8'))
    finally:
        if camera.poll() is None:
            os.killpg(camera.pid, signal.SIGINT)
        node.destroy_node()
        rclpy.try_shutdown()


def usb(path):
    import cv2
    camera = cv2.VideoCapture(0)
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    try:
        for _ in range(30):
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError('no picture from /dev/video0')
        cv2.imwrite(path, frame)
    finally:
        camera.release()


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'picture.jpg'
    for way in (ros, usb):
        try:
            way(path)
        except Exception as error:      # any missing part means: try the next way
            print(f'{way.__name__}: {error}')
            continue
        print(f'Saved {path} with {way.__name__}')
        return
    sys.exit('No picture. Send this output and the output of pi/check.sh')


if __name__ == '__main__':
    main()
