"""Publish pictures from the car's camera, each marked with the time it was taken."""

# ros2 run hardware camera_node --ros-args -p source:=picamera2          Pi camera, Raspberry Pi OS
# ros2 run hardware camera_node --ros-args -p source:=v4l2 -p device:=0  USB webcam
# The device can also be a video file, to try the other programs without a camera.

import os
import signal
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

SIZE = (640, 480)       # what the lane detector is set up for


class PiCamera:
    """Raspberry Pi Camera Module 2, through picamera2."""

    FULL_VIEW = (1640, 1232)    # The sensor's own 640x480 mode sees only the middle, about 27 deg.

    def __init__(self, frames_per_s, _device):
        from picamera2 import Picamera2
        if not self.connected():
            raise OSError('no Raspberry Pi camera found. Check the ribbon cable, then run: '
                          'rpicam-hello --list-cameras')
        self.camera = Picamera2()       # Pi cameras come before USB ones
        try:
            self.camera.configure(self.camera.create_video_configuration(
                main={'size': SIZE, 'format': 'RGB888'},     # its name for blue, green, red
                sensor={'output_size': self.FULL_VIEW, 'bit_depth': 10},
                controls={'FrameRate': frames_per_s},
                queue=False))       # never hand over a picture that was waiting
            self.camera.start()
        except Exception:
            self.close()
            raise

    @staticmethod
    def connected():
        from picamera2 import Picamera2
        return any('/usb' not in camera['Id'] for camera in Picamera2.global_camera_info())

    def read(self):
        """Return a picture and its age in seconds."""
        request = self.camera.capture_request(wait=2.0)
        try:
            frame, about = request.make_array('main'), request.get_metadata()
        finally:
            request.release()
        whole = self.camera.camera_properties['PixelArraySize'][0]
        if about['ScalerCrop'][2] < 0.95 * whole:
            raise ValueError(f'The camera shows only {about["ScalerCrop"][2]} of its {whole} '
                             'columns, so every lane position would be wrong')
        now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        return frame, (now - about['SensorTimestamp']) * 1e-9

    def close(self):
        self.camera.close()


class OpenCvCamera:
    """A USB webcam or a video file, through OpenCV. Set its view in robot_params.yaml."""

    def __init__(self, frames_per_s, device):
        import cv2
        self.cv2, self.device = cv2, device
        self.file_pause = 1.0 / frames_per_s if os.path.isfile(device) else 0.0
        self.camera = cv2.VideoCapture(int(device) if device.isdigit() else device,
                                       cv2.CAP_ANY if self.file_pause else cv2.CAP_V4L2)
        for name, value in ((cv2.CAP_PROP_FRAME_WIDTH, SIZE[0]),
                            (cv2.CAP_PROP_FRAME_HEIGHT, SIZE[1]),
                            (cv2.CAP_PROP_FPS, frames_per_s), (cv2.CAP_PROP_BUFFERSIZE, 1)):
            self.camera.set(name, value)

    def read(self):
        """Return a picture and its age in seconds."""
        good, frame = self.camera.read()
        if not good:
            raise OSError(f'"{self.device}" gives no picture (camera missing, in use by another '
                          'program, or the video ended)')
        time.sleep(self.file_pause)
        if frame.shape[1::-1] != SIZE:
            frame = self.cv2.resize(frame, SIZE, interpolation=self.cv2.INTER_AREA)
        age = time.monotonic() - self.camera.get(self.cv2.CAP_PROP_POS_MSEC) * 1e-3
        # Some webcam drivers give no time. Then the moment of reading is the best there is.
        return frame, age if 0.0 <= age <= 1.0 else 0.0

    def close(self):
        self.camera.release()


def choose_camera(source):
    """Return the camera class, and why it is not the Pi camera when 'auto' had to choose."""
    if source not in ('auto', 'picamera2', 'v4l2'):
        raise SystemExit(f"source must be auto, picamera2 or v4l2, not '{source}'")
    why = 'no Raspberry Pi camera found'
    if source != 'v4l2':
        try:
            if PiCamera.connected() or source == 'picamera2':
                return PiCamera, ''
        except ImportError as error:
            why = (f'the Python package {error.name} is missing. Raspberry Pi OS: sudo apt '
                   'install python3-picamera2. Ubuntu has no such package: see the camera report')
        if source == 'picamera2':
            raise SystemExit(f'Camera source picamera2: {why}')
    try:
        import cv2  # noqa: F401
    except ImportError:
        raise SystemExit('Camera source v4l2: the Python package cv2 is missing. '
                         'Run: sudo apt install python3-opencv')
    return OpenCvCamera, why if source == 'auto' else ''


class CameraNode(Node):
    """Publish bgr8 pictures, and open the camera again when it stops answering."""

    def __init__(self):
        super().__init__('camera_node')
        self.open_camera, why = choose_camera(self.declare_parameter('source', 'auto').value)
        if why:
            self.get_logger().warning(f'Using OpenCV instead of the Pi camera: {why}')
        self.frames_per_s = self.declare_parameter('frames_per_s', 30.0).value
        self.device = self.declare_parameter(
            'device', '0', ParameterDescriptor(dynamic_typing=True)).value
        self.frame_id = self.declare_parameter('frame_id', 'camera_link').value
        self.publisher = self.create_publisher(
            Image, self.declare_parameter('image_topic', 'camera/image_raw').value,
            qos_profile_sensor_data)
        self.camera = None

    def take_picture(self):
        try:
            if self.camera is None:
                self.camera = self.open_camera(self.frames_per_s, str(self.device))
                frame, age = self.camera.read()
                self.get_logger().info(f'Pictures from {self.open_camera.__name__}')
            else:
                frame, age = self.camera.read()
        except (RuntimeError, OSError, IndexError) as error:
            self.get_logger().error(f'No picture, trying again in 1 s: {error!r}')
            self.close_camera()
            time.sleep(1.0)
            return
        message = Image(height=SIZE[1], width=SIZE[0], encoding='bgr8', step=3 * SIZE[0])
        message.header.frame_id = self.frame_id
        message.header.stamp = (
            self.get_clock().now() - Duration(seconds=age)).to_msg()
        message.data = frame.tobytes()
        self.publisher.publish(message)

    def close_camera(self):
        if self.camera is not None:
            self.camera.close()
            self.camera = None


def main(args=None):
    # Ctrl+C only sets a flag, so the camera is always closed properly.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CameraNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not closing:
            node.take_picture()
            executor.spin_once(timeout_sec=0.0)
    finally:
        node.close_camera()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
