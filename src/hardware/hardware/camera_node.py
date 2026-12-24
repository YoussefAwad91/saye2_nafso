"""Publish pictures from the car's camera, each marked with the time it was taken."""

import signal
import time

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

    def __init__(self, frames_per_s, _index):
        from picamera2 import Picamera2
        self.camera = Picamera2()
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


class UsbCamera:
    """Any USB webcam, through OpenCV. Its view must be set in robot_params.yaml."""

    def __init__(self, frames_per_s, index):
        import cv2
        self.cv2 = cv2
        self.camera = cv2.VideoCapture(index, cv2.CAP_V4L2)
        for name, value in ((cv2.CAP_PROP_FRAME_WIDTH, SIZE[0]),
                            (cv2.CAP_PROP_FRAME_HEIGHT, SIZE[1]),
                            (cv2.CAP_PROP_FPS, frames_per_s), (cv2.CAP_PROP_BUFFERSIZE, 1)):
            self.camera.set(name, value)

    def read(self):
        """Return a picture and its age in seconds."""
        good, frame = self.camera.read()
        if not good:
            raise OSError('the USB camera gives no picture')
        if frame.shape[1::-1] != SIZE:
            frame = self.cv2.resize(frame, SIZE, interpolation=self.cv2.INTER_AREA)
        age = time.monotonic() - self.camera.get(self.cv2.CAP_PROP_POS_MSEC) * 1e-3
        # Some webcam drivers give no time. Then the moment of reading is the best there is.
        return frame, age if 0.0 <= age <= 1.0 else 0.0

    def close(self):
        self.camera.release()


class CameraNode(Node):
    """Publish bgr8 pictures, and open the camera again when it stops answering."""

    def __init__(self):
        super().__init__('camera_node')
        source = self.declare_parameter('source', 'pi').value
        if source not in ('pi', 'usb'):
            raise ValueError("source must be 'pi' or 'usb'")
        self.open_camera = PiCamera if source == 'pi' else UsbCamera
        self.frames_per_s = self.declare_parameter('frames_per_s', 30.0).value
        self.usb_index = self.declare_parameter('usb_index', 0).value
        self.frame_id = self.declare_parameter('frame_id', 'camera_link').value
        self.publisher = self.create_publisher(
            Image, self.declare_parameter('image_topic', 'camera/image_raw').value,
            qos_profile_sensor_data)
        self.camera = None

    def take_picture(self):
        try:
            if self.camera is None:
                self.camera = self.open_camera(self.frames_per_s, self.usb_index)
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
