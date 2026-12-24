#!/usr/bin/env python3
"""See live what the lane detector sees, in a browser: http://PI-ADDRESS:8080

    source ~/ros2_carlink/install/setup.bash
    python3 pi/lane_view.py

Runs the car's own camera program and lane detector with pi/car.yaml. The wheels stay off.
Red = seen as tape. Green = the lane it found. Blue = where the picture is ignored above.
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import math
import os
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from interfaces.msg import LaneInfo
import numpy as np
from perception.lane_detector_node import _find_tape, camera_mount
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
FILES = [os.path.join(get_package_share_directory('bringup'), 'config', 'params.yaml'), os.path.join(HERE, 'car.yaml')]


def settings():
    """The lane detector's settings, car.yaml on top of params.yaml."""
    merged = {}
    for name in FILES:
        with open(name) as file:
            merged.update((yaml.safe_load(file) or {}).get('lane_detector_node', {}).get('ros__parameters', {}))
    return merged


def on_picture(forward, left, camera, size):
    """Pixel of a point on the floor, in metres from the camera."""
    hfov, pitch, height = camera
    focal = size[0] / (2 * math.tan(hfov / 2))
    depth = forward * math.cos(pitch) + height * math.sin(pitch)
    down = height * math.cos(pitch) - forward * math.sin(pitch)
    return int(size[0] / 2 - focal * left / depth), int(size[1] / 2 + focal * down / depth)


def draw(picture, lane, use, camera):
    """Mark the tape, the lane and the numbers on the picture."""
    height, width = picture.shape[:2]
    top = int(height * use['roi_top_fraction'])
    grey = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY)[top:]
    tape = _find_tape(grey, use['black_threshold'], use['max_relative_brightness'])
    picture[top:][tape] = (0, 0, 255)
    cv2.line(picture, (0, top), (width, top), (255, 120, 0), 1)
    if lane and lane.lane_detected:
        for side in (-.5, 0, .5):
            points = [on_picture(x, lane.lateral_offset + side * use['lane_width_m'] + (x - .35) * math.tan(lane.heading_error),
                                 camera, (width, height)) for x in np.linspace(.2, 1.5, 14)]
            cv2.polylines(picture, [np.array(points)], False, (0, 255, 0), 2 if side else 1)
        way = 'left' if lane.lateral_offset > 0 else 'right'
        text = (f'LANE  centre {abs(lane.lateral_offset) * 100:.1f} cm to the {way}   '
                f'turn {math.degrees(lane.heading_error):+.0f} deg   sure {lane.confidence * 100:.0f}%')
    else:
        text = 'NO LANE'
    dark, floor = np.percentile(grey, (2, 50))
    for line, y in ((text, 24), (f'darkest {dark:.0f}, floor {floor:.0f}, tape is under {use["black_threshold"]}', height - 12)):
        cv2.putText(picture, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 0), 4)
        cv2.putText(picture, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
    return picture


class Page(BaseHTTPRequestHandler):
    jpeg = None

    def do_GET(self):
        self.send_response(200)
        if self.path == '/':
            self.send_header('Content-Type', 'text/html')
            self.end_headers()
            self.wfile.write(b'<body style="background:#181818;margin:0;text-align:center"><img src="/live" style="width:100%;max-width:960px">')
            return
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=F')
        self.end_headers()
        sent = None
        try:
            while True:
                if Page.jpeg is not sent:
                    sent = Page.jpeg
                    self.wfile.write(b'--F\r\nContent-Type: image/jpeg\r\n\r\n' + sent + b'\r\n')
                time.sleep(.03)
        except OSError:
            pass

    def log_message(self, *_):
        pass


def main():
    use = settings()
    with open(os.path.join(get_package_share_directory('description'), 'config', 'robot_params.yaml')) as file:
        mount = camera_mount(yaml.safe_load(file))
    camera = tuple(use.get(name, value) for name, value in zip(
        ('camera_hfov_rad', 'camera_pitch_rad', 'camera_height_m'), mount))
    files = [word for name in FILES for word in ('--params-file', name)]
    programs = [subprocess.Popen(['ros2', 'run', *name, '--ros-args', *files, *more], start_new_session=True) for name, more in (
        (('hardware', 'camera_node'), ('-p', 'device:=rpicam')), (('perception', 'lane_detector_node'), ()))]
    rclpy.init()
    node, bridge, lanes = rclpy.create_node('lane_view'), CvBridge(), []

    def show(message):
        picture = draw(bridge.imgmsg_to_cv2(message, 'bgr8').copy(), lanes[-1] if lanes else None, use, camera)
        Page.jpeg = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()

    def remember(lane):
        lanes[:] = [lane]

    node.create_subscription(LaneInfo, use['lane_info_topic'], remember, 10)
    node.create_subscription(Image, use['image_topic'], show, qos_profile_sensor_data)
    server = ThreadingHTTPServer(('0.0.0.0', 8080), Page)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('Open http://PI-ADDRESS:8080 in a browser. Ctrl+C stops it')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    for program in programs:
        os.killpg(program.pid, signal.SIGINT)
    for program in programs:
        program.wait()


if __name__ == '__main__':
    main()
