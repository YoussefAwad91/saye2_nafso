"""Start the car: the ESP32 link, the camera and the driving programs. Usually through start_car.sh.

With fake_esp:=true the same programs drive the simulated car, through a stand-in for the ESP32.
"""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

START_Y = {'1': 0., '2': -.20}     # Task 2 starts in the right lane; y = 0 is the middle of the road
START_X = .15                      # the axle, measured from the start of the road


def simulated_car(context, setting, params):
    """Gazebo and its sensors, with the fake ESP between them and our programs."""
    if os.path.islink(setting('port')):     # left by an earlier run: it could lead to any terminal
        os.unlink(setting('port'))
    share = get_package_share_directory('gazebo')
    spec = importlib.util.spec_from_file_location('sim_launch', os.path.join(share, 'launch', 'sim.launch.py'))
    sim = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    world = sim.launch_setup(context)[:5]     # Gazebo, two robot models, the car, the bridge. The rest is ours.

    def script(name, *names):
        command = ['python3', os.path.join(share, 'scripts', name), '--ros-args',
                   '--params-file', os.path.join(share, 'config', 'sim_params.yaml')]
        if setting('extra_params'):
            command += ['--params-file', setting('extra_params')]
        command += ['-p', 'noisy:=' + setting('noisy'), '-p', 'seed:=' + setting('seed')]
        for ours in names:
            command += ['-r', f"{ours}:=esp/{ours.split('/')[0]}"]
        return ExecuteProcess(cmd=command, output='screen')

    return world + [
        script('sensor_noise_adapter.py', 'joint_states', 'imu/data'),
        script('scan_to_range.py', 'ultrasonic/range'),
        script('wheel_command_bridge.py', 'wheel_commands'),
        Node(package='hardware', executable='fake_esp', output='screen',
             parameters=params + [{'port': setting('port')}])]


def pi_camera():
    """The ready-made program for the Raspberry Pi camera, or ours for a USB webcam."""
    try:
        get_package_share_directory('camera_ros')
    except PackageNotFoundError:
        get_logger().warning('camera_ros NOT FOUND: the Pi camera will not work. Trying a USB webcam instead. See pi/CAMERA.md')
        return [Node(package='hardware', executable='camera_node', output='screen')]
    # Without sensor_mode the picture shows only the middle of the view. RGB888 arrives in ROS as bgr8.
    return [Node(package='camera_ros', executable='camera_node', output='screen',
                 parameters=[{'width': 640, 'height': 480, 'sensor_mode': '1640:1232', 'format': 'RGB888',
                              'frame_id': 'camera_link', 'FrameDurationLimits': [33333, 33333]}])]


def launch_setup(context):
    def setting(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return setting(name) == 'true'

    fake, task = on('fake_esp'), setting('task')
    if task == '2' and not on('distance'):
        raise RuntimeError('Task 2 needs the distance sensor to see the boxes: leave out distance:=false')
    config = os.path.join(get_package_share_directory('bringup'), 'config')
    params = [os.path.join(config, 'params.yaml')]
    if on('wheels_only'):
        params.append(os.path.join(config, 'wheels_only.yaml'))
    if setting('extra_params'):
        params.append(setting('extra_params'))
    params.append({'use_sim_time': fake})

    def program(package, name, **values):
        return Node(package=package, executable=name, output='screen', parameters=params + [values])

    programs = [
        Node(package='hardware', executable='esp_link_node', output='screen',
             on_exit=None if fake else Shutdown(),       # the simulated car stays, to see it stop
             parameters=params + [{'port': setting('port'), 'use_distance': on('distance')}]),
        program('localization', 'localization_node', initial_x=START_X, initial_y=START_Y[task], initial_yaw=0.),
        program('kinematics', 'diff_drive_controller_node')]
    if not on('distance'):
        programs.append(LogInfo(msg='Distance sensor ignored: the car will not stop for anything in front of it'))
    if float(setting('straight')) > 0:
        programs.append(program('hardware', 'straight_test', distance_m=float(setting('straight'))))
    elif on('camera'):
        if not fake:
            programs += pi_camera()
        programs += [
            program('perception', 'lane_detector_node'),
            program('perception', 'obstacle_detector_node'),
            program('control', 'lane_controller_node'),
            program('control', 'mission_manager_node', required_switches=2 if task == '2' else 0)]
    return (simulated_car(context, setting, params) if fake else []) + programs


def generate_launch_description():
    def switch(name, default, text):
        return DeclareLaunchArgument(name, default_value=default, description=text, choices=['true', 'false'])

    def value(name, default, text=''):
        return DeclareLaunchArgument(name, default_value=default, description=text)

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', choices=['1', '2'], description='1 = one lane, 2 = two lanes with boxes'),
        value('port', '/tmp/fake_esp', 'The ESP32, for example /dev/serial/by-id/NAME'),
        switch('fake_esp', 'false', 'Drive the simulated car through a stand-in for the ESP32'),
        switch('camera', 'true', 'false = no camera and no lane programs: only the link, to look at readings'),
        switch('wheels_only', 'true', 'Position from the wheels alone, while the IMU does not work'),
        switch('distance', 'true', 'false = Task 1 without the distance sensor: the car stops for nothing in front of it'),
        value('straight', '0', 'Instead of a task, drive straight for this many metres, without the camera'),
        value('extra_params', '', 'Optional ROS YAML layered on top'),
        # The rest matters only with fake_esp:=true.
        switch('noisy', 'true', 'Normal sensor noise'),
        value('seed', '21'), value('floor', 'plain'), value('headless', 'true'), value('paused', 'false'),
        value('rviz', 'false'),
        OpaqueFunction(function=launch_setup)])
