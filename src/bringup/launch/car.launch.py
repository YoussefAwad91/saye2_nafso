"""Start the car: the ESP32 link, the camera and the driving programs. Usually through start_car.sh.

With fake_esp:=true the same programs drive the simulated car, through a stand-in for the ESP32.
"""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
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
        command += ['-p', 'noisy:=' + setting('noisy'), '-p', 'seed:=' + setting('seed'), '-p', 'late_s:=' + str(float(setting('camera_late_s')))]
        for ours in names:
            command += ['-r', f"{ours}:=esp/{ours.split('/')[0]}"]
        return ExecuteProcess(cmd=command, output='screen')

    return world + [
        script('sensor_noise_adapter.py', 'joint_states', 'imu/data'),      # only its IMU is used
        script('scan_to_range.py', 'ultrasonic/range'),
        script('wheel_command_bridge.py', 'wheel_commands'),
        Node(package='hardware', executable='fake_esp', output='screen',
             parameters=params + [{'port': setting('port'), 'seed': int(setting('seed'))}])] + ([
            script('late_camera.py')] if float(setting('camera_late_s')) else [])


def launch_setup(context):
    def setting(name):
        return LaunchConfiguration(name).perform(context)

    def on(name):
        return setting(name) == 'true'

    fake, task = on('fake_esp'), setting('task')
    config = os.path.join(get_package_share_directory('bringup'), 'config')
    params = [os.path.join(config, 'params.yaml')]
    if on('wheels_only'):
        params.append(os.path.join(config, 'wheels_only.yaml'))
    if setting('extra_params'):
        params.append(setting('extra_params'))
    params += [name for name in setting('measured').split(',') if name]
    params.append({'use_sim_time': fake})

    def program(package, name, **values):
        return Node(package=package, executable=name, output='screen', parameters=params + [values])

    link = [] if setting('port') == 'none' else [
        Node(package='hardware', executable='esp_link_node', output='screen',
             on_exit=None if fake else Shutdown(),       # the simulated car stays, to see it stop
             parameters=params + [{'port': setting('port'), 'use_distance': on('distance')}]),
        program('localization', 'localization_node', initial_x=START_X, initial_y=START_Y[task], initial_yaw=0.),
        program('kinematics', 'diff_drive_controller_node')]
    programs = link
    if not on('distance'):
        programs.append(LogInfo(msg='Distance sensor ignored: the car will not stop for anything in front of it'
                                + ('. It changes lane at change_lane_at_m, wherever the boxes are' if task == '2' else '')))
    tests = on('tests')
    if tests:
        programs.append(program('control', 'car_tests_node', camera_file=setting('camera_file')))
    if on('camera'):
        if not fake:
            programs.append(Node(package='hardware', executable='camera_node', output='screen',
                                 parameters=params + [{'device': setting('camera_device')}]))
        programs += [
            Node(package='perception', executable='lane_detector_node', output='screen',
                 parameters=params + [{'two_lanes': task == '2' and not on('tests')}],
                 remappings=[('camera/image_raw', 'camera/late')] if fake and float(setting('camera_late_s')) else []),
            program('perception', 'obstacle_detector_node'),
            # During tests the test page decides whether the lane controller may drive.
            Node(package='control', executable='lane_controller_node', output='screen', parameters=params,
                 remappings=[('cmd_vel', 'lane_controller/cmd_vel')] if tests else [])]
        if not tests:
            programs.append(program('control', 'mission_manager_node', required_switches=2 if task == '2' else 0,
                                    change_lane_by_distance=task == '2' and not on('distance')))
    return (simulated_car(context, setting, params) if fake else []) + programs


def generate_launch_description():
    def switch(name, default, text):
        return DeclareLaunchArgument(name, default_value=default, description=text, choices=['true', 'false'])

    def value(name, default, text=''):
        return DeclareLaunchArgument(name, default_value=default, description=text)

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', choices=['1', '2'], description='1 = one lane, 2 = two lanes with boxes'),
        value('port', '/tmp/fake_esp', 'The ESP32, for example /dev/serial/by-id/NAME. none = only the camera'),
        switch('fake_esp', 'false', 'Drive the simulated car through a stand-in for the ESP32'),
        switch('camera', 'true', 'false = no camera and no lane programs: only the link, to look at readings'),
        value('camera_device', 'rpicam', 'The Pi camera. 0 = a USB webcam'),
        switch('wheels_only', 'true', 'Position from the wheels alone, while the IMU does not work'),
        switch('distance', 'true', 'false = Task 1 without the distance sensor: the car stops for nothing in front of it'),
        switch('tests', 'false', 'Instead of a task, the page with small tests: http://PI-ADDRESS:8080'),
        value('camera_file', '', 'Where the camera calibration of the test page is kept'),
        value('measured', '', 'More settings files, with commas between them: what the car measured about itself'),
        value('extra_params', '', 'Optional ROS YAML layered on top'),
        # The rest matters only with fake_esp:=true.
        switch('noisy', 'true', 'Normal sensor noise'),
        value('camera_late_s', '0', 'How late each picture arrives, on average'),
        value('seed', '21'), value('floor', 'plain'), value('headless', 'true'), value('paused', 'false'),
        value('rviz', 'false'),
        OpaqueFunction(function=launch_setup)])
