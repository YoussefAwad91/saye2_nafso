"""Start Gazebo with a task world, spawn the robot, and bridge everything to ROS 2.

Usage:
  ros2 launch gazebo sim.launch.py task:=1          # single lane
  ros2 launch gazebo sim.launch.py task:=2 rviz:=true
  ros2 launch gazebo sim.launch.py task:=2 floor:=corridor
"""

import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, Shutdown)
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# task -> (world file, spawn x, spawn y, spawn yaw). Robot faces +x; +y is left.
TASKS = {
    '1': ('task1_lane.sdf', 0.15, 0.0, 0.0),        # centre of the single lane
    '2': ('task2_two_lane.sdf', 0.15, -0.20, 0.0),  # centre of the RIGHT lane
}
SPAWN_Z = 0.047  # Includes a small initial drop onto the 42.5 mm wheels.


def corridor_world(world):
    """Copy a task world, swapping its plain floor and sun for the corridor. Tapes and boxes stay the same."""
    tree = ET.parse(world)
    root = tree.getroot().find('world')
    corridor = ET.parse(os.path.join(os.path.dirname(world), 'corridor', 'corridor.xml')).getroot()
    for old in root.findall('scene') + root.findall('light') + root.findall("model[@name='floor']"):
        root.remove(old)
    root.extend(part for part in corridor if part.tag != 'tape')
    for tape in root.findall("model[@name='lane_tape']//material"):
        tape.extend(corridor.find('tape'))
    with tempfile.NamedTemporaryFile(prefix='corridor_', suffix='.sdf', delete=False) as copy:
        tree.write(copy)
    return copy.name


def launch_setup(context, *args, **kwargs):
    task = LaunchConfiguration('task').perform(context)
    if task not in TASKS:
        raise RuntimeError(f"task must be one of {list(TASKS)}, got '{task}'")
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    level = LaunchConfiguration('noisy').perform(context)
    harsh, all_sensors = level == 'harsh', level == 'sensors'
    extra = LaunchConfiguration('extra_params').perform(context)
    if extra and not os.path.isfile(extra):
        raise RuntimeError(f'extra_params file does not exist: {extra}')
    world_file, x, y, yaw = TASKS[task]

    gz_share = get_package_share_directory('gazebo')
    # Room for whole camera pictures between the programs; without it many are lost on the way.
    os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(gz_share, 'config', 'fastdds.xml'))
    desc_share = get_package_share_directory('description')

    world = os.path.join(gz_share, 'worlds', world_file)
    floor_params = []
    if LaunchConfiguration('floor').perform(context) == 'corridor':
        world = corridor_world(world)
        floor_params = [os.path.join(gz_share, 'config', 'corridor_params.yaml')]
    bridge_cfg = os.path.join(gz_share, 'config', 'bridge.yaml')
    params_file = os.path.join(gz_share, 'config', 'sim_params.yaml')
    def configured(*fixed):
        return [params_file, *floor_params, *fixed] + ([extra] if extra else [])
    xacro_file = os.path.join(desc_share, 'urdf', 'robot.urdf.xacro')
    rviz_cfg = os.path.join(desc_share, 'rviz', 'robot.rviz')
    adapter = os.path.join(gz_share, 'scripts', 'scan_to_range.py')
    wheel_command_adapter = os.path.join(
        gz_share, 'scripts', 'wheel_command_bridge.py')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file]), value_type=str)

    # Track Gazebo itself: a shell wrapper can exit while its children survive SIGINT.
    gazebo = ExecuteProcess(
        cmd=[FindExecutable(name='gz'), 'sim']
            + ([] if LaunchConfiguration('paused').perform(context) == 'true' else ['-r'])
            + (['-s', '--headless-rendering'] if headless else [])
            + [world, '--force-version', '8'],
        additional_env={'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join([
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
            os.environ.get('LD_LIBRARY_PATH', '')]),
            'GZ_SIM_RESOURCE_PATH': os.pathsep.join([
                os.environ.get('GZ_SIM_RESOURCE_PATH', ''), os.path.join(gz_share, 'worlds')])},
        name='gazebo', output='screen', on_exit=Shutdown())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=configured({'robot_description': robot_description}),
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'robot', '-topic', 'robot_description',
                   '-x', str(x), '-y', str(y), '-z', str(SPAWN_Z), '-Y', str(yaw)])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=configured({'config_file': bridge_cfg}),
        remappings=[('camera/image_raw', 'simulation/raw_camera')] if harsh or all_sensors else [])

    lane_detector = Node(
        package='perception', executable='lane_detector_node', output='screen',
        parameters=configured())

    obstacle_detector = Node(
        package='perception', executable='obstacle_detector_node', output='screen',
        parameters=configured())

    lane_controller = Node(
        package='control', executable='lane_controller_node', output='screen',
        parameters=configured())

    diff_drive_controller = Node(
        package='kinematics', executable='diff_drive_controller_node',
        output='screen', parameters=configured())

    localization = Node(
        package='localization', executable='localization_node',
        output='screen', parameters=configured({'initial_x': x, 'initial_y': y, 'initial_yaw': yaw}))

    localization_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=configured(
            {'robot_description': robot_description,
             'frame_prefix': 'localization/'}),
        remappings=[('robot_description', 'localization/robot_description')],
        output='screen')

    mission_manager = Node(
        package='control', executable='mission_manager_node', output='screen',
        parameters=configured({'required_switches': 2 if task == '2' else 0}))

    # Run as a plain script so it works even if the file has no execute bit (Windows mounts).
    noise_args = ['--ros-args', '--params-file', params_file] + (['--params-file', extra] if extra else []) + ['-p', 'noisy:=' + ('true' if harsh or all_sensors else level), '-p', 'harsh:=' + str(harsh).lower(), '-p', 'all_sensors:=' + str(all_sensors).lower(), '-p', 'seed:=' + LaunchConfiguration('seed').perform(context)]
    ultrasonic_adapter = ExecuteProcess(cmd=['python3', adapter] + noise_args, output='screen')
    sensor_adapter = ExecuteProcess(cmd=['python3', os.path.join(gz_share, 'scripts', 'sensor_noise_adapter.py')] + noise_args, output='screen')
    command_args = ['python3', wheel_command_adapter, '--ros-args', '--params-file', params_file]
    if harsh:
        # Name the node: a plain -p loses to the value written for this node in sim_params.yaml.
        command_args += ['-p', 'wheel_command_bridge_node:wheel_command_topic:=simulation/delayed_wheel_commands']
    command_args += ['--params-file', extra] if extra else []
    wheel_command_bridge = ExecuteProcess(cmd=command_args, output='screen')

    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
        parameters=configured(), output='screen')

    viewers = []
    if not headless:
        if LaunchConfiguration('rviz').perform(context) == 'true':
            viewers.append(rviz)
        if LaunchConfiguration('camera').perform(context) == 'true':
            viewers.append(Node(package='rqt_image_view', executable='rqt_image_view',
                                arguments=['/camera/image_raw'], output='screen'))

    return [
        gazebo, robot_state_publisher, localization_state_publisher,
        spawn, bridge,
        sensor_adapter, ultrasonic_adapter, lane_detector, obstacle_detector,
        lane_controller, mission_manager, diff_drive_controller,
        wheel_command_bridge, localization,
    ] + ([ExecuteProcess(cmd=['python3', os.path.join(gz_share, 'scripts', 'tuning_noise.py' if harsh else 'camera_noise.py')] + noise_args,
                         output='screen')] if harsh or all_sensors else []) + viewers


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', choices=list(TASKS),
                              description='1 = single lane, 2 = two lanes with obstacles'),
        DeclareLaunchArgument('floor', default_value='plain', choices=['plain', 'corridor'],
                              description='plain grey floor, or the real corridor (floor, walls and lamps)'),
        DeclareLaunchArgument('noisy', default_value='true', choices=['true', 'false', 'harsh', 'sensors'],
                              description='true = Normal, sensors = Normal plus noisy pictures, drifting gyro and wheel sizes from the seed'),
        DeclareLaunchArgument('extra_params', default_value='', description='Optional ROS YAML layered after defaults'),
        DeclareLaunchArgument('seed', default_value='21'),
        DeclareLaunchArgument('paused', default_value='false', choices=['true', 'false'],
                              description='Open with time stopped; press play in Gazebo to start'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false'],
                              description='Open the robot camera viewer (GUI only)'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Also open RViz'),
        OpaqueFunction(function=launch_setup),
    ])
