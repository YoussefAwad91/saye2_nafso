"""Start Gazebo with a task world, spawn the robot, and bridge everything to ROS 2.

Usage:
  ros2 launch gazebo sim.launch.py task:=1          # single lane
  ros2 launch gazebo sim.launch.py task:=2 rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# task -> (world file, spawn x, spawn y, spawn yaw). Robot faces +x; +y is left.
TASKS = {
    '1': ('task1_lane.sdf', 0.15, 0.0, 0.0),        # centre of the single lane
    '2': ('task2_two_lane.sdf', 0.15, -0.20, 0.0),  # centre of the RIGHT lane
}
SPAWN_Z = 0.04  # base_link sits 0.035 m above ground (wheel radius)


def launch_setup(context, *args, **kwargs):
    task = LaunchConfiguration('task').perform(context)
    if task not in TASKS:
        raise RuntimeError(f"task must be one of {list(TASKS)}, got '{task}'")
    world_file, x, y, yaw = TASKS[task]

    gz_share = get_package_share_directory('gazebo')
    desc_share = get_package_share_directory('description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world = os.path.join(gz_share, 'worlds', world_file)
    bridge_cfg = os.path.join(gz_share, 'config', 'bridge.yaml')
    params_file = os.path.join(gz_share, 'config', 'sim_params.yaml')
    xacro_file = os.path.join(desc_share, 'urdf', 'robot.urdf.xacro')
    rviz_cfg = os.path.join(desc_share, 'rviz', 'robot.rviz')
    adapter = os.path.join(gz_share, 'scripts', 'scan_to_range.py')
    wheel_command_adapter = os.path.join(
        gz_share, 'scripts', 'wheel_command_bridge.py')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}', 'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[params_file, {'robot_description': robot_description}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'robot', '-topic', 'robot_description',
                   '-x', str(x), '-y', str(y), '-z', str(SPAWN_Z), '-Y', str(yaw)])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[params_file, {'config_file': bridge_cfg}])

    lane_detector = Node(
        package='perception', executable='lane_detector_node', output='screen',
        parameters=[params_file])

    obstacle_detector = Node(
        package='perception', executable='obstacle_detector_node', output='screen',
        parameters=[params_file])

    lane_controller = Node(
        package='control', executable='lane_controller_node', output='screen',
        parameters=[params_file])

    diff_drive_controller = Node(
        package='kinematics', executable='diff_drive_controller_node',
        output='screen', parameters=[params_file])

    localization = Node(
        package='localization', executable='localization_node',
        output='screen', parameters=[params_file])

    localization_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[
            params_file,
            {'robot_description': robot_description,
             'frame_prefix': 'localization/'},
        ],
        remappings=[('robot_description', 'localization/robot_description')],
        output='screen')

    mission_manager = Node(
        package='control', executable='mission_manager_node', output='screen',
        parameters=[params_file])

    # Run as a plain script so it works even if the file has no execute bit (Windows mounts).
    ultrasonic_adapter = ExecuteProcess(cmd=['python3', adapter], output='screen')
    wheel_command_bridge = ExecuteProcess(
        cmd=[
            'python3', wheel_command_adapter, '--ros-args',
            '--params-file', params_file,
        ],
        output='screen')

    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
        parameters=[params_file], output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')))

    return [
        gazebo, robot_state_publisher, localization_state_publisher,
        spawn, bridge,
        ultrasonic_adapter, lane_detector, obstacle_detector,
        lane_controller, mission_manager, diff_drive_controller,
        wheel_command_bridge, localization, rviz,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', choices=list(TASKS),
                              description='1 = single lane, 2 = two lanes with obstacles'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Also open RViz'),
        OpaqueFunction(function=launch_setup),
    ])
