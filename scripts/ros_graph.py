#!/usr/bin/env python3
"""Node graph and node table taken from the running system.

Usage, while a simulation runs: ros_graph.py OUTPUT_FOLDER [--wait SECONDS]
It asks ROS who publishes and who listens, times every topic for four seconds and draws the result.
"""
import argparse
import csv
from pathlib import Path
import re
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
HIDDEN = {'/rosout', '/parameter_events', '/clock'}
QUIET = HIDDEN | {'/tf', '/tf_static', '/robot_description'}   # left out of the clean graph

# node: group, package, purpose, source file, main function
NODES = {
    'lane_detector_node': ('Perception', 'perception', 'Finds the lane centre and heading in the camera image', 'src/perception/perception/lane_detector_node.py', '_estimate_lanes'),
    'obstacle_detector_node': ('Perception', 'perception', 'Turns a range reading into box, clear or missing', 'src/perception/perception/obstacle_detector_node.py', '_on_range'),
    'localization_node': ('Localization', 'localization', 'Estimates position from wheels and gyro', 'src/localization/localization/localization_node.py', 'imu'),
    'mission_manager_node': ('Control', 'control', 'Chooses the lane, decides when to stop and when the run is over', 'src/control/control/mission_manager_node.py', '_try_switch_lane'),
    'lane_controller_node': ('Control', 'control', 'Steers along the lane or the lane-change path', 'src/control/control/lane_controller_node.py', '_control_step'),
    'diff_drive_controller_node': ('Control', 'kinematics', 'Turns a speed and turn command into two wheel speeds', 'src/kinematics/kinematics/diff_drive_controller_node.py', '_on_command'),
    'ros_gz_bridge': ('Simulator', 'ros_gz_bridge', 'Carries messages between Gazebo and ROS', 'src/gazebo/config/bridge.yaml', None),
    'sensor_noise_adapter': ('Simulator', 'gazebo', 'Adds noise to the wheel sensors and gyro', 'src/gazebo/scripts/sensor_noise_adapter.py', None),
    'ultrasonic_sim_adapter': ('Simulator', 'gazebo', 'Turns the Gazebo beam into a noisy range reading', 'src/gazebo/scripts/scan_to_range.py', None),
    'wheel_command_bridge_node': ('Simulator', 'gazebo', 'Sends each wheel its speed', 'src/gazebo/scripts/wheel_command_bridge.py', None),
    'harsh_transport': ('Simulator', 'gazebo', 'Delays commands and slows the camera in harsh runs', 'src/gazebo/scripts/tuning_noise.py', None),
    'camera_noise': ('Simulator', 'gazebo', 'Spoils the camera pictures in the New noise option', 'src/gazebo/scripts/camera_noise.py', None),
    'robot_state_publisher': ('Simulator', 'robot_state_publisher', 'Publishes where each robot part is', 'src/description/urdf/robot.urdf.xacro', None),
    'simulation_evaluator': ('Scoring only', 'scripts', 'Records the run and the true position; publishes nothing', 'scripts/evaluate_simulation.py', 'record')}
COLOURS = {'Perception': '#e9d8a6', 'Localization': '#f0c3a8', 'Control': '#cfe0c3', 'Simulator': '#e3e0d8', 'Scoring only': '#d9cfe8', 'Viewers': '#ffffff'}


def bookmark(path, function):
    """File and line of a function, looked up now so the number is right."""
    text = (ROOT / path).read_text().splitlines()
    names = [function] if function else []
    for name in names:
        for i, line in enumerate(text, 1):
            if re.match(rf'\s*def {name}\b', line):
                return f'{path}:{i}'
    for i, line in enumerate(text, 1):
        if re.match(r'class \w+', line):
            return f'{path}:{i}'
    return path


def survey(listen_s=4.0):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from rosidl_runtime_py.utilities import get_message
    rclpy.init()
    me = rclpy.create_node('graph_survey')
    end = time.monotonic() + 2.5
    while time.monotonic() < end:
        rclpy.spin_once(me, timeout_sec=.1)
    nodes = {}
    for name, space in me.get_node_names_and_namespaces():
        if name in ('graph_survey', '_ros2cli_daemon_0') or name.startswith(('_', 'launch_ros', 'transform_listener')):
            continue
        nodes[name] = dict(pub=sorted(t for t, _ in me.get_publisher_names_and_types_by_node(name, space) if t not in HIDDEN),
                           sub=sorted(t for t, _ in me.get_subscriber_names_and_types_by_node(name, space) if t not in HIDDEN))
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
    counts, clock = {}, []
    me.create_subscription(Clock, '/clock', lambda m: clock.append(m.clock.sec + m.clock.nanosec * 1e-9), qos)
    published = {t for n in nodes.values() for t in n['pub']}
    for topic, types in me.get_topic_names_and_types():
        if topic in published:
            counts[topic] = 0

            def count(_, t=topic):
                counts[t] += 1
            me.create_subscription(get_message(types[0]), topic, count, qos, raw=True)
    end = time.monotonic() + listen_s
    while time.monotonic() < end:
        rclpy.spin_once(me, timeout_sec=.05)
    seconds = clock[-1] - clock[0] if len(clock) > 1 else listen_s
    me.destroy_node()
    rclpy.shutdown()
    return nodes, {t: c / seconds for t, c in counts.items()}


def group(name):
    return NODES[name][0] if name in NODES else 'Viewers'


def dot(nodes, rates, clean):
    names = [n for n in nodes if n in NODES] if clean else list(nodes)
    quiet = QUIET if clean else HIDDEN
    lines = ['digraph {', 'rankdir=LR; bgcolor="white"; nodesep=0.35; ranksep=1.1; fontname="DejaVu Sans"; compound=true;',
             'node [shape=box, style="filled,rounded", penwidth=0, fontname="DejaVu Sans", fontsize=15, margin="0.2,0.12"];',
             'edge [fontname="DejaVu Sans", fontsize=11, color="#6b675e", fontcolor="#26241f", arrowsize=0.8];']
    for g, colour in COLOURS.items():
        members = [n for n in names if group(n) == g]
        if members:
            lines.append(f'subgraph "cluster_{g}" {{ label="{g}"; labeljust=l; fontsize=17; color="#c9c4b8";')
            lines += [f'"{n}" [fillcolor="{colour}"];' for n in members]
            lines.append('}')
    edges = {}
    for a in names:
        for b in names:
            shared = [t for t in nodes[a]['pub'] if t in nodes[b]['sub'] and t not in quiet and a != b]
            if clean and b == 'simulation_evaluator':
                shared = [t for t in shared if t == '/evaluation/ground_truth']
            if shared:
                edges[a, b] = shared
    for (a, b), topics in edges.items():
        label = '\\n'.join(t.lstrip('/') + (f'  {rates[t]:.0f} Hz' if rates.get(t, 0) >= 1 else '') for t in topics)
        lines.append(f'"{a}" -> "{b}" [label="{label}"];')
    return '\n'.join(lines + ['}'])


def write(out, nodes, rates):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for name, clean in (('ros_graph', True), ('ros_graph_full', False)):
        source = dot(nodes, rates, clean)
        (out / f'{name}.dot').write_text(source)
        for kind in ('svg', 'pdf', 'png'):
            subprocess.run(['dot', f'-T{kind}', '-Gdpi=130' if kind == 'png' else '-Gdpi=72', '-o', str(out / f'{name}.{kind}')], input=source, text=True, check=True)
    order = list(NODES)
    with (out / 'ros_nodes.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['Node', 'Package', 'What it does', 'Listens to', 'Publishes', 'Rate (Hz)', 'Main function'])
        for n in sorted(nodes, key=lambda n: order.index(n) if n in order else 99):
            _, package, purpose, path, function = NODES.get(n, ('', '', 'Viewer', None, None))
            writer.writerow([n, package, purpose, ', '.join(t.lstrip('/') for t in nodes[n]['sub']), ', '.join(t.lstrip('/') for t in nodes[n]['pub']),
                             ', '.join(f"{t.lstrip('/')} {rates[t]:.0f}" for t in nodes[n]['pub'] if rates.get(t, 0) >= 1),
                             bookmark(path, function) if path else ''])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--wait', type=float, default=0, help='seconds to wait for the simulation to start')
    args = parser.parse_args()
    time.sleep(args.wait)
    found, speeds = survey()
    missing = {'lane_controller_node', 'localization_node', 'ros_gz_bridge'} - set(found)
    if missing:
        raise SystemExit(f'No complete simulation is running; missing {sorted(missing)}. Nothing saved.')
    write(args.output, found, speeds)
    print(f'{len(found)} nodes saved in {args.output}')
