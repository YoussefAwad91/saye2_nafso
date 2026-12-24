#!/usr/bin/env python3
"""The car's own programs on the simulated car, through the fake ESP32: full drives and stop tests.

Usage: car_runs.py OUTPUT_FOLDER [--tasks 1 2] [--modes filter wheels no_distance] [--seeds 21 22 23]
                                 [--floor corridor] [--stops]
no_distance is wheels only without the distance sensor (Task 1). The corridor floor adds pi/car.yaml, as on the car.
One simulation at a time. Finished runs are kept, so the same line carries on where it stopped.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import evaluate_simulation as evaluate
from run_control import close_run, other_simulators
from run_data import ROOT

WHEELS_ONLY = ROOT / 'src/bringup/config/wheels_only.yaml'
REAL_FLOOR = ROOT / 'pi/car.yaml'
STOPS = ['lane program killed', 'link program killed', 'cable unplugged', 'distance sensor fails']


def launch(wheels_only, **values):
    """The car's launch file in place of the simulation's."""
    return ['ros2', 'launch', 'bringup', 'car.launch.py', 'fake_esp:=true', f"port:=/tmp/fake_esp_{os.environ['ROS_DOMAIN_ID']}",
            f'wheels_only:={wheels_only}'] + [f'{k}:={v}' for k, v in values.items()]


def drive(mode, words):
    """One recorded run by the usual evaluator, which only knows the simulation's own launch file."""
    start = subprocess.Popen

    def popen(command, *args, **kwargs):
        if command[:4] == ['ros2', 'launch', 'gazebo', 'sim.launch.py']:
            command = launch(str(mode != 'filter').lower(), distance=str(mode != 'no_distance').lower()) + [w for w in command[4:] if not w.startswith('camera:=')]
        return start(command, *args, **kwargs)

    subprocess.Popen = popen
    sys.argv = ['evaluate_simulation.py'] + words
    evaluate.main()


def stop_test(kind, folder):
    """Drive Task 1, break one thing at 1.5 m, repair it 3 s later, and watch 4 s more."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    from rclpy.parameter_client import AsyncParameterClient
    rclpy.init()
    node = rclpy.create_node('stop_test')
    fake = AsyncParameterClient(node, 'fake_esp')
    path = []       # time, x, speed
    node.create_subscription(Odometry, 'evaluation/ground_truth', lambda m: path.append((
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.twist.twist.linear.x)), 50)

    def until(test, limit=60):
        end = time.monotonic() + limit
        while not test():
            rclpy.spin_once(node, timeout_sec=.05)
            if time.monotonic() > end:
                raise RuntimeError(f'{kind}: waited too long, x = {path[-1][1] if path else None}')

    def setting(name, value):
        fake.set_parameters([Parameter(name, value=value)])

    def kill(program):
        subprocess.run(['pkill', '-KILL', '-f', f'ros2_carlink/.*{program}'], check=True)

    breaks = {'lane program killed': lambda: kill('lane_controller_node'), 'link program killed': lambda: kill('esp_link_node'),
              'cable unplugged': lambda: setting('unplugged', True), 'distance sensor fails': lambda: setting('range_works', False)}
    repairs = {'cable unplugged': lambda: setting('unplugged', False), 'distance sensor fails': lambda: setting('range_works', True)}
    log = (folder / f"stop-{kind.replace(' ', '-')}.log").open('w')
    process = subprocess.Popen(launch('true', task=1), stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        until(lambda: path and path[-1][1] > 1.5 and fake.services_are_ready())
        broken = path[-1]
        breaks[kind]()
        until(lambda: path[-1][0] > broken[0] + 3 or process.poll() is not None)
        at_rest = next((p for p in path if p[0] >= broken[0] and abs(p[2]) < .01), None)
        rest_x = path[-1][1]
        if kind in repairs:
            repairs[kind]()
            until(lambda: path[-1][0] > broken[0] + 8)
        result = dict(test=kind, stopped=at_rest is not None,
                      seconds_to_stop=round(at_rest[0] - broken[0], 2) if at_rest else None,
                      metres_to_stop=round(at_rest[1] - broken[1], 3) if at_rest else None,
                      metres_after_repair=round(path[-1][1] - rest_x, 3) if kind in repairs else None)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                pass
        node.destroy_node()
        rclpy.try_shutdown()
    (folder / f"stop-{kind.replace(' ', '-')}.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result))


def reserve():
    """Wait until no simulation is open or starting, then keep the place with a process that looks like one.

    run_many.py waits when it sees "gz sim". Gazebo itself shows up only seconds after a run begins,
    and in that time two waiting programs could both start.
    """
    said = False
    while True:
        if not other_simulators():
            place = subprocess.Popen(['gz', '-c', 'sleep 900; :', 'sim'], executable='/bin/bash', start_new_session=True)
            time.sleep(1)
            starting = subprocess.run(['pgrep', '-f', 'evaluate_simulation.py'], capture_output=True).stdout
            if not starting and set(other_simulators()) == {place.pid}:
                return place
            release(place)
        if not said:
            said = True
            print('Another simulation is open; waiting for it to finish', flush=True)
        time.sleep(.5)


def release(place):
    os.killpg(place.pid, signal.SIGKILL)
    place.wait()


def alone(command, log):
    """Run one simulation when no other one is open, and close whatever it leaves behind."""
    place = reserve()
    partition = f'car_{os.getpid()}_{int(time.time())}'
    try:
        with log.open('w') as out:
            subprocess.run([sys.executable, __file__] + command, stdout=out, stderr=subprocess.STDOUT,
                           env=dict(os.environ, GZ_PARTITION=partition), timeout=400)
    finally:
        close_run(partition)
        release(place)


def main():
    os.environ.setdefault('ROS_DOMAIN_ID', '92')
    if sys.argv[1] == '--one':
        return drive(sys.argv[2], sys.argv[3:])
    if sys.argv[1] == '--stop':
        return stop_test(sys.argv[2], Path(sys.argv[3]))
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('output', type=Path)
    parser.add_argument('--tasks', type=int, nargs='+', default=[1, 2])
    parser.add_argument('--modes', nargs='+', choices=['filter', 'wheels', 'no_distance'], default=['filter', 'wheels'])
    parser.add_argument('--seeds', type=int, nargs='+', default=[21, 22, 23])
    parser.add_argument('--floor', choices=['plain', 'corridor'], default='plain')
    parser.add_argument('--stops', action='store_true', help='the stop tests instead of full drives')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.stops:
        for kind in STOPS:
            alone(['--stop', kind, str(args.output)], args.output / 'stop.log')
            print((args.output / 'stop.log').read_text().strip().splitlines()[-1], flush=True)
        return
    import run_plots
    for seed, task, mode in [(s, t, m) for s in args.seeds for t in args.tasks for m in args.modes]:
        folder = args.output / f"{mode}_task{task}_{seed}{'_corridor' if args.floor == 'corridor' else ''}"
        samples = folder / f'task{task}-true-{seed}-samples.jsonl'
        if not samples.with_name(samples.name.replace('samples.jsonl', 'summary.json')).exists():
            folder.mkdir(exist_ok=True)
            extra = folder / 'extra.yaml'
            extra.write_text((WHEELS_ONLY.read_text() if mode != 'filter' else '') + (REAL_FLOOR.read_text() if args.floor == 'corridor' else ''))
            alone(['--one', mode, '--task', str(task), '--noisy', 'true', '--seed', str(seed), '--output', str(folder),
                   '--floor', args.floor] + (['--extra-params', str(extra)] if extra.read_text() else []), folder / 'batch.log')
        try:
            result = run_plots.analyse(samples)[2]
        except (IndexError, ValueError):
            print(f'{folder.name}: did not drive, see the logs in its folder', flush=True)
            continue
        (folder / 'result.json').write_text(json.dumps(result, indent=1, default=str))
        print(f'{folder.name}: {run_plots.headline(result)}', flush=True)


if __name__ == '__main__':
    main()
