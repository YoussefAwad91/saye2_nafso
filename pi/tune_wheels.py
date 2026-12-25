#!/usr/bin/env python3
"""The car measures its own wheels. Stop start_car.sh first: only one program can use the ESP32's cable.

    python3 pi/tune_wheels.py air         you hold the car, wheels free (about 2 minutes)
    python3 pi/tune_wheels.py floor       on the floor, 1.2 m free in front of it (half a minute)

Ctrl+C stops the wheels at any time. The results go to pi/measured/wheels.yaml, which start_car.sh
reads at its next start. Delete that file to go back to the values in params.yaml.
"""
import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
from statistics import mean, pstdev
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/hardware'))
from hardware.pi_link import RoverError, RoverLink      # noqa: E402

RESULT = ROOT / 'pi/measured/wheels.yaml'
SIDES = 'LEFT', 'RIGHT'
RADIUS_CM = 4.0
TOP = 1067 * 2 * math.pi / 60       # rad/s at 100 % with nothing to turn: the seller's figure
STEP, PULSE_S = 3, .3               # % and s. The ESP32 calls a wheel stuck after .4 s
MOVED = .1                          # rad: more than the play in the gears
FAR_CM, NEAR_MM, LONG_S = 80, 300, 5.
# Percent for each rad/s too slow, rad behind, and rad behind per second. From soft to stiff.
GAINS = [5, 20, 15], [7, 25, 20], [10, 25, 20], [14, 25, 20], [14, 50, 50], [20, 50, 50]


def slope(points):
    """How fast y grows with x, for (x, y) points: the best straight line."""
    x0, y0 = mean(p[0] for p in points), mean(p[1] for p in points)
    return sum((x - x0) * (y - y0) for x, y in points) / sum((x - x0) ** 2 for x, _ in points)


def settings(path):
    if not path.exists():
        return {}
    return (yaml.safe_load(path.read_text(encoding='utf-8')) or {}).get('esp_link_node', {}).get('ros__parameters', {})


class Car:
    """Everything here is [left, right] as on the car, in rad, + is forward."""

    def __init__(self, link, cfg, on_floor):
        self.link, self.on_floor = link, on_floor
        self.new = link.holds_speed()
        # Only the first program on the ESP32 counts backwards.
        self.rad = 2 * math.pi / (abs(cfg['counts_per_turn']) if self.new else cfg['counts_per_turn'])
        self.swap = cfg['swap_sides']
        self.raw, self.origin, self.repeats = [], None, 0
        self.zero, self.seen = link.latest()['wheel_ms'], None
        self.base = [0., 0.]
        self.base = self.places(link.latest())      # both wheels start at 0

    def sides(self, pair):
        return list(pair)[::-1] if self.swap else list(pair)

    def places(self, data):
        return [c * self.rad - b for c, b in zip(self.sides(data['counts']), self.base)]

    def enable(self):
        """Also clears an old fault. Waits until the ESP32 has let go of the last run."""
        self.link._wait(lambda d: not d['owner'], 1)
        self.link.enable()

    def release(self):
        self.link.stop()
        self.link._wait(lambda d: not d['owner'], 1)

    def run(self, name, goal, seconds, speed=False):
        """Send goal ([%, %], or [rad/s, rad/s] with speed) for some seconds.

        Returns (new readings, why it ended early); a reading is (s, [left, right] place, [left, right] power now).
        """
        rows, why = [], ''
        self.origin = self.origin or self.places(self.link.latest())
        began, sent = time.monotonic(), -1.
        while not why and time.monotonic() - began < min(seconds, LONG_S):
            try:
                if time.monotonic() - sent >= .05:
                    sent = time.monotonic()
                    if speed:
                        self.link.speed(*self.sides(g / self.rad for g in goal))
                    else:
                        self.link.drive(*self.sides(goal))
                data = self.link.latest()
            except RoverError as error:
                why = str(error)
                break
            if data is not self.seen:
                self.seen = data
                rows.append(((data['wheel_ms'] - self.zero) % 2**32 / 1000, self.places(data), self.sides(data['pwm'])))
                self.raw.append([name, *(round(g, 2) for g in goal), rows[-1][0], *(round(p, 3) for p in rows[-1][1]), *rows[-1][2], data['mm'], data['fault']])
                if self.on_floor and any(goal):
                    gone = max(abs(a - b) for a, b in zip(rows[-1][1], self.origin)) * RADIUS_CM
                    if gone > FAR_CM:
                        why = f'the car went {gone:.0f} cm'
                    elif max(goal) > 0 and data['mm'] is not None and data['mm'] < NEAR_MM:
                        why = f"something is {data['mm'] / 10:.0f} cm in front"
            time.sleep(.005)
        if why == 'Invalid command' and self.repeats < 5:      # one damaged letter on the cable stops the first program
            self.repeats += 1
            self.enable()
            self.still()
            return self.run(name, goal, seconds, speed)
        return rows, why

    def still(self):
        """Power off until both wheels stand. Returns the rows of rolling on."""
        rows = []
        for _ in range(40):
            more, why = self.run('off', [0, 0], .35)      # the ESP32 wants .3 s without power before it reverses
            if why:
                raise SystemExit(f'STOPPED: {why}')
            rows += more
            if max(abs(a - b) for a, b in zip(more[0][1], more[-1][1])) < .02:
                return rows
        raise SystemExit('STOPPED: the wheels do not come to rest')

    def start_power(self, way):
        """[left, right]: the smallest percent that gets each wheel moving, from short pushes that grow."""
        found, self.origin = [None, None], None
        for power in range(15, 101, STEP):
            goal = [0 if f else way * power for f in found]     # a wheel that has started rests
            before = self.places(self.link.latest())
            _, why = self.run('start', goal, PULSE_S)
            stuck = why.endswith('not turning')
            if why and not stuck:
                raise SystemExit(f'STOPPED: {why}')
            if stuck:
                self.enable()
            after = self.still()[-1][1]
            for i in (0, 1):
                if goal[i] and way * (after[i] - before[i]) > MOVED:
                    found[i] = power
            if all(found):
                return found
        raise SystemExit(f"STOPPED: the {SIDES[found.index(None)]} wheel does not turn {'forward' if way > 0 else 'back'}, even at 100 %. Look at its wires")

    def speeds(self, rows, i):
        """(s, rad/s, least and most power around it) between each two readings of one wheel."""
        return [((a[0] + b[0]) / 2, (b[1][i] - a[1][i]) / (b[0] - a[0]), min(abs(a[2][i]), abs(b[2][i])), max(abs(a[2][i]), abs(b[2][i])))
                for a, b in zip(rows, rows[1:]) if b[0] > a[0]]

    def friction(self, rows, way):
        """[left, right]: percent of the power lost to friction, from how fast a wheel speeds up at 100 % and slows down without power."""
        lost = []
        for i in (0, 1):
            steps = [(t, way * v, least, most) for t, v, least, most in self.speeds(rows, i)]
            push = [s for s in steps if s[2] >= 95 and s[0] < rows[0][0] + .8]
            roll = [s for s in steps if s[3] == 0 and s[1] > 4]      # slower than this, friction is higher
            if len(push) < 2 or len(roll) < 2:
                raise SystemExit(f'STOPPED: too few readings of the {SIDES[i]} wheel. Try again')
            up, down = slope([s[:2] for s in push]), -slope([s[:2] for s in roll])
            # A turning motor pushes less, in proportion to its speed. Without that the share comes out too high.
            lost.append(100 * down / (up + down) * (1 - mean(s[1] for s in push) / TOP))
        return lost


def air(car, now, before):
    table = [('Percent that starts it, forward', '%', car.start_power(1)), ('Percent that starts it, back', '%', car.start_power(-1))]
    friction = []
    for way, word in ((1, 'forward'), (-1, 'back')):
        every = []
        for power in (100, 80, 60):       # from fast to slow, so that 60 % finds the wheels turning
            rows, why = car.run(f'steady {power}', [way * power] * 2, 3.)
            if why:
                raise SystemExit(f'STOPPED: {why}')
            every += rows
            end = [r for r in rows if r[0] > rows[-1][0] - .5]
            table.append((f'Speed at {power} %, {word}', 'turns/s', [way * slope([(r[0], r[1][i]) for r in end]) / 2 / math.pi for i in (0, 1)]))
        rolled = car.still()
        rolls = [next((t for t, v, *_ in car.speeds(rolled, i) if abs(v) < .5), rolled[-1][0]) - rows[-1][0] for i in (0, 1)]
        table.append((f'Rolls on after 60 %, {word}', 's', rolls))
        friction.append(car.friction(every + rolled, way))
    in_air = [mean(f) for f in zip(*friction)]
    table.append(('Lost to friction in the air', '%', in_air))
    if not car.new:
        print('The first program is on the ESP32: it has no gains to tune.')
        return table

    def score(gains):
        """For each wheel: cm/s of ripple plus mm of lag, at 15 and 25 cm/s. Small is good."""
        car.release()
        for i, wheel in enumerate(car.sides((0, 1))):
            for _ in range(2):      # twice, because the ESP32 silently drops a damaged line
                car.link.gains(wheel, in_air[i], *gains[i])
                time.sleep(.1)
        car.enable()
        marks = [0., 0.]
        for cm_s in (15, 25):
            goal = cm_s / RADIUS_CM
            rows, why = car.run(f'hold {gains[0]} {gains[1]}', [goal] * 2, 2., speed=True)
            if why:
                car.enable()
                marks = [math.inf] * 2
                continue
            car.still()
            rows = [(t - rows[0][0], place, power) for t, place, power in rows]
            for i in (0, 1):
                ripple = pstdev(v for t, v, *_ in car.speeds(rows, i) if t > .6) * RADIUS_CM
                behind = [(t, goal * t - place[i]) for t, place, _ in rows]
                caught_up = mean(b for t, b in behind if t > 1.4)
                lag = math.sqrt(mean((b - caught_up) ** 2 for t, b in behind if t > .2)) * RADIUS_CM * 10
                marks[i] += (ripple + lag) / 2
        return marks

    old = [now['hold_left'][1:], now['hold_right'][1:]]
    marks = [score([list(g)] * 2) for g in GAINS]
    old_marks = score(old)
    best = []
    for i in (0, 1):
        least = min(m[i] for m in marks)
        # The floor's friction comes in patches, which only a stiff wheel ignores. So of the good ones, take the stiffest.
        best.append(max((k for k, m in enumerate(marks) if m[i] <= 1.25 * least + .1), default=GAINS.index([7, 25, 20])))
        now[('hold_left', 'hold_right')[i]][1:] = map(float, GAINS[best[i]])
    print('\nRipple and lag, small is good:' + ''.join(f'\n  {str(g):14s} left {m[0]:5.2f}   right {m[1]:5.2f}' for g, m in zip(GAINS, marks)))
    print(f'  before         left {old_marks[0]:5.2f}   right {old_marks[1]:5.2f}')
    if 'friction_power' not in before:
        print('Friction is kept as it was: in the air it is much lower than on the floor. Run the floor part for it.')
    return table


def floor(car, now, before):
    starts = [car.start_power(1), car.start_power(-1)]
    table = [('Percent that starts it, forward', '%', starts[0]), ('Percent that starts it, back', '%', starts[1])]
    friction = []
    for way, word in ((1, 'forward'), (-1, 'back')):
        car.origin = None
        rows, why = car.run('push', [way * 100] * 2, .5)
        if why and not why.startswith('the car went'):
            raise SystemExit(f'STOPPED: {why}')
        rows += car.still()
        lost = car.friction(rows, way)
        friction.append(lost)
        table += [(f'Lost to friction, {word}', '%', lost), (f'One push of half a second, {word}', 'cm', [abs(b - a) * RADIUS_CM for a, b in zip(rows[0][1], rows[-1][1])])]
    now['start_power'] = [float(max(s)) for s in zip(*starts)]
    now['friction_power'] = [round(min(90., max(5., mean(f))), 1) for f in zip(*friction)]
    for key, value in zip(('hold_left', 'hold_right'), now['friction_power']):
        now[key][0] = value
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('part', choices=['air', 'floor'])
    parser.add_argument('port', nargs='?', default='/dev/ttyAMA4')
    parser.add_argument('--yes', action='store_true', help='do not wait for Enter')
    parser.add_argument('--result', type=Path, default=RESULT, help='another file for the results')
    args = parser.parse_args()
    if args.port.startswith('/dev/') and subprocess.run(['pgrep', '-f', 'lib/hardware/esp_link_node'], capture_output=True).returncode == 0:
        raise SystemExit('The car programs are running. Stop them first with Ctrl+C in their window.')

    before = settings(args.result)
    cfg = {**settings(ROOT / 'src/bringup/config/params.yaml'), **settings(ROOT / 'pi/car.yaml'), **before}
    keys = 'hold_left', 'hold_right', 'start_power', 'friction_power'
    old, now = ({k: [float(v) for v in cfg[k]] for k in keys} for _ in range(2))

    if args.part == 'air':
        print('Hold the car up, wheels free, fingers and cables away from them.\nBoth wheels turn forward and back: first short pushes, then full speed, then slowly.')
    else:
        print('Put the car on the floor with 1.2 m free in front and half a metre behind.\nIt jerks forward and back in small pushes, then shoots about 70 cm forward and comes back.')
    try:
        if not args.yes:
            input('Press Enter to start. Ctrl+C stops the wheels. ')
        with RoverLink(args.port) as link:      # leaving this block stops the wheels, whatever happened
            car = Car(link, cfg, args.part == 'floor')
            car.enable()
            try:
                car.still()
                table = (air if args.part == 'air' else floor)(car, now, before)
            finally:
                folder = Path('~/car_tests').expanduser()
                folder.mkdir(exist_ok=True)
                with open(folder / f'{datetime.now():%m%d_%H%M%S}_tune_{args.part}.csv', 'w', newline='') as file:
                    writer = csv.writer(file)
                    writer.writerow('run goal_left goal_right t left_rad right_rad power_left power_right front_mm fault'.split())
                    writer.writerows(car.raw)
    except KeyboardInterrupt:
        raise SystemExit('\nSTOPPED by you. Nothing was changed')
    except (RoverError, OSError) as error:
        raise SystemExit(f'STOPPED: {error}. Nothing was changed')

    print(f"\n{'Measured':36s}{'LEFT':>8s}{'RIGHT':>8s}")
    for name, unit, (left, right) in table:
        print(f'{name:36s}{left:8.1f}{right:8.1f}  {unit}')
    changed = {k: now[k] for k in keys if now[k] != old[k] or k in before}
    print(f"\n{'Setting':16s}{'before':>26s}{'now':>26s}")
    for key in keys:
        print(f'{key:16s}{str(old[key]):>26s}{str(now[key]):>26s}')
    if not changed:
        print('\nNothing to change')
        return
    args.result.parent.mkdir(exist_ok=True)
    args.result.write_text('# Written by pi/tune_wheels.py. start_car.sh loads it after pi/car.yaml.\n'
                           + yaml.safe_dump({'esp_link_node': {'ros__parameters': changed}}, default_flow_style=None), encoding='utf-8')
    print(f'\nSaved in {args.result}. Start the car again to use it')


if __name__ == '__main__':
    main()
