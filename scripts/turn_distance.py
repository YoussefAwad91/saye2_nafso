#!/usr/bin/env python3
"""Calculation, not a simulation run: how close may the box be when the lane change starts, by speed?

Uses the project's own path and steering rule with a perfect position and no wheel slip.
Against saved runs at 0.25 m/s: box gap 10.8 cm here, 11.0 to 11.5 cm measured in Normal;
7.6 cm here, 6.1 cm measured in Harsh, where slip and uneven motors take a little more.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'src/control')]
from control import trajectory as tr          # noqa: E402
from run_data import BOX_HALF, robot_config   # noqa: E402

LANE = yaml.safe_load((ROOT / 'src/gazebo/config/sim_params.yaml').read_text())['lane_controller_node']['ros__parameters']
CFG = robot_config()
PATH = (LANE['lane_width_m'], LANE['obstacle_clearance_shift_m'], LANE['lane_change_approach_length_m'],
        LANE['obstacle_pass_distance_m'], LANE['lane_change_length_m'])


def drive(speed, delay=0., dt=.05):
    """Axle x, y, yaw through one lane change; the turn command arrives `delay` seconds late."""
    x = y = yaw = turn = 0.
    late = [0.] * round(delay / dt)
    out = []
    while x < LANE['lane_change_length_m']:
        want, heading = tr.obstacle_avoidance_reference(x, *PATH)
        ahead = tr.obstacle_avoidance_reference(x + .01, *PATH)[1]
        behind = tr.obstacle_avoidance_reference(x - .01, *PATH)[1]
        gain = tr.lane_change_heading_gain(x, PATH[3], PATH[4], LANE['lane_change_heading_gain'],
                                           LANE['lane_change_settle_heading_gain'])
        target = speed * ((ahead - behind) / .02 + gain * (heading - yaw)
                          + math.atan2(LANE['lateral_gain'] * (want - y), speed))
        turn = tr.rate_limited_angular_speed(target, turn, LANE['max_angular_speed_rps'],
                                             LANE['max_angular_acceleration_rps2'], dt)
        late.append(turn)
        w = late.pop(0)
        out.append((x, y, yaw))
        x, y, yaw = x + speed * math.cos(yaw + w * dt / 2) * dt, y + speed * math.sin(yaw + w * dt / 2) * dt, yaw + w * dt
        if len(out) > 2000:
            break
    return np.array(out)


def edge(x0, x1, y0, y1, n=25):
    a, b = np.linspace(x0, x1, n), np.linspace(y0, y1, n)
    return np.vstack([np.c_[a, a * 0 + y0], np.c_[a, a * 0 + y1], np.c_[b * 0 + x0, b], np.c_[b * 0 + x1, b]])


BODY = edge(-CFG['rear'], CFG['front'], -CFG['half_width'], CFG['half_width'])


def box_gap(path, nose_gap):
    """Smallest distance between the body outline and the box; 0 means contact."""
    centre = CFG['front'] + nose_gap + BOX_HALF
    best = math.inf
    for x, y, yaw in path:
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = x + c * BODY[:, 0] - s * BODY[:, 1] - centre, y + s * BODY[:, 0] + c * BODY[:, 1]
        dx, dy = np.maximum(abs(px) - BOX_HALF, 0), np.maximum(abs(py) - BOX_HALF, 0)
        best = min(best, float(np.hypot(dx, dy).min()))
    return best


def smallest_start(path, keep=0.):
    for gap in np.arange(.1, 1.6, .01):
        if box_gap(path, gap) > keep:
            return round(float(gap), 2)
    return None


if __name__ == '__main__':
    check = dict(normal_start_1p10=box_gap(drive(.25), 1.10), harsh_start_0p65=box_gap(drive(.25, .2), .65))
    rows = []
    for v in (.20, .25, .30, .35, .40, .45, .50):
        rows.append(dict(speed_mps=v, smallest_start_m=smallest_start(drive(v)),
                         smallest_start_delay_0p2s_m=smallest_start(drive(v, .2)),
                         delay_0p2s_keep_2cm_m=smallest_start(drive(v, .2), .02)))
    print(json.dumps(dict(check_box_gap_m=check, rows=rows), indent=1))
