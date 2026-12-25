"""The link's decisions, and the fake ESP32's rules against Hamza's own control.h."""
import math
from pathlib import Path
import random
import subprocess

import pytest

from hardware.esp_link_node import distance, WheelPower
from hardware.fake_esp import Drive, Holder, Wheel

ROOT = Path(__file__).resolve().parents[3]
HARNESS = r'''
#include "control.h"
#include <cstdio>
#include <cstdlib>
int main() {
  rover::Drive d; rover::Wheel w; rover::Holder h; char line[300];
  while (fgets(line, sizeof line, stdin)) {
    line[strcspn(line, "\n")] = 0;
    char *text; unsigned now = strtoul(line, &text, 10); ++text;
    if (*text == 'W') {
      int target; long long count; sscanf(text, "W %d %lld", &target, &count);
      bool ok = w.tick(target, count, now); printf("%d %d\n", ok, int(w.applied));
    } else if (*text == 'H') {
      int goal; long long count; sscanf(text, "H %d %lld", &goal, &count);
      printf("%d\n", h.percent(goal, count, d.gains[0]));
    } else {
      int src = *text - '0'; bool ok = d.command(src, text + 2, now);
      printf("%d %d %u %u %u %d %d %d %d %s\n", ok, d.owner, d.epoch, d.client, d.seq, int(d.target[0]), int(d.target[1]), d.bySpeed, d.gains[1].place, d.fault ? d.fault : "");
    }
  }
}'''


def reading(mm=None, status=0, age=50):
    return dict(mm=mm, range_status=status, ms=1000, range_ms=(1000 - age) % 2**32)


def test_empty_road_is_not_a_failed_sensor():
    assert distance(reading(640), [2, 4], .04) == .64
    assert distance(reading(10), [2, 4], .04) == .04           # nearer than it can measure: still a box
    for status in (2, 4):
        assert distance(reading(None, status), [2, 4], .04) == math.inf
    for status in (-1, 0, 1, 5, 7, 255):
        assert math.isnan(distance(reading(None, status), [2, 4], .04))
    assert math.isnan(distance(reading(None, 2, age=400), [2, 4], .04))      # the sensor stopped answering


def wheel():
    return WheelPower(58, 42, 4.5, 4, 4, 100)


def test_each_wheel_gets_its_power_from_its_own_speed_and_place():
    assert wheel().percent(0., 5., 3., .05) == 0
    assert wheel().percent(5.9, 0., 0., .05) == -wheel().percent(-5.9, 0., 0., .05) > 60     # enough to break loose at once
    late, early = wheel(), wheel()
    for step in range(1, 11):
        stuck, moving = late.percent(5.9, 0., 0., .05), early.percent(5.9, 5.9, 5.9 * .05 * step, .05)
    assert stuck > 90 and 40 <= moving <= 44      # one stays behind: the other keeps its own power
    assert early.percent(5.9, 30., 9., .05) == 0    # far too fast: roll, never push backwards
    for _ in range(200):
        late.percent(5.9, 0., 0., .05)
    assert late.place <= WheelPower.MOST_BEHIND + 1e-9        # held for 10 s: it does not race after that


@pytest.fixture(scope='module')
def firmware(tmp_path_factory):
    """Hamza's rules, compiled. Takes lines, returns what the firmware did with each."""
    folder = tmp_path_factory.mktemp('firmware')
    (folder / 'control.h').write_text((ROOT / 'firmware/rover/control.h').read_text())
    (folder / 'main.cpp').write_text(HARNESS)
    subprocess.run(['g++', '-std=c++17', 'main.cpp', '-o', 'rules'], cwd=folder, check=True)
    def run(lines):
        return subprocess.run([folder / 'rules'], input='\n'.join(lines) + '\n', capture_output=True, text=True, check=True).stdout.splitlines()

    return run


def test_our_link_is_hamzas():
    """ROS needs its own copy. Take a new version of his over whole."""
    ours, his = ROOT / 'src/hardware/hardware/pi_link.py', ROOT / 'firmware/tools/pi_link.py'
    assert ours.read_text() == his.read_text()


def test_fake_commands_match_the_firmware(firmware):
    rng, drive, now, lines, ours = random.Random(1), Drive(), 1000, [], []
    for _ in range(20000):
        now += rng.choice([1, 20, 50, 50, 50, 420])
        epoch = drive.epoch if rng.random() < .93 else rng.randrange(5)
        stamp = max(0, now - rng.choice([0, 10, 100, 340, 350, 351, 900] if rng.random() < .3 else [0, 50]))
        client = drive.client or 7
        text = rng.choice([f'ARM {epoch} {stamp} 7', f'RESET {epoch} {stamp}', 'GET', 'STOP', 'JUMP', '', f'ARM {epoch} {stamp} 0',
                           f'DRIVE {epoch} {stamp} {client} {drive.seq + 1} 101 0',
                           f'DRIVE {epoch} {stamp} {client} {drive.seq} 5 5', f'DRIVE {epoch} {stamp}x', f'DRIVE {epoch} {stamp} {client} 1 5',
                           f'DRIVE {epoch} 99999999999 {client} 1 5 5', f'RESET {epoch} {stamp} 1', f'DRIVE {epoch} {stamp} 9 99 1 1',
                           f'DRIVE {epoch}  {stamp} 9 99 1 1', f'GAINS {epoch} {stamp} 1 420 70 {rng.randrange(1100)} 200', f'GAINS {epoch} {stamp} 2 1 1 1 1',
                           f'SPEED {epoch} {stamp} {client} {drive.seq + 1} -2000 2000', f'SPEED {epoch} {stamp} {client} {drive.seq + 1} 2001 0'] if rng.random() < .25 else
                          [f'DRIVE {epoch} {stamp} {client} {drive.seq + 1} {rng.randint(-100, 100)} {rng.randint(-100, 100)}'] if drive.owner
                          else [f'RESET {epoch} {stamp}'] if drive.fault else [f'ARM {epoch} {stamp} {rng.choice([7, 8])}'])
        src = 2 if rng.random() < .95 else 1
        ok = drive.command(src, text, now)
        lines.append(f'{now} {src} {text}')
        ours.append(f'{int(ok)} {drive.owner} {drive.epoch} {drive.client} {drive.seq} {drive.target[0]} {drive.target[1]} {int(drive.by_speed)} {round(10 * drive.gains[1][2])} {drive.fault}')
    assert firmware(lines) == ours
    assert sum(line.startswith('1 2') for line in ours) > 5000      # it did drive most of the time


def test_fake_wheel_matches_the_firmware(firmware):
    rng, wheel, now, count, lines, ours = random.Random(2), Wheel(), 5000, 0, [], []
    for _ in range(300):
        target, moves = rng.choice([0, 5, 20, 40, 100, -5, -60]), rng.random() < .7
        for _ in range(rng.choice([5, 80, 250])):
            now += 5
            count += rng.randint(0, 3) * (1 if wheel.applied > 0 else -1) if moves and wheel.applied else 0
            ok = wheel.tick(target, count, now)
            lines.append(f'{now} W {target} {count}')
            ours.append(f'{int(ok)} {wheel.applied}')
    assert firmware(lines) == ours


def test_fake_speed_holder_matches_the_firmware(firmware):
    rng, holder, count, lines, ours = random.Random(3), Holder(), 0, [], []
    for _ in range(200):
        goal = rng.choice([0, 400, 400, -300, 150, 2000])
        for _ in range(rng.choice([3, 60, 200])):
            count += rng.randint(-1, 4) * ((goal > 0) - (goal < 0))
            lines.append(f'0 H {goal} {count}')
            ours.append(holder.percent(goal, count, (42., 7., 25., 20.)))
    theirs = [int(line) for line in firmware(lines)]
    assert max(abs(a - b) for a, b in zip(theirs, ours)) <= 1      # C++ uses short numbers: the last percent may differ
    assert len(set(theirs)) > 60
