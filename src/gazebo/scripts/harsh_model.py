"""Seeded source-time forcing, not a measured tire/contact model."""
import math
import random


def scenario(seed):
    rng = random.Random(int(seed) + 4507)
    return dict(tof_cap_m=rng.uniform(0.7, 0.8), camera_fps=rng.uniform(10.0, 15.0),
                motor_scales=[rng.uniform(0.94, 1.06), rng.uniform(0.94, 1.06)])


def traction(seed, stamp, side):
    rng = random.Random(int(seed) + int(math.floor(stamp / 2)) * 7919 + side * 104729)
    return rng.uniform(0.85, 0.97) if rng.random() < 0.3 else 1.0


def delay(seed, index):
    return random.Random(int(seed) + index * 15485863).uniform(0.1, 0.3)
