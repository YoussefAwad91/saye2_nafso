"""Errors of the 'sensors' noise option: every sensor except the distance sensor gets its own, on top of Normal.

Everything is drawn from the seed and the time stamp, so the same seed gives the same errors.
The values are not measured on this car. Each one says where it comes from:
  measured   Rudyk et al., Sensors 2020, 20(17), 4841: an MPU-6050 at rest for one hour
  datasheet  the MPU-6050 values printed in Table 1 of the same paper
  assumed    a judgement, with its reason
"""
import math
import random

import cv2
import numpy as np

GYRO_NOISE = .0017          # rad/s per reading. Measured: 0.0095 deg/s/sqrt(Hz), at 100 readings a second
GYRO_DRIFT = .0027 / 60     # rad/s each second. Datasheet: 20 deg/s over 65 C; assumed: 0.5 C warmer each minute
ACCEL_NOISE = .028          # m/s2 per reading. Datasheet: 400 ug/sqrt(Hz)
ACCEL_OFFSET = .49          # m/s2. Datasheet: 50 mg
ACCEL_DRIFT = .0038 / 60    # m/s2 each second. Datasheet: 35 mg over 45 C; assumed: 0.5 C each minute
WHEELS_COMMON = .006        # Assumed: the 85 mm wheel was measured to about 0.5 mm
WHEELS_APART = .005         # Assumed: the size Normal uses, but the side now comes from the seed
PICTURE_NOISE = 6.          # grey levels of 255. Measured on phone cameras: 0.24 to 11.5 (NTIRE 2019, section 2.2)
BLUR_PX = 1.                # Assumed: slightly out of focus, and the car moves
UNEVEN_LIGHT = .2           # Assumed: brightness changes by 20 % from the middle to the edge
GLARE = (40., 100.)         # grey levels. Assumed: a lamp reflected by the floor
GLARE_EVERY_S, GLARE_LASTS_S = 8., 3.
CAMERA_TILT = math.radians(1.)   # Assumed: a hand-fitted printed holder, each of the three angles
CAMERA_FOV = 1.0856              # rad, src/description/config/robot_params.yaml


def motion_errors(seed):
    """What stays the same for a whole run: wheel sizes, accelerometer offset and the two drifts."""
    rng = random.Random(int(seed) + 3001)
    common, apart = rng.gauss(0, WHEELS_COMMON), rng.gauss(0, WHEELS_APART)
    return dict(left_wheel_joint=1 + common + apart, right_wheel_joint=1 + common - apart,
                gyro_drift=rng.gauss(0, GYRO_DRIFT), accel_offset=rng.gauss(0, ACCEL_OFFSET),
                accel_drift=rng.gauss(0, ACCEL_DRIFT))


class PictureErrors:
    """Spoils the picture itself. The lane detector is not touched and is not told."""

    def __init__(self, seed, width, height, blur_px=BLUR_PX):
        self.seed, self.size, self.blur = int(seed), (width, height), blur_px
        rng = random.Random(self.seed + 5003)
        roll, pitch, yaw = self.tilt = [rng.gauss(0, CAMERA_TILT) for _ in range(3)]
        focal = width / 2 / math.tan(CAMERA_FOV / 2)
        lens = np.array([[focal, 0, (width - 1) / 2], [0, focal, (height - 1) / 2], [0, 0, 1]])
        turn = cv2.Rodrigues(np.array([0., 0, roll]))[0] @ cv2.Rodrigues(np.array([pitch, 0., 0]))[0] @ cv2.Rodrigues(np.array([0., yaw, 0]))[0]
        self.view = lens @ turn @ np.linalg.inv(lens)
        side = rng.uniform(0, 2 * math.pi)
        self.x, self.y = np.meshgrid(np.linspace(-1, 1, width, dtype=np.float32), np.linspace(-1, 1, height, dtype=np.float32))
        light = 1 + UNEVEN_LIGHT * (self.x * math.cos(side) + self.y * math.sin(side)) / math.sqrt(2)
        self.light = cv2.merge([light.astype(np.float32)] * 3)
        # One large sheet of noise, read from another place for each picture: quicker than drawing it again.
        self.noise = np.random.default_rng(self.seed + 7001).normal(0, PICTURE_NOISE, (height + 64, width + 64, 3)).astype(np.float32)

    def glare(self, t):
        """(column, row, strength) of the lamp reflection, or None. The columns and rows run from -1 to 1."""
        number, since = divmod(t, GLARE_EVERY_S)
        if since > GLARE_LASTS_S:
            return None
        rng = random.Random(self.seed + 11003 + int(number) * 7919)
        return rng.uniform(-.6, .6), 2 * since / GLARE_LASTS_S - 1, rng.uniform(*GLARE)

    def __call__(self, picture, t):
        width, height = self.size
        out = cv2.warpPerspective(picture, self.view, self.size, borderMode=cv2.BORDER_REPLICATE)
        out = cv2.GaussianBlur(out, (0, 0), self.blur) if self.blur > 0 else out
        out = cv2.multiply(out, self.light, dtype=cv2.CV_32F)
        lamp = self.glare(t)
        if lamp:
            patch = lamp[2] * np.exp(-((self.x - lamp[0]) / .2) ** 2 - ((self.y - lamp[1]) / .25) ** 2)
            out += patch[:, :, None]
        rng = random.Random(self.seed + int(round(t * 1000)) * 31)
        row, column = rng.randrange(64), rng.randrange(64)
        out += self.noise[row:row + height, column:column + width]
        return cv2.convertScaleAbs(np.maximum(out, 0, out=out))
