"""Work out how far the camera is tilted from one look at the lane, and draw what the detector sees.

The holder moves whenever the body comes off, so this is done again each time. Two tapes a known
distance apart, seen from a known height, leave only the tilt open.
"""
import math

import cv2
import numpy as np

from perception.lane_detector_node import _find_tape, _straight_line

SEES_TO_M = 1.1      # floor further than this from the camera is ignored. Nearer than .8 loses the second tape when the car is crooked
TILTS = np.radians(np.arange(2., 50., .25))


def _tape_pairs(grey, black_threshold, max_relative_brightness):
    """Every two dark pieces in the same row, as (row, left, right)."""
    found = []
    for row, dark in enumerate(_find_tape(grey, black_threshold, max_relative_brightness)):
        pixels = np.flatnonzero(dark)
        runs = np.split(pixels, np.flatnonzero(np.diff(pixels) > 1) + 1) if pixels.size else []
        middles = [r.mean() for r in runs if 3 <= r.size <= 80 and r[0] > 1 and r[-1] < grey.shape[1] - 2]
        found += [(row, a, b) for i, a in enumerate(middles) for b in middles[i + 1:] if b - a > 80]
    return np.array(found, np.float64).reshape(-1, 3)


def _floor_ahead(row, tilt, height, focal, middle):
    """Metres from the camera, along the floor, to what is seen in this row."""
    angle = tilt + math.atan((row - middle) / focal)
    return height / math.tan(angle) if angle > .01 else math.inf


def measure_camera(images, hfov, height, camera_x, lane_width, black_threshold, max_relative_brightness):
    """Return tilt (rad), the height it implies (m), and the two settings that follow from the tilt.

    The car stands in a lane with both tapes in view. Raises ValueError in plain words when it can't tell.
    """
    results = []
    for image in images:
        grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        middle, focal = (grey.shape[0] - 1) / 2, grey.shape[1] / (2 * math.tan(hfov / 2))
        pairs = _tape_pairs(grey, black_threshold, max_relative_brightness)
        if len(pairs) < 20:
            continue
        row, apart = pairs[:, 0], pairs[:, 2] - pairs[:, 1]
        best, fitting = 0, None
        for tilt in TILTS:       # the tilt with which most pairs look one lane apart
            expected = lane_width * math.cos(tilt) / height * (row - middle + focal * math.tan(tilt))
            fits = np.abs(apart - expected) < .06 * np.maximum(expected, 1)
            count = len(np.unique(row[fits]))
            if count > best:
                best, fitting = count, fits
        if best < 20:
            continue
        rows, left, right = pairs[fitting].T
        lines = _straight_line(rows, left), _straight_line(rows, right)
        if lines[0] is None or lines[1] is None or lines[1][0] - lines[0][0] <= .1:
            continue
        spread = lines[1][0] - lines[0][0]
        horizon = -(lines[1][1] - lines[0][1]) / spread
        tilt = math.atan((middle - horizon) / focal)
        results.append((tilt, lane_width * math.cos(tilt) / spread, rows))
    if len(results) < max(1, len(images) / 2):
        raise ValueError('Both tapes are not clear enough. Put the car in the middle of the lane and look at the picture')
    tilt, seen_height = (float(np.median([r[i] for r in results])) for i in (0, 1))
    if np.ptp([r[0] for r in results]) > math.radians(3):
        raise ValueError('The pictures do not agree with each other. Keep the car still and try again')
    if abs(seen_height / height - 1) > .15:
        raise ValueError(f'The tapes look like a camera {100 * seen_height:.0f} cm high, not {100 * height:.0f} cm. '
                         'Measure the lens height, and check that the tapes are 40 cm apart')
    size = images[0].shape[0]
    top = next((r for r in range(size) if _floor_ahead(r, tilt, height, focal, middle) <= SEES_TO_M), size)
    if top > .75 * size:
        raise ValueError(f'The camera looks too far up ({math.degrees(tilt):.0f} degrees down). Tilt it down to 20 to 30')
    rows = np.unique(np.concatenate([r[2] for r in results]))
    rows = rows[rows >= top]
    if len(rows) < 20:
        raise ValueError('The tapes are only visible far away. Tilt the camera down to 20 to 30 degrees')
    near = float(np.median(rows[-(len(rows) // 3):]))       # the detector reads the offset in the nearest third
    return dict(tilt=tilt, height=seen_height, roi_top=top / size,
                lookahead=camera_x + _floor_ahead(near, tilt, height, focal, middle))


def _on_picture(forward, left, camera, size):
    """Pixel of a point on the floor, in metres from the camera."""
    hfov, pitch, height = camera
    focal = size[0] / (2 * math.tan(hfov / 2))
    depth = forward * math.cos(pitch) + height * math.sin(pitch)
    down = height * math.cos(pitch) - forward * math.sin(pitch)
    return int(size[0] / 2 - focal * left / depth), int(size[1] / 2 + focal * down / depth)


def draw(picture, lane, use):
    """Red = seen as tape, green = the lane it found, blue = where the picture is ignored above."""
    height, width = picture.shape[:2]
    top = int(height * use['roi_top_fraction'])
    grey = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY)[top:]
    picture[top:][_find_tape(grey, use['black_threshold'], use['max_relative_brightness'])] = (0, 0, 255)
    cv2.line(picture, (0, top), (width, top), (255, 120, 0), 1)
    if lane and lane.lane_detected:
        camera = [use[k] for k in ('camera_hfov_rad', 'camera_pitch_rad', 'camera_height_m')]
        for side in (-.5, 0, .5):
            points = [_on_picture(x, lane.lateral_offset + side * use['lane_width_m'] + (x - .35) * math.tan(lane.heading_error),
                                  camera, (width, height)) for x in np.linspace(.2, 1.5, 14)]
            cv2.polylines(picture, [np.array(points)], False, (0, 255, 0), 2 if side else 1)
    return picture
