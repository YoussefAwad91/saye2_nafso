#!/usr/bin/env python3
"""Make the corridor floor, walls and lamps that sim.launch.py puts around the tape.

Run it again after changing a number:  python3 make_corridor.py

Colours come from one phone photo of the real corridor. Sizes were worked out from the same
photo by assuming 0.30 m floor tiles and 0.60 m ceiling tiles, so they are ESTIMATES until
somebody measures the corridor. Lamp strength is also an estimate: it is set so the floor
looks as bright as in the photo.
"""
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
START, END = -2.0, 16.0      # corridor length along x, m (long enough for the run, not the real length)
WIDTH = 2.1                  # wall to wall, m (estimate: 7 floor tiles)
WALL_HEIGHT = 3.4            # m (estimate)
STONE_HEIGHT = 1.45          # beige stone up to here, m (estimate)
TILE = 0.30                  # floor tile, m (assumed)
JOINT = 0.0025               # dark joint between tiles, m (estimate)
LAMP_SPACING = 3.6           # m (estimate: 6 ceiling tiles)
LAMP_SIZE = 0.60             # square LED panel, m (assumed)
LAMP_POWER = 1.0             # brightness of each lamp (estimate, matched to the photo)
LAMP_SHINE = 0.35            # strength of the lamp reflections (estimate, matched to the photo)
AMBIENT = 0.42               # light bounced off the walls and ceiling (estimate, matched to the photo)
FLOOR_ROUGHNESS = 0.40       # polished: lower is more mirror-like (estimate)
TAPE_ROUGHNESS = 0.5         # plastic tape has a slight shine (estimate)
FLOOR_RGB = (101, 70, 54)    # average floor colour in the picture file
DOORS = [(1, 1.2), (1, 2.6), (-1, 4.6), (1, 6.4), (-1, 9.2), (1, 11.0), (-1, 13.2)]  # side (+1 left), x
DOOR_WIDTH, DOOR_HEIGHT, DOOR_DEPTH = 0.95, 2.2, 0.15   # m (estimates)
REPEAT = 4                   # the floor picture covers 4 x 4 tiles and repeats
PIXELS = 1024


def floor_picture():
    """Fine light and dark speckle, a different shade for each tile, thin dark joints."""
    rng = np.random.default_rng(22)
    mm = REPEAT * TILE * 1000 / PIXELS

    def grain(size_mm):
        n = rng.standard_normal((PIXELS, PIXELS)).astype(np.float32)
        pad = 32
        n = cv2.GaussianBlur(np.pad(n, pad, mode='wrap'), (0, 0), size_mm / mm / 2)[pad:-pad, pad:-pad]
        return n / n.std()
    chips = grain(3.0)
    shade = 1 + 0.10 * grain(3.0) + 0.05 * grain(9.0) + 0.45 * np.clip(chips - 1.4, 0, 1)
    tile = PIXELS // REPEAT
    shade *= np.kron(rng.uniform(0.90, 1.10, (REPEAT, REPEAT)), np.ones((tile, tile)))
    line = max(1, round(JOINT * 1000 / mm))
    for i in range(REPEAT):
        shade[i * tile:i * tile + line] *= 0.55
        shade[:, i * tile:i * tile + line] *= 0.55
    shade /= shade.mean()
    picture = np.clip(shade[..., None] * np.array(FLOOR_RGB[::-1]), 0, 255).astype(np.uint8)
    cv2.imwrite(str(HERE / 'floor.jpg'), picture, [cv2.IMWRITE_JPEG_QUALITY, 92])


def floor_mesh():
    """One flat sheet; the numbers after vt repeat the picture every REPEAT tiles."""
    size = REPEAT * TILE
    h = WIDTH / 2 + DOOR_DEPTH   # reaches into the doorways
    corners = [(START, -h), (END, -h), (END, h), (START, h)]
    lines = [f'v {x} {y} 0' for x, y in corners]
    lines += [f'vt {x / size:.5f} {y / size:.5f}' for x, y in corners]
    lines += ['vn 0 0 1', 'f 1/1/1 2/2/1 3/3/1', 'f 1/1/1 3/3/1 4/4/1']
    (HERE / 'floor.obj').write_text('\n'.join(lines) + '\n')


def material(rgb, roughness=0.8, extra=''):
    c = ' '.join(f'{(v / 255) ** 2.2:.4f}' for v in rgb)
    return (f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.2 0.2 0.2 1</specular>{extra}'
            f'<pbr><metal><roughness>{roughness}</roughness><metalness>0</metalness></metal></pbr></material>')


def box(name, x0, x1, y0, y1, z0, z1, look, solid=True):
    pose = f'{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} {(z0 + z1) / 2:.3f} 0 0 0'
    shape = f'<geometry><box><size>{x1 - x0:.3f} {y1 - y0:.3f} {z1 - z0:.3f}</size></box></geometry>'
    text = f'      <visual name="{name}"><pose>{pose}</pose>{shape}{look}</visual>\n'
    if solid:
        text += f'      <collision name="{name}"><pose>{pose}</pose>{shape}</collision>\n'
    return text


def walls():
    stone, white = material((176, 142, 106)), material((186, 174, 164))
    door, seam = material((58, 36, 26), 0.5), material((96, 76, 56))
    text = ''
    for side, where in ((1, 'left'), (-1, 'right')):
        def y(depth, thick):
            a, b = side * (WIDTH / 2 + depth), side * (WIDTH / 2 + depth + thick)
            return min(a, b), max(a, b)
        openings = sorted(x for s, x in DOORS if s == side)
        x = START
        for i, start in enumerate(openings + [END]):
            n = f'{where}_{i}'
            text += box(f'stone_{n}', x, start, *y(0, 0.2), 0, STONE_HEIGHT, stone)
            text += box(f'white_{n}', x, start, *y(0.01, 0.19), STONE_HEIGHT, WALL_HEIGHT, white)
            seams = np.arange(x + 0.6, start - 0.1, 0.6)
            for k, s in enumerate(seams):
                text += box(f'seam_{n}_{k}', s, s + 0.006, *y(-0.001, 0.01), 0, STONE_HEIGHT, seam, solid=False)
            if start < END:
                stop = start + DOOR_WIDTH
                text += box(f'door_{n}', start, stop, *y(DOOR_DEPTH, 0.05), 0, DOOR_HEIGHT, door)
                text += box(f'above_door_{n}', start, stop, *y(0.01, 0.19), DOOR_HEIGHT, WALL_HEIGHT, white)
                x = stop
    return text


def world_part():
    lamps, panels = '', ''
    glow = '<emissive>1 1 1 1</emissive>'
    for i, x in enumerate(np.arange(START - 1.6, END + 6, LAMP_SPACING)):
        half = LAMP_SIZE / 2
        panels += box(f'panel_{i}', x - half, x + half, -half, half, WALL_HEIGHT - 0.02, WALL_HEIGHT,
                      material((255, 255, 255), extra=glow), solid=False)
        lamps += f'''  <light type="point" name="lamp_{i}">
    <pose>{x:.2f} 0 {WALL_HEIGHT - 0.1:.2f} 0 0 0</pose>
    <cast_shadows>false</cast_shadows>
    <diffuse>1 0.98 0.95 1</diffuse><specular>{LAMP_SHINE} {LAMP_SHINE} {LAMP_SHINE} 1</specular>
    <intensity>{LAMP_POWER}</intensity>
    <attenuation><range>25</range><constant>0.2</constant><linear>0</linear><quadratic>0.12</quadratic></attenuation>
  </light>
'''
    middle = (START + END) / 2
    return f'''<?xml version="1.0"?>
<!-- Made by make_corridor.py: change the numbers there, not here.
     Replaces the plain floor, the sun and the scene light of a task world.
     No ceiling, so the car can be seen from above in the Gazebo window. -->
<corridor>
  <scene>
    <ambient>{AMBIENT} {AMBIENT} {AMBIENT} 1</ambient>
    <background>0.55 0.52 0.49 1</background>
    <shadows>false</shadows>
  </scene>
{lamps}  <model name="floor">
    <static>true</static>
    <link name="link">
      <collision name="floor"><pose>{middle} 0 -0.05 0 0 0</pose>
        <geometry><box><size>{END - START} {WIDTH + 0.4:.2f} 0.1</size></box></geometry></collision>
      <visual name="floor">
        <geometry><mesh><uri>model://corridor/floor.obj</uri></mesh></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>1 1 1 1</specular>
          <pbr><metal><albedo_map>model://corridor/floor.jpg</albedo_map>
            <roughness>{FLOOR_ROUGHNESS}</roughness><metalness>0</metalness></metal></pbr></material>
      </visual>
{walls()}{panels}    </link>
  </model>
  <tape><pbr><metal><roughness>{TAPE_ROUGHNESS}</roughness><metalness>0</metalness></metal></pbr></tape>
</corridor>
'''


if __name__ == '__main__':
    floor_picture()
    floor_mesh()
    (HERE / 'corridor.xml').write_text(world_part())
