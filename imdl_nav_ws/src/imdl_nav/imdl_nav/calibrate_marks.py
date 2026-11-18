"""Measure where the enclosure lies in a saved map and store it next to the map.

    ros2 run imdl_nav calibrate_marks ~/maps/gehege.yaml      # writes ~/maps/gehege_lage.yaml

gehege_karte_speichern does this automatically after saving the map.
"""

import math
import os
import sys

import numpy as np
import yaml
from scipy import ndimage

from imdl_nav import marks

ROBOT_RADIUS = 0.175


def read_pgm(path):
    """Binary PGM (P5) -> 2D array, row 0 = top of the image."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    width, height = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[pos + 1:pos + 1 + width * height], dtype=np.uint8).reshape(height, width)


def measure(map_file):
    """Center, wall angle and size of the largest free area. Also its distance-to-wall map."""
    with open(map_file) as f:
        info = yaml.safe_load(f)
    image = read_pgm(os.path.join(os.path.dirname(os.path.abspath(map_file)), info['image']))[::-1]
    res, (ox, oy) = info['resolution'], info['origin'][:2]
    regions, count = ndimage.label(image >= 250)
    if count == 0:
        raise ValueError(f'{map_file}: no free space in the map')
    sizes = ndimage.sum(image >= 250, regions, range(1, count + 1))
    free = regions == int(np.argmax(sizes)) + 1
    rows, cols = np.nonzero(free)
    x, y = ox + (cols + 0.5) * res, oy + (rows + 0.5) * res

    def extent(deg):
        a = math.radians(deg)
        return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)

    angle = min(np.arange(-45.0, 45.0, 0.25),
                key=lambda d: np.ptp(extent(d)[0]) * np.ptp(extent(d)[1]))
    u, v = extent(angle)
    cu, cv = (u.max() + u.min()) / 2.0, (v.max() + v.min()) / 2.0
    a = math.radians(angle)
    result = {'center_x': round(float(cu * math.cos(a) - cv * math.sin(a)), 3),
              'center_y': round(float(cu * math.sin(a) + cv * math.cos(a)), 3),
              'angle_deg': round(float(angle), 2),
              'size_x': round(float(np.ptp(u)), 3), 'size_y': round(float(np.ptp(v)), 3)}
    clearance = ndimage.distance_transform_edt(free) * res

    def clear_at(px, py):
        row, col = int((py - oy) / res), int((px - ox) / res)
        inside = 0 <= row < free.shape[0] and 0 <= col < free.shape[1]
        return float(clearance[row, col]) if inside else 0.0

    return result, clear_at


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    map_file = os.path.expanduser(sys.argv[1])
    result, clear_at = measure(map_file)
    with open(marks.enclosure_file(map_file), 'w') as f:
        yaml.safe_dump(result, f, sort_keys=False)
    print(f"Enclosure: {result['size_x']:.2f} x {result['size_y']:.2f} m, center "
          f"({result['center_x']:.2f}, {result['center_y']:.2f}), walls at {result['angle_deg']:.1f} deg")
    config = marks.load(map_file=map_file)
    ok = True
    for name in config['marks']:
        x, y, yaw = marks.start_pose(name, config)
        gap = clear_at(x, y)
        ok = ok and gap > ROBOT_RADIUS + 0.03
        print(f'  {name}: map ({x:+.2f}, {y:+.2f}), nose {yaw:+.0f} deg, {gap:.2f} m to the nearest wall')
    if not ok:
        print('WARNING: a mark is too close to a wall. Check the distances in config/marks.yaml.')
        sys.exit(1)
