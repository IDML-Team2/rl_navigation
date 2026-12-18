"""Occupancy grid from a map_saver .yaml/.pgm (same rules as nav2 map_server)."""

import math
import os

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt

FREE, UNKNOWN, OCCUPIED = 0, 1, 2


def read_pgm(path):
    """Binary PGM (P5) -> 2D uint8 array, row 0 = TOP of the image."""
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
    if tokens[0] != b'P5':
        raise ValueError(f'{path}: only binary PGM (P5) is supported')
    width, height = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[pos + 1:pos + 1 + width * height], dtype=np.uint8).reshape(height, width)


class GridMap:
    """cells[row, col] in {FREE, UNKNOWN, OCCUPIED}. Internally row 0 = BOTTOM (y grows with row)."""

    def __init__(self, cells, resolution, origin_x, origin_y):
        self.cells = cells
        self.resolution = float(resolution)
        self.origin_x, self.origin_y = float(origin_x), float(origin_y)
        self.height, self.width = cells.shape

    @classmethod
    def from_yaml(cls, yaml_path):
        with open(yaml_path) as f:
            info = yaml.safe_load(f)
        image = read_pgm(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), info['image']))
        p = (255.0 - image) / 255.0
        if info.get('negate', 0):
            p = 1.0 - p
        cells = np.full(image.shape, UNKNOWN, dtype=np.uint8)
        cells[p > info['occupied_thresh']] = OCCUPIED
        cells[p < info['free_thresh']] = FREE
        return cls(cells[::-1].copy(), info['resolution'], info['origin'][0], info['origin'][1])

    @classmethod
    def arena(cls, width_m=4.0, height_m=4.0, resolution=0.05):
        """Empty rectangular room with walls – the easiest training map."""
        w, h = int(round(width_m / resolution)), int(round(height_m / resolution))
        cells = np.full((h, w), FREE, dtype=np.uint8)
        cells[:2, :] = cells[-2:, :] = cells[:, :2] = cells[:, -2:] = OCCUPIED
        return cls(cells, resolution, -width_m / 2.0, -height_m / 2.0)

    @classmethod
    def load(cls, spec):
        """'arena', 'arena:5x3' or a path to a map .yaml."""
        if spec.startswith('arena'):
            size = spec.partition(':')[2] or '4x4'
            w, h = (float(s) for s in size.split('x'))
            return cls.arena(w, h)
        return cls.from_yaml(os.path.expanduser(spec))

    def copy(self):
        return GridMap(self.cells.copy(), self.resolution, self.origin_x, self.origin_y)

    def refined(self, resolution):
        """Same map with smaller cells (each cell split into k x k), e.g. so 3 cm cubes fit.
        resolution must divide the current one (0.05 -> 0.01, 0.03 -> 0.01)."""
        k = int(round(self.resolution / resolution))
        if k <= 1:
            return self.copy()
        if abs(self.resolution / k - resolution) > 1e-6:
            raise ValueError(f'resolution {resolution} does not divide the map resolution {self.resolution}')
        cells = np.repeat(np.repeat(self.cells, k, axis=0), k, axis=1)
        return GridMap(cells, self.resolution / k, self.origin_x, self.origin_y)

    # -- coordinates --------------------------------------------------------
    def to_cell(self, x, y):
        return (np.floor((np.asarray(y) - self.origin_y) / self.resolution).astype(int),
                np.floor((np.asarray(x) - self.origin_x) / self.resolution).astype(int))

    def to_world(self, row, col):
        return (self.origin_x + (np.asarray(col) + 0.5) * self.resolution,
                self.origin_y + (np.asarray(row) + 0.5) * self.resolution)

    def extent(self):
        return [self.origin_x, self.origin_x + self.width * self.resolution,
                self.origin_y, self.origin_y + self.height * self.resolution]

    # -- geometry -----------------------------------------------------------
    def clearance(self):
        """Distance (m) of every cell to the nearest obstacle. UNKNOWN counts as obstacle,
        so the robot can never leave the mapped area."""
        return distance_transform_edt(self.cells == FREE) * self.resolution

    def add_disc(self, x, y, radius):
        rows, cols = np.mgrid[0:self.height, 0:self.width]
        wx, wy = self.to_world(rows, cols)
        self.cells[(wx - x) ** 2 + (wy - y) ** 2 <= radius ** 2] = OCCUPIED

    def raycast(self, x, y, angles, max_range):
        """Lidar at (x, y): distance to the first OCCUPIED cell per angle (map frame), inf if none."""
        step = self.resolution / 2.0
        steps = np.arange(step, max_range + step, step)
        a = np.asarray(angles)[:, None]
        rows, cols = self.to_cell(x + steps * np.cos(a), y + steps * np.sin(a))
        inside = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
        hit = np.zeros(rows.shape, dtype=bool)
        hit[inside] = self.cells[rows[inside], cols[inside]] == OCCUPIED
        first = np.argmax(hit, axis=1)
        return np.where(hit.any(axis=1), steps[first], np.inf)

    def segment_free(self, x0, y0, x1, y1, clearance_map, min_clearance):
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / self.resolution) + 1)
        rows, cols = self.to_cell(np.linspace(x0, x1, n), np.linspace(y0, y1, n))
        ok = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
        return bool(ok.all() and (clearance_map[rows, cols] >= min_clearance).all())
