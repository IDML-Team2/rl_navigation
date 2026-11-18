"""The floor marks of the enclosure (config/marks.yaml) as start poses and drive goals.

The marks are given relative to the center of the enclosure, along its walls. Where the
enclosure lies in the map (the robot never stands perfectly centered while mapping) is
measured from the saved map by calibrate_marks and stored next to it: <map>_lage.yaml.
"""

import math
import os

import yaml


def enclosure_file(map_file):
    return os.path.splitext(os.path.expanduser(map_file))[0] + '_lage.yaml'


def load(path=None, map_file=None):
    """Read marks.yaml and the measured position of the enclosure in the map."""
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('imdl_nav'), 'config', 'marks.yaml')
    with open(path) as f:
        config = yaml.safe_load(f)
    config['marks'] = {name.upper(): mark for name, mark in config['marks'].items()}
    lage = enclosure_file(map_file or config['map_file'])
    if not os.path.isfile(lage):
        raise ValueError(f'{lage} not found. Save the map with gehege_karte_speichern, '
                         'or run: ros2 run imdl_nav calibrate_marks <map.yaml>')
    with open(lage) as f:
        config['enclosure'] = yaml.safe_load(f)
    return config


def find(name, config):
    """The mark with this name (a, A, ...), or a clear error message."""
    key = str(name).upper()
    if key not in config['marks']:
        known = ', '.join(config['marks'])
        raise ValueError(f'Unknown mark "{name}". Known marks: {known}')
    return key, config['marks'][key]


def to_map(x, y, config):
    """Enclosure coordinates -> map coordinates."""
    e = config['enclosure']
    a = math.radians(e['angle_deg'])
    return (e['center_x'] + x * math.cos(a) - y * math.sin(a),
            e['center_y'] + x * math.sin(a) + y * math.cos(a))


def heading_to_center(x, y, config):
    """Map heading (degrees) of a robot at enclosure position (x, y), nose to the center."""
    inside = 0.0 if x == 0.0 and y == 0.0 else math.degrees(math.atan2(-y, -x))
    return math.degrees(math.atan2(math.sin(math.radians(inside + config['enclosure']['angle_deg'])),
                                   math.cos(math.radians(inside + config['enclosure']['angle_deg']))))


def start_pose(name, config):
    """(x, y, yaw_deg) in the map of a robot standing on the mark, nose towards the center."""
    _key, mark = find(name, config)
    x, y = float(mark['x']), float(mark['y'])
    return (*to_map(x, y, config), heading_to_center(x, y, config))


def goal_pose(name, config):
    """(x, y, yaw_deg) in the map to drive to: slightly inside the mark, nose to the center."""
    _key, mark = find(name, config)
    x, y = float(mark['x']), float(mark['y'])
    inset = float(config.get('goal_inset_m', 0.0))
    gx = x - math.copysign(min(inset, abs(x)), x)
    gy = y - math.copysign(min(inset, abs(y)), y)
    return (*to_map(gx, gy, config), heading_to_center(x, y, config))
