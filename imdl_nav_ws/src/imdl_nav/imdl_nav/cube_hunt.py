"""Find a cube of one colour in the enclosure and stop straight in front of it.

Pure Python (no ROS), used by gui.py. The cube detector of perception-and-navigation
(cube_vision/pc_cube_detector.py) publishes /cube_detections (JSON: colour + position in the
camera frame); gui.py turns each detection into map coordinates and feeds it to CubeTracker.

    CubeTracker      one position per colour: median of the recent good detections
    approach_pose()  where to stand: CUBE_STOP_DIST in front of the cube, looking at it
    search_poses()   where to look when the cube is not known yet: turn around in the
                     middle of the enclosure, then visit the floor marks
    align_command()  last step: turn on the spot until the nose points straight at the cube
"""

import math
import time

COLORS = ('red', 'green', 'blue', 'yellow')   # COLOR_RANGES of pc_cube_detector.py

# Detections the team measured as unreliable: closer than ~35 cm the depth jumps to the
# background (cube_depth_findings.md); farther than ~1.5 m a 3 cm cube has fewer pixels
# than MIN_AREA_PX. Distances from the camera.
MIN_RANGE = 0.30
MAX_RANGE = 1.6
# A cube lies on the floor: its surface point is 0-3 cm high. Far off = wrong depth.
MIN_HEIGHT, MAX_HEIGHT = -0.06, 0.12
MAX_TURN_RATE = 0.5          # rad/s: while turning faster, detections are smeared -> skip
KEEP = 25                    # detections per colour for the median

# Stop with the robot center this far from the cube: 45 cm - 17.5 cm body = ~27 cm between
# bumper and cube. The camera (13 cm in front of the center) is then ~32 cm from the cube,
# just far enough to still measure it while turning straight.
CUBE_STOP_DIST = 0.45
ALIGN_TOLERANCE = math.radians(2.0)
ALIGN_MAX_W = 0.6            # rad/s
ALIGN_MIN_W = 0.12           # rad/s: slower does not move the Create3


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class CubeTracker:
    """Position of each colour in the map, from many detections."""

    def __init__(self, keep=KEEP):
        self.keep = keep
        self.seen = {}           # colour -> list of (x, y, t)

    @staticmethod
    def usable(camera_distance, map_z, turn_rate):
        """Is this detection good enough? (see MIN_RANGE ... MAX_TURN_RATE)"""
        return (MIN_RANGE <= camera_distance <= MAX_RANGE and MIN_HEIGHT <= map_z <= MAX_HEIGHT
                and abs(turn_rate) <= MAX_TURN_RATE)

    def add(self, color, x, y, t=None):
        history = self.seen.setdefault(color, [])
        history.append((float(x), float(y), time.monotonic() if t is None else t))
        del history[:-self.keep]

    def forget(self, color=None):
        if color is None:
            self.seen.clear()
        else:
            self.seen.pop(color, None)

    def position(self, color):
        """(x, y) median of the recent detections, or None if never seen."""
        history = self.seen.get(color)
        if not history:
            return None
        xs = sorted(p[0] for p in history)
        ys = sorted(p[1] for p in history)
        return xs[len(xs) // 2], ys[len(ys) // 2]

    def summary(self, now=None):
        now = time.monotonic() if now is None else now
        out = {}
        for color in self.seen:
            pos = self.position(color)
            if pos:
                out[color] = {'x': round(pos[0], 3), 'y': round(pos[1], 3), 'n': len(self.seen[color]),
                              'age': round(now - self.seen[color][-1][2], 1)}
        return out


def approach_pose(cube, robot, problem, stop_dist=CUBE_STOP_DIST, steps=12):
    """Where to stand in front of the cube: (x, y, yaw) or None.

    First choice: on the line from the robot to the cube (shortest way). If that spot is
    not allowed (problem(x, y) returns a reason, e.g. too close to a wall), try the other
    directions around the cube, closest to the robot first.
    """
    cx, cy = cube
    first = math.atan2(robot[1] - cy, robot[0] - cx)
    options = [first + k * 2.0 * math.pi / steps for k in range(steps)]
    options.sort(key=lambda a: abs(wrap(a - first)))
    for a in options:
        x, y = cx + stop_dist * math.cos(a), cy + stop_dist * math.sin(a)
        if problem(x, y) is None:
            return x, y, wrap(a + math.pi)            # look back at the cube
    return None


def search_poses(center=None, marks=(), view_angle=0.0):
    """Where to look for a cube that is not known yet: [(x, y, yaw), ...].

    center (x, y): turn around there in four steps (the detector sees ~1.5 m, enough for
    most of the 1.6 m enclosure), then look from each floor mark towards the center.
    marks: [(x, y, yaw), ...] goal poses of the floor marks.
    """
    poses = []
    if center is not None:
        poses += [(center[0], center[1], wrap(view_angle + k * math.pi / 2.0)) for k in range(4)]
    poses += list(marks)
    return poses


def align_command(robot, cube):
    """Turn rate (rad/s) that points the nose at the cube, and the remaining error (rad)."""
    error = wrap(math.atan2(cube[1] - robot[1], cube[0] - robot[0]) - robot[2])
    if abs(error) < ALIGN_TOLERANCE:
        return 0.0, error
    w = max(ALIGN_MIN_W, min(ALIGN_MAX_W, 1.5 * abs(error)))
    return math.copysign(w, error), error
