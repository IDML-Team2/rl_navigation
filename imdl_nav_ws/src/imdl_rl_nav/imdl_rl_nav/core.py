"""Shared by the training simulator AND the ROS node – pure numpy, no ROS.

Everything that decides what the policy sees and what its output means lives
here, so the simulator and the real robot cannot drift apart:

    observation = [ N_BINS sectors / MAX_RANGE,            (closest obstacle per sector,
                                                            lidar AND camera, see below)
                    goal distance / GOAL_SCALE (max 1),
                    sin(goal angle), cos(goal angle),     (goal in the robot frame)
                    v / V_MAX, w / W_MAX ]                 (current velocity command)

    action      = [a0, a1] in [-1, 1]
                  v = (a0 + 1) / 2 * V_MAX   (forward only, like Nav2 allow_reversing: false)
                  w = a1 * W_MAX

Two sensors, one picture (sector = closest of both):
    lidar   360 degrees, but only in ONE plane (13.5 cm high): low things are invisible
    camera  RealSense depth, everything from 2 to 40 cm high, but only +-43 degrees in
            front and not closer than CAM_MIN_RANGE. On the robot, pointcloud_to_laserscan
            squeezes its point cloud into /camera_scan, and the cube detector's cloud
            (perception-and-navigation) into /cube_scan (robot.launch.py).
    CameraMemory remembers what the camera saw for CAM_MEMORY seconds (in the odom
    frame), so a low box does not vanish when the robot turns away from it or comes
    too close for the camera.

Safety rule (apply_safety), the same in the simulator and on the robot:
    if any reading in the front sector (+-45 degrees) is closer than SAFE_DIST, or
    straight ahead (+-15 degrees) closer than TIP_SAFE_DIST (only if the camera sticks
    out of the round body), the robot must not drive forward. It can only turn until the way is free
    again – so the policy has to learn to turn away and go around.

If you change anything here, old policies no longer fit: retrain.
"""

import json
import math
import warnings

import numpy as np

# Robot limits: same as config/nav2.yaml (velocity_smoother, Regulated Pure Pursuit)
V_MAX = 0.19          # m/s forward
W_MAX = 1.50          # rad/s turning
ACC_V = 0.35          # m/s^2  speeding up
DEC_V = 0.55          # m/s^2  braking
ACC_W = 2.0           # rad/s^2

# Observation
N_BINS = 24           # lidar sectors of 15 degrees, sector 0 starts behind the robot (-180 deg)
MAX_RANGE = 2.0       # m, readings are clipped to this (small rooms: keep close range detailed)
GOAL_SCALE = 2.0      # m, goal distances above this look the same to the policy
OBS_DIM = N_BINS + 5

# Safety rule. The lidar sits in the robot center; the Create3 body has a radius of
# 0.175 m, so 0.28 m leaves 10.5 cm between the bumper and the obstacle. Braking from
# full speed takes 3.3 cm (velocity_smoother: 0.55 m/s^2) plus up to 1.9 cm until the next
# scan, so head-on the rule alone stops the robot in time (the simulator models the braking).
SAFE_DIST = 0.28      # m, measured from the robot center
FRONT_BINS = 3        # sectors left and right of straight ahead: 3 x 15 = +-45 degrees
ROBOT_RADIUS = 0.175  # m, Create3 body

# RealSense D455f (measured by the team, SLAM_and_Navigation master robot.yaml): keep CAM_X,
# CAM_Y equal to robot.yaml (camera: x_cm, y_cm); rl_controller warns if the TF differs.
# Looking forward (yaw 0); its tilt (22 deg down) and roll (upside down) only matter for
# the point cloud, which pointcloud_to_laserscan flattens in base_link anyway.
USE_CAMERA = True     # False: lidar only (like before)
CAM_X = 0.13          # m, camera_link (left IR lens) in front of the robot center
CAM_Y = -0.0475       # m, left (+) / right (-) of the robot center (upside down -> right)
CAM_FOV = math.radians(87.0)   # horizontal depth field of view (D455: 87, D415: 65)
CAM_MIN_RANGE = 0.30  # m from the camera: closer = no / wrong depth (team measurement: wrong
                      # at 30 cm with 848x480, ~25 cm expected with 640x360 -> 0.30 to be safe)
CAM_MAX_RANGE = 2.0   # m from the camera: farther points are not used
CUBE_MAX_RANGE = 1.5  # m from the camera: the cube detector finds 3 cm cubes up to here
                      # (MIN_AREA_PX = 150 at 1280x720 colour)
CAM_MEMORY = 5.0      # s, how long the camera's points are remembered: a 3 cm cube leaves the
                      # view ~1.3 s before the robot would touch it, turning around takes ~2 s
# Front edge of the camera housing (D455: 12.4 cm wide), robot frame. If any of these points
# lies outside the round body, the camera can hit things (simulator) and the tip rule
# below is active. TODO measure if the camera is moved.
CAM_FRONT = ((0.145, -0.062), (0.145, 0.0), (0.145, 0.062))
CAM_REACH = max(math.hypot(x, y) for x, y in CAM_FRONT)
CAM_STICKS_OUT = USE_CAMERA and CAM_REACH > ROBOT_RADIUS
# If the camera sticks out, it is the first thing to hit an obstacle straight ahead: keep
# the same gap in front of it as SAFE_DIST keeps around the round body (10.5 cm).
TIP_BINS = 1          # sectors left and right of straight ahead: +-15 degrees
TIP_SAFE_DIST = CAM_REACH + (SAFE_DIST - ROBOT_RADIUS) if CAM_STICKS_OUT else 0.0

SPEC = {'n_bins': N_BINS, 'max_range': MAX_RANGE, 'goal_scale': GOAL_SCALE,
        'v_max': V_MAX, 'w_max': W_MAX, 'obs_dim': OBS_DIM,
        'safe_dist': SAFE_DIST, 'front_bins': FRONT_BINS,
        'tip_safe_dist': round(TIP_SAFE_DIST, 4),
        'camera': [CAM_X, CAM_Y, round(math.degrees(CAM_FOV), 2), CAM_MIN_RANGE,
                   CAM_MAX_RANGE, CAM_MEMORY, CUBE_MAX_RANGE] if USE_CAMERA else None}
# A policy trained without the camera still runs (with a warning): its input has the
# same shape, it just never learned about low obstacles that only the camera sees.
SOFT_SPEC_KEYS = ('tip_safe_dist', 'camera')


def bin_edges():
    """Sector borders in the robot frame (rad), from -pi to +pi."""
    return np.linspace(-math.pi, math.pi, N_BINS + 1)


def scan_to_bins(ranges, angles):
    """Closest valid reading per sector. ranges, angles: robot frame (base_link).

    Invalid readings (inf, nan, <= 0) must already be inf. Empty sectors -> MAX_RANGE.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = np.mod(np.asarray(angles, dtype=float) + math.pi, 2.0 * math.pi) - math.pi
    idx = np.clip(((angles + math.pi) / (2.0 * math.pi) * N_BINS).astype(int), 0, N_BINS - 1)
    bins = np.full(N_BINS, MAX_RANGE)
    valid = np.isfinite(ranges)
    np.minimum.at(bins, idx[valid], np.minimum(ranges[valid], MAX_RANGE))
    return bins


def points_to_bins(x, y):
    """Obstacle points (robot frame, m) -> sectors, like scan_to_bins."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    return scan_to_bins(np.hypot(x, y), np.arctan2(y, x))


def in_camera_view(x, y, max_range=CAM_MAX_RANGE):
    """Which points (robot frame) the camera can measure right now: inside its field of
    view and between CAM_MIN_RANGE and max_range from the camera."""
    dx, dy = np.asarray(x) - CAM_X, np.asarray(y) - CAM_Y
    d = np.hypot(dx, dy)
    return (np.abs(np.arctan2(dy, dx)) <= CAM_FOV / 2.0) & (d >= CAM_MIN_RANGE) & (d <= max_range)


class CameraMemory:
    """Short memory of the camera's obstacle points, kept in a fixed frame (odom).

    Every update:
      - points older than `keep` seconds are forgotten,
      - remembered points that are in the camera's view right now are replaced by
        what the camera sees now (an object that was moved away disappears),
      - the new points are added.
    Points the camera cannot see any more (beside / behind the robot, or too close)
    stay until they are `keep` seconds old.

    Two of them run side by side, each cleared only by its own source:
      CameraMemory()                         full camera scan (everything 2-40 cm high)
      CameraMemory(max_range=CUBE_MAX_RANGE) cube detector: a 3 cm cube is too flat for the
                                             full scan, which must not erase it
    """

    GRID = 0.02   # m, points are thinned out to one per 2 cm cell

    def __init__(self, keep=CAM_MEMORY, max_range=CAM_MAX_RANGE):
        self.keep = keep
        self.max_range = max_range
        self.reset()

    def reset(self):
        self.xy = np.zeros((0, 2))
        self.t = np.zeros(0)

    @staticmethod
    def _to_robot(pose, xy):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = xy[:, 0] - x, xy[:, 1] - y
        return c * dx + s * dy, -s * dx + c * dy

    def update(self, pose, t, points=None):
        """pose = (x, y, yaw) of the robot in the fixed frame, t = time (s).
        points = (N, 2) obstacle points the camera sees NOW (robot frame), or None if
        there is no new camera frame (then only old points are forgotten)."""
        keep = (t - self.t) <= self.keep
        if points is not None and len(self.xy):
            keep &= ~in_camera_view(*self._to_robot(pose, self.xy), self.max_range)
        self.xy, self.t = self.xy[keep], self.t[keep]
        if points is not None and len(points):
            p = np.asarray(points, dtype=float)
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            world = np.column_stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]])
            _, first = np.unique(np.floor(world / self.GRID).astype(np.int64), axis=0,
                                 return_index=True)
            self.xy = np.vstack([self.xy, world[first]])
            self.t = np.concatenate([self.t, np.full(len(first), float(t))])

    def points(self, pose):
        """Remembered points in the robot frame: (x, y) arrays."""
        return self._to_robot(pose, self.xy)

    def bins(self, pose):
        return points_to_bins(*self.points(pose))


def goal_in_robot_frame(robot_x, robot_y, robot_yaw, goal_x, goal_y):
    """(distance, angle) of the goal seen from the robot. Angle 0 = straight ahead."""
    dx, dy = goal_x - robot_x, goal_y - robot_y
    angle = math.atan2(dy, dx) - robot_yaw
    return math.hypot(dx, dy), math.atan2(math.sin(angle), math.cos(angle))


def build_obs(bins, goal_dist, goal_angle, v, w):
    return np.concatenate([
        np.asarray(bins, dtype=np.float32) / MAX_RANGE,
        np.array([min(goal_dist / GOAL_SCALE, 1.0), math.sin(goal_angle), math.cos(goal_angle),
                  v / V_MAX, w / W_MAX], dtype=np.float32),
    ]).astype(np.float32)


def action_to_cmd(action):
    """Policy output [-1, 1]^2 -> wanted (v m/s, w rad/s)."""
    a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
    return (a[0] + 1.0) / 2.0 * V_MAX, a[1] * W_MAX


def limit_accel(v_cmd, w_cmd, v_prev, w_prev, dt):
    """Same acceleration limits as Nav2's velocity_smoother."""
    dv = np.clip(v_cmd - v_prev, -DEC_V * dt, ACC_V * dt)
    dw = np.clip(w_cmd - w_prev, -ACC_W * dt, ACC_W * dt)
    return v_prev + dv, w_prev + dw


def front_min(bins):
    """Closest reading in the front sector (+-45 degrees)."""
    return float(np.min(bins[N_BINS // 2 - FRONT_BINS:N_BINS // 2 + FRONT_BINS]))


def tip_min(bins):
    """Closest reading straight ahead (+-15 degrees), where the camera sticks out."""
    return float(np.min(bins[N_BINS // 2 - TIP_BINS:N_BINS // 2 + TIP_BINS]))


def is_blocked(bins, safe_dist=SAFE_DIST, tip_dist=TIP_SAFE_DIST):
    return front_min(bins) < safe_dist or tip_min(bins) < tip_dist


def apply_safety(v, bins, safe_dist=SAFE_DIST, tip_dist=TIP_SAFE_DIST):
    """Safety rule: something closer than safe_dist in front (+-45 degrees), or closer
    than tip_dist straight ahead (+-15 degrees) -> no forward motion.

    Returns (v, blocked). Turning stays allowed, so the robot can turn away.
    """
    blocked = is_blocked(bins, safe_dist, tip_dist)
    return (0.0 if blocked and v > 0.0 else v), blocked


class NumpyPolicy:
    """The trained actor network, run with numpy only (no torch on the robot).

    Written by training/export_policy.py as a .npz file: weights W0, b0, W1, b1, ...
    (last layer = action output, no activation), plus the SPEC it was trained with.
    """

    def __init__(self, path):
        data = np.load(path, allow_pickle=False)
        self.spec = json.loads(str(data['spec']))
        n = int(data['n_layers'])
        self.layers = [(data[f'W{i}'], data[f'b{i}']) for i in range(n)]
        self.activation = {'tanh': np.tanh, 'relu': lambda x: np.maximum(x, 0.0)}[
            str(data['activation'])]
        mismatch = {k: (self.spec.get(k), v) for k, v in SPEC.items() if self.spec.get(k) != v}
        soft = {k: mismatch.pop(k) for k in SOFT_SPEC_KEYS if k in mismatch}
        if mismatch:
            raise ValueError(f'{path} was trained with different settings (policy, now): '
                             f'{mismatch}. Retrain or change core.py back.')
        self.warning = (f'{path} was trained with other camera settings (policy, now): {soft}. '
                        f'It runs, but retrain for the camera.') if soft else ''
        if soft:
            warnings.warn(self.warning)

    def __call__(self, obs):
        x = np.asarray(obs, dtype=np.float32)
        for i, (W, b) in enumerate(self.layers):
            x = x @ W.T + b
            if i < len(self.layers) - 1:
                x = self.activation(x)
        return np.clip(x, -1.0, 1.0)
