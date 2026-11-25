"""Shared by the training simulator AND the ROS node – pure numpy, no ROS.

Everything that decides what the policy sees and what its output means lives
here, so the simulator and the real robot cannot drift apart:

    observation = [ N_BINS lidar sectors / MAX_RANGE,      (closest reading per sector)
                    goal distance / GOAL_SCALE (max 1),
                    sin(goal angle), cos(goal angle),     (goal in the robot frame)
                    v / V_MAX, w / W_MAX ]                 (current velocity command)

    action      = [a0, a1] in [-1, 1]
                  v = (a0 + 1) / 2 * V_MAX   (forward only, like Nav2 allow_reversing: false)
                  w = a1 * W_MAX

Safety rule (apply_safety), the same in the simulator and on the robot:
    if any lidar reading in the front sector (+-45 degrees) is closer than
    SAFE_DIST, the robot must not drive forward. It can only turn until the way
    is free again – so the policy has to learn to turn away and go around.

If you change anything here, old policies no longer fit: retrain.
"""

import json
import math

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

SPEC = {'n_bins': N_BINS, 'max_range': MAX_RANGE, 'goal_scale': GOAL_SCALE,
        'v_max': V_MAX, 'w_max': W_MAX, 'obs_dim': OBS_DIM,
        'safe_dist': SAFE_DIST, 'front_bins': FRONT_BINS}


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
    """Closest lidar reading in the front sector (+-45 degrees)."""
    return float(np.min(bins[N_BINS // 2 - FRONT_BINS:N_BINS // 2 + FRONT_BINS]))


def apply_safety(v, bins, safe_dist=SAFE_DIST):
    """Safety rule: something closer than safe_dist in front -> no forward motion.

    Returns (v, blocked). Turning stays allowed, so the robot can turn away.
    """
    blocked = front_min(bins) < safe_dist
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
        if mismatch:
            raise ValueError(f'{path} was trained with different settings (policy, now): '
                             f'{mismatch}. Retrain or change core.py back.')

    def __call__(self, obs):
        x = np.asarray(obs, dtype=np.float32)
        for i, (W, b) in enumerate(self.layers):
            x = x @ W.T + b
            if i < len(self.layers) - 1:
                x = self.activation(x)
        return np.clip(x, -1.0, 1.0)
