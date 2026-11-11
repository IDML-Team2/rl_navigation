"""Fast 2D training world: Create3 (differential drive) + simulated lidar on a SLAM map.

One episode: random start pose, random goal in line of sight, optional random
round obstacles that are NOT in the map (people, boxes, chair legs). The
policy only sees what core.build_obs() builds – exactly like on the robot.
"""

import math

import gymnasium as gym
import numpy as np

from rl_nav_sim import core
from rl_nav_sim.grid_map import GridMap

DEFAULTS = {
    'map': 'arena:4x4',          # 'arena', 'arena:WxH' or path to a map .yaml
    'dt': 0.1,                   # s per step (ROS node runs at 10 Hz)
    'max_steps': 400,
    'robot_radius': 0.19,        # m, robot.yaml radius + safety margin
    'goal_tolerance': 0.10,      # m, same as Nav2 xy_goal_tolerance
    'goal_min_dist': 0.4,
    'goal_max_dist': 2.5,
    'n_obstacles': [0, 4],       # random discs per episode (min, max)
    'obstacle_radius': [0.08, 0.25],
    'rays_per_bin': 3,
    'scan_noise_std': 0.01,      # m
    'scan_dropout': 0.02,        # share of readings that come back as "no echo"
    'reward': {'progress': 10.0, 'step': -0.005, 'goal': 10.0, 'collision': -10.0,
               'near_obstacle': -0.1, 'near_dist': 0.15, 'turn': -0.01},
}


def merged(config):
    cfg = {**DEFAULTS, **(config or {})}
    cfg['reward'] = {**DEFAULTS['reward'], **(config or {}).get('reward', {})}
    return cfg


class NavEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, config=None):
        self.cfg = merged(config)
        self.base_map = GridMap.load(self.cfg['map'])
        self.observation_space = gym.spaces.Box(-1.0, 1.0, (core.OBS_DIM,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        n = core.N_BINS * self.cfg['rays_per_bin']
        self.ray_angles = (np.arange(n) + 0.5) / n * 2.0 * math.pi - math.pi   # robot frame
        self.map = None

    # -- episode setup -------------------------------------------------------
    def _free_cells(self, clearance, min_clear):
        rows, cols = np.nonzero(clearance >= min_clear)
        return rows, cols

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        rng, cfg = self.np_random, self.cfg
        r = cfg['robot_radius']
        for _ in range(100):
            self.map = self.base_map.copy()
            clear = self.map.clearance()
            rows, cols = self._free_cells(clear, r + 0.10)
            if len(rows) == 0:
                raise RuntimeError(f"map {cfg['map']}: no free space for the robot")
            i = rng.integers(len(rows))
            sx, sy = self.map.to_world(rows[i], cols[i])
            # goal: free, in range, straight line reachable
            d = np.hypot(*(np.array(self.map.to_world(rows, cols)) - [[sx], [sy]]))
            cand = np.nonzero((d >= cfg['goal_min_dist']) & (d <= cfg['goal_max_dist']))[0]
            rng.shuffle(cand)
            goal = None
            for j in cand[:30]:
                gx, gy = self.map.to_world(rows[j], cols[j])
                if self.map.segment_free(sx, sy, gx, gy, clear, r):
                    goal = (float(gx), float(gy))
                    break
            if goal is None:
                continue
            # random obstacles, not on start, goal or too close to them
            lo, hi = cfg['n_obstacles']
            for _k in range(rng.integers(lo, hi + 1)):
                orad = rng.uniform(*cfg['obstacle_radius'])
                k = rng.integers(len(rows))
                ox, oy = self.map.to_world(rows[k], cols[k])
                if min(math.hypot(ox - sx, oy - sy), math.hypot(ox - goal[0], oy - goal[1])) \
                        > orad + r + 0.15:
                    self.map.add_disc(ox, oy, orad)
            break
        else:
            raise RuntimeError(f"map {cfg['map']}: could not place start and goal")

        self.clear = self.map.clearance()
        self.x, self.y = float(sx), float(sy)
        self.yaw = float(rng.uniform(-math.pi, math.pi))
        self.goal = goal
        self.v = self.w = 0.0
        self.steps = 0
        self.path = [(self.x, self.y)]
        self.prev_dist = self._goal()[0]
        return self._obs(), {}

    # -- sensing -------------------------------------------------------------
    def _goal(self):
        return core.goal_in_robot_frame(self.x, self.y, self.yaw, *self.goal)

    def _scan(self):
        ranges = self.map.raycast(self.x, self.y, self.ray_angles + self.yaw, core.MAX_RANGE)
        rng = self.np_random
        ranges = ranges + rng.normal(0.0, self.cfg['scan_noise_std'], ranges.shape)
        ranges[rng.random(ranges.shape) < self.cfg['scan_dropout']] = np.inf
        return core.scan_to_bins(ranges, self.ray_angles)

    def _obs(self):
        self.bins = self._scan()
        dist, angle = self._goal()
        return core.build_obs(self.bins, dist, angle, self.v, self.w)

    def _collision(self):
        row, col = self.map.to_cell(self.x, self.y)
        if not (0 <= row < self.map.height and 0 <= col < self.map.width):
            return True
        return self.clear[row, col] < self.cfg['robot_radius']

    # -- step ----------------------------------------------------------------
    def step(self, action):
        cfg, rw, dt = self.cfg, self.cfg['reward'], self.cfg['dt']
        v_cmd, w_cmd = core.action_to_cmd(action)
        self.v, self.w = core.limit_accel(v_cmd, w_cmd, self.v, self.w, dt)
        # unicycle model, 4 sub-steps for accuracy
        for _ in range(4):
            self.yaw += self.w * dt / 4.0
            self.x += self.v * math.cos(self.yaw) * dt / 4.0
            self.y += self.v * math.sin(self.yaw) * dt / 4.0
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        self.steps += 1
        self.path.append((self.x, self.y))

        dist, _ = self._goal()
        reward = rw['progress'] * (self.prev_dist - dist) + rw['step'] \
            + rw['turn'] * abs(self.w) / core.W_MAX
        self.prev_dist = dist
        obs = self._obs()
        gap = self.bins.min() - cfg['robot_radius']
        if gap < rw['near_dist']:
            reward += rw['near_obstacle'] * (1.0 - max(gap, 0.0) / rw['near_dist'])

        collided, reached = self._collision(), dist < cfg['goal_tolerance']
        if collided:
            reward += rw['collision']
        elif reached:
            reward += rw['goal']
        truncated = self.steps >= cfg['max_steps']
        outcome = 'collision' if collided else 'goal' if reached else 'timeout' if truncated else None
        info = {'outcome': outcome} if outcome else {}
        return obs, float(reward), collided or reached, truncated and not (collided or reached), info
