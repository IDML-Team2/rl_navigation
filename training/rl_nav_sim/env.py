"""Fast 2D training world: Create3 (differential drive) + simulated lidar on a map.

One episode: random start pose, random goal, random round obstacles that are
NOT in the map (boxes, bottles, chair legs). The policy only sees what
core.build_obs() builds – exactly like on the robot.

Safety rule (core.apply_safety, also active on the robot): if a lidar reading in
front (+-45 degrees) is closer than core.SAFE_DIST (0.28 m from the robot
center), the robot cannot drive forward. It has to turn away to get on. As on the
robot, it does not stop at once: the velocity smoother brakes at core.DEC_V.
"""

import math

import gymnasium as gym
import numpy as np
from scipy.ndimage import label

from rl_nav_sim import core
from rl_nav_sim.grid_map import GridMap

DEFAULTS = {
    'map': 'arena:4x4',          # 'arena:WxH', a map .yaml, or a list of them (random per episode)
    'map_weights': None,         # how often each map of the list is used, e.g. [1, 2, 1]
    'dt': 0.1,                   # s per step (ROS node runs at 10 Hz)
    'max_steps': 400,
    'robot_radius': 0.175,       # m, Create3 body (35 cm diameter); touching = collision
    'goal_tolerance': 0.10,      # m, same as Nav2 xy_goal_tolerance
    'goal_min_dist': 0.4,
    'goal_max_dist': 2.5,
    'start_clearance': 0.10,     # m free around start / goal on top of robot_radius
                                 # (0.275 m, like our floor marks: 0.27 m from the walls)
    'n_obstacles': [0, 4],       # random discs per episode (min, max): exactly that many are placed ...
    'obstacle_density': None,    # ... or [min, max] discs per m^2 of free floor (for map lists)
    'obstacle_radius': [0.08, 0.25],   # [lo, hi] or a mix [[lo, hi, weight], ...]
    'obstacle_on_path': 0.0,     # chance that the FIRST obstacle is put between start and goal
    'obstacle_keep_away': 0.12,  # m min gap between a random obstacle and the robot at start / goal
    'require_reachable': True,   # draw again if obstacles cut the goal off from the start
    'reach_clearance': 0.20,     # m the robot center needs to squeeze through (radius + 2.5 cm)
    'safety_rule': True,         # core.apply_safety active (as on the robot)
    'rays_per_bin': 3,
    'scan_noise_std': 0.01,      # m
    'scan_dropout': 0.02,        # share of readings that come back as "no echo"
    'reward': {'progress': 10.0,     # per meter closer to the goal
               'goal': 10.0,
               'collision': -15.0,   # more than 40 s of time costs: crashing never pays
               'step': -0.02,        # time costs: fast drives get more reward
               'blocked': -0.05,     # per step with something closer than SAFE_DIST in front
               'turn': -0.01},       # per step at full turn rate
}


def merged(config):
    cfg = {**DEFAULTS, **(config or {})}
    cfg['reward'] = {**DEFAULTS['reward'], **(config or {}).get('reward', {})}
    return cfg


class NavEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, config=None):
        self.cfg = merged(config)
        maps = self.cfg['map'] if isinstance(self.cfg['map'], list) else [self.cfg['map']]
        self.base_maps = [GridMap.load(m) for m in maps]
        self.base_clear = [m.clearance() for m in self.base_maps]
        self.observation_space = gym.spaces.Box(-1.0, 1.0, (core.OBS_DIM,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        n = core.N_BINS * self.cfg['rays_per_bin']
        self.ray_angles = (np.arange(n) + 0.5) / n * 2.0 * math.pi - math.pi   # robot frame
        self.map = None

    # -- episode setup -------------------------------------------------------
    def _obstacle_radius(self, rng):
        spec = self.cfg['obstacle_radius']
        if not isinstance(spec[0], (list, tuple)):
            return float(rng.uniform(*spec))
        weights = np.array([w for _lo, _hi, w in spec], dtype=float)
        lo, hi, _w = spec[rng.choice(len(spec), p=weights / weights.sum())]
        return float(rng.uniform(lo, hi))

    def _n_obstacles(self, rng, free_area, at_least):
        if self.cfg['obstacle_density']:
            lo, hi = (int(round(d * free_area)) for d in self.cfg['obstacle_density'])
        else:
            lo, hi = self.cfg['n_obstacles']
        return max(int(rng.integers(lo, hi + 1)), at_least) if hi > 0 else 0

    def _reachable(self, sx, sy, gx, gy):
        """Is there a way from start to goal that is wide enough for the robot?"""
        cfg = self.cfg
        need = cfg['reach_clearance'] if cfg['safety_rule'] else cfg['robot_radius'] + 0.01
        regions, _ = label(self.map.clearance() >= need)
        return regions[self.map.to_cell(sx, sy)] == regions[self.map.to_cell(gx, gy)] != 0

    def _try_layout(self, rng, base, clear, with_obstacles, on_path):
        """One attempt: start, goal, obstacles. Returns None if it does not work out."""
        cfg, r = self.cfg, self.cfg['robot_radius']
        gap = cfg['obstacle_keep_away']
        rows, cols = np.nonzero(clear >= r + cfg['start_clearance'])
        if len(rows) == 0:
            raise RuntimeError(f"map {cfg['map']}: no free space for the robot")
        i = rng.integers(len(rows))
        sx, sy = (float(c) for c in base.to_world(rows[i], cols[i]))

        free_area = float((clear > 0).sum()) * base.resolution ** 2
        n_obst = self._n_obstacles(rng, free_area, 1 if on_path else 0) if with_obstacles else 0
        on_path = on_path and n_obst > 0
        min_d, orad_first = cfg['goal_min_dist'], None
        if on_path:                       # leave room for an object between start and goal
            orad_first = self._obstacle_radius(rng)
            min_d = max(min_d, 2.0 * (orad_first + r + gap) + 0.05)

        # goal: free, in range, straight line free (before the obstacles are added)
        d = np.hypot(*(np.array(base.to_world(rows, cols)) - [[sx], [sy]]))
        cand = np.nonzero((d >= min_d) & (d <= cfg['goal_max_dist']))[0]
        rng.shuffle(cand)
        goal = None
        for j in cand[:30]:
            gx, gy = (float(c) for c in base.to_world(rows[j], cols[j]))
            if base.segment_free(sx, sy, gx, gy, clear, r):
                goal = (gx, gy)
                break
        if goal is None:
            return None

        # Every obstacle must fit: not on the robot at start / goal, not into another obstacle.
        grid, obstacles = base.copy(), []
        orows, ocols = np.nonzero(clear >= 0.05)          # obstacles may stand close to walls

        def fits(ox, oy, orad):
            if min(math.hypot(ox - sx, oy - sy), math.hypot(ox - goal[0], oy - goal[1])) \
                    <= orad + r + gap:
                return False
            return all(math.hypot(ox - px, oy - py) > orad + prad + 0.03 for px, py, prad in obstacles)

        for k in range(n_obst):
            if k == 0 and on_path:
                orad = orad_first
                t = rng.uniform(0.35, 0.65)                # somewhere in the middle of the way
                side = rng.uniform(-0.12, 0.12)            # slightly left / right of the line
                dx, dy = goal[0] - sx, goal[1] - sy
                n = math.hypot(dx, dy)
                spot = (sx + t * dx - side * dy / n, sy + t * dy + side * dx / n)
                if not fits(*spot, orad):
                    return None
            else:
                orad = self._obstacle_radius(rng)
                for _ in range(40):
                    j = rng.integers(len(orows))
                    spot = tuple(float(c) for c in base.to_world(orows[j], ocols[j]))
                    if fits(*spot, orad):
                        break
                else:
                    return None
            grid.add_disc(*spot, orad)
            obstacles.append((float(spot[0]), float(spot[1]), orad))
        self.map = grid
        if cfg['require_reachable'] and obstacles and not self._reachable(sx, sy, *goal):
            return None
        return sx, sy, goal, obstacles

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        weights = np.array(self.cfg['map_weights'] or [1.0] * len(self.base_maps), dtype=float)
        self.map_index = int(rng.choice(len(self.base_maps), p=weights / weights.sum()))
        base, clear = self.base_maps[self.map_index], self.base_clear[self.map_index]
        on_path = rng.random() < self.cfg['obstacle_on_path']
        layout = None
        must_have = not self.cfg['obstacle_density'] and self.cfg['n_obstacles'][0] > 0
        for attempt in range(300):         # give up step by step: on-path object, then all objects
            layout = self._try_layout(rng, base, clear, with_obstacles=must_have or attempt < 250,
                                      on_path=on_path and attempt < 150)
            if layout is not None:
                break
        if layout is None:
            raise RuntimeError(f"map {self.cfg['map']}: could not place start and goal")
        sx, sy, self.goal, self.obstacles = layout

        self.clear = self.map.clearance()
        self.x, self.y = sx, sy
        self.yaw = float(rng.uniform(-math.pi, math.pi))
        self.v = self.w = 0.0
        self.steps = self.blocked_steps = 0
        self.blocked = False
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
        v_prev = self.v
        self.v, self.w = core.limit_accel(v_cmd, w_cmd, self.v, self.w, dt)
        self.blocked = False
        if cfg['safety_rule']:             # uses the scan the policy just saw, like the ROS node
            v_safe, self.blocked = core.apply_safety(self.v, self.bins)
            if self.blocked:               # the rule sends 0, the velocity smoother brakes to it
                self.v = max(v_safe, v_prev - core.DEC_V * dt)
        self.blocked_steps += self.blocked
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
            + rw['turn'] * abs(self.w) / core.W_MAX + rw['blocked'] * self.blocked
        self.prev_dist = dist
        obs = self._obs()

        collided, reached = self._collision(), dist < cfg['goal_tolerance']
        if collided:
            reward += rw['collision']
        elif reached:
            reward += rw['goal']
        truncated = self.steps >= cfg['max_steps']
        outcome = 'collision' if collided else 'goal' if reached else 'timeout' if truncated else None
        info = {'outcome': outcome} if outcome else {}
        return obs, float(reward), collided or reached, truncated and not (collided or reached), info
