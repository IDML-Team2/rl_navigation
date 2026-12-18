"""Fast 2D training world: Create3 (differential drive) + simulated lidar on a map.

One episode: random start pose, random goal, random round obstacles that are
NOT in the map (boxes, bottles, chair legs). The policy only sees what
core.build_obs() builds – exactly like on the robot.

Two sensors, like on the robot (core.py):
    lidar   360 degrees, sees walls and TALL obstacles only (one plane, 13.5 cm high)
    camera  core.CAM_FOV in front, from core.CAM_MIN_RANGE to core.CAM_MAX_RANGE, sees
            everything incl. LOW obstacles ('low_obstacle_share'); its points go through
            core.CameraMemory, exactly like in rl_controller.
    cubes   small cubes ('n_cubes', 'cube_size', e.g. 3 cm): far below the lidar plane, and
            only found by the cube detector up to core.CUBE_MAX_RANGE (it needs enough pixels).
            'resolution' must be fine enough for them (1 cm).
The policy gets the closest of both per sector.

Safety rule (core.apply_safety, also active on the robot): if a reading in front
(+-45 degrees) is closer than core.SAFE_DIST (0.28 m from the robot center), or
straight ahead closer than core.TIP_SAFE_DIST (the camera sticks out), the robot cannot
drive forward. It has to turn away to get on. As on the robot, it does not stop at
once: the velocity smoother brakes at core.DEC_V.

Collision: the round body (robot_radius) touches something, or - only if it sticks out
of the body - the front edge of the camera (core.CAM_FRONT).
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
    'camera': core.USE_CAMERA,   # RealSense on the robot: camera rays, memory, camera body
    'low_obstacle_share': 0.0,   # share of random obstacles LOWER than the lidar plane:
                                 # only the camera sees them
    'cam_rays': 175,             # rays across the field of view (0.5 degrees apart: a 3 cm
                                 # cube at 1.5 m is only 1.1 degrees wide)
    'resolution': None,          # m, refine the maps to this cell size (None = as loaded)
    'n_cubes': [0, 0],           # small cubes per episode (min, max): only the camera sees them
    'cube_size': 0.03,           # m, edge length (modelled as a disc of 0.57 x size radius)
    'cube_on_path': 0.0,         # chance that the first cube is put between start and goal
                                 # (detected up to core.CUBE_MAX_RANGE)
    'cam_noise_std': 0.01,       # m at 1 m distance; depth noise grows with distance^2
    'cam_dropout': 0.05,         # share of camera rays without depth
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
        if self.cfg['resolution']:
            self.base_maps = [m.refined(self.cfg['resolution']) for m in self.base_maps]
        self.base_clear = [m.clearance() for m in self.base_maps]
        self.observation_space = gym.spaces.Box(-1.0, 1.0, (core.OBS_DIM,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        n = core.N_BINS * self.cfg['rays_per_bin']
        self.ray_angles = (np.arange(n) + 0.5) / n * 2.0 * math.pi - math.pi   # robot frame
        m = self.cfg['cam_rays']
        self.cam_angles = (np.arange(m) + 0.5) / m * core.CAM_FOV - core.CAM_FOV / 2.0
        self.memory = core.CameraMemory()
        self.cube_memory = core.CameraMemory(max_range=core.CUBE_MAX_RANGE)
        self.map = self.lidar_map = None
        self.cam_points = np.zeros((0, 2))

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
        # grid: everything (collision); lidar_grid: only what the lidar plane hits;
        # cam_grid: everything but the cubes (those only the cube detector sees).
        grid, lidar_grid, cam_grid = base.copy(), base.copy(), base.copy()
        obstacles, low = [], []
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
            is_low = bool(cfg['camera'] and rng.random() < cfg['low_obstacle_share'])
            grid.add_disc(*spot, orad)
            cam_grid.add_disc(*spot, orad)
            if not is_low:
                lidar_grid.add_disc(*spot, orad)
            obstacles.append((float(spot[0]), float(spot[1]), orad))
            low.append(is_low)

        # Small cubes: in the collision map only (lidar never, only the cube detector)
        crad = 0.57 * cfg['cube_size']
        lo, hi = cfg['n_cubes']
        n_cubes = int(rng.integers(lo, hi + 1)) if (cfg['camera'] and hi > 0 and with_obstacles) else 0
        for k in range(n_cubes):
            for _ in range(40):
                if k == 0 and rng.random() < cfg['cube_on_path']:
                    t, side = rng.uniform(0.3, 0.7), rng.uniform(-0.1, 0.1)
                    dx, dy = goal[0] - sx, goal[1] - sy
                    n = math.hypot(dx, dy)
                    spot = (sx + t * dx - side * dy / n, sy + t * dy + side * dx / n)
                else:
                    j = rng.integers(len(orows))
                    spot = tuple(float(c) for c in base.to_world(orows[j], ocols[j]))
                if fits(*spot, crad):
                    break
            else:
                return None
            grid.add_disc(*spot, crad)
            obstacles.append((float(spot[0]), float(spot[1]), crad))
            low.append(True)
        self.map, self.lidar_map, self.cam_map = grid, lidar_grid, cam_grid
        if cfg['require_reachable'] and obstacles and not self._reachable(sx, sy, *goal):
            return None
        return sx, sy, goal, obstacles, low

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
        sx, sy, self.goal, self.obstacles, self.low = layout

        self.clear = self.map.clearance()
        self.x, self.y = sx, sy
        for _ in range(50):                # a heading where the camera does not touch anything
            self.yaw = float(rng.uniform(-math.pi, math.pi))
            if not self._collision():
                break
        self.v = self.w = 0.0
        self.memory.reset()
        self.cube_memory.reset()
        self.steps = self.blocked_steps = 0
        self.blocked = False
        self.path = [(self.x, self.y)]
        self.prev_dist = self._goal()[0]
        return self._obs(), {}

    # -- sensing -------------------------------------------------------------
    def _goal(self):
        return core.goal_in_robot_frame(self.x, self.y, self.yaw, *self.goal)

    def _cam_pos(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * core.CAM_X - s * core.CAM_Y, self.y + s * core.CAM_X + c * core.CAM_Y

    def _lidar_scan(self):
        ranges = self.lidar_map.raycast(self.x, self.y, self.ray_angles + self.yaw, core.MAX_RANGE)
        rng = self.np_random
        ranges = ranges + rng.normal(0.0, self.cfg['scan_noise_std'], ranges.shape)
        ranges[rng.random(ranges.shape) < self.cfg['scan_dropout']] = np.inf
        return core.scan_to_bins(ranges, self.ray_angles)

    def _camera_points(self):
        """What the camera sees now, in the robot frame:
        full scan (like /camera_scan): walls and objects, but not the flat cubes;
        cubes (like /cube_scan): only cube hits, only up to core.CUBE_MAX_RANGE."""
        cx, cy = self._cam_pos()
        angles = self.cam_angles + self.yaw
        full = self.cam_map.raycast(cx, cy, angles, core.CAM_MAX_RANGE)
        with_cubes = self.map.raycast(cx, cy, angles, min(core.CUBE_MAX_RANGE, core.CAM_MAX_RANGE))
        rng = self.np_random
        out = []
        for r, ok in ((full, np.ones(full.shape, bool)), (with_cubes, with_cubes < full - 0.005)):
            r = r + rng.normal(0.0, 1.0, r.shape) * self.cfg['cam_noise_std'] * np.minimum(r, 3.0) ** 2
            ok = ok & np.isfinite(r) & (r >= core.CAM_MIN_RANGE) & (rng.random(r.shape) >= self.cfg['cam_dropout'])
            a, d = self.cam_angles[ok], r[ok]
            out.append(np.column_stack([core.CAM_X + d * np.cos(a), core.CAM_Y + d * np.sin(a)]))
        return out

    def _scan(self):
        """Sectors the policy sees: lidar, and with the camera the closest of lidar, camera
        memory and cube memory (two memories, as in rl_controller)."""
        self.lidar_bins = self._lidar_scan()
        if not self.cfg['camera']:
            return self.lidar_bins
        pose, t = (self.x, self.y, self.yaw), self.steps * self.cfg['dt']
        full, cubes = self._camera_points()
        self.cam_points = np.vstack([full, cubes])
        self.memory.update(pose, t, full)
        self.cube_memory.update(pose, t, cubes)
        self.cam_bins = np.minimum(self.memory.bins(pose), self.cube_memory.bins(pose))
        return np.minimum(self.lidar_bins, self.cam_bins)

    def _obs(self):
        self.bins = self._scan()
        dist, angle = self._goal()
        return core.build_obs(self.bins, dist, angle, self.v, self.w)

    def _touches(self, x, y, radius):
        row, col = self.map.to_cell(x, y)
        if not (0 <= row < self.map.height and 0 <= col < self.map.width):
            return True
        return self.clear[row, col] < radius

    def _collision(self):
        if self._touches(self.x, self.y, self.cfg['robot_radius']):
            return True
        if not (self.cfg['camera'] and core.CAM_STICKS_OUT):
            return False
        return any(self._touches(px, py, 0.01) for px, py in self._to_world(core.CAM_FRONT))

    def _to_world(self, points):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + c * u - s * v, self.y + s * u + c * v) for u, v in points]

    # -- step ----------------------------------------------------------------
    def step(self, action):
        cfg, rw, dt = self.cfg, self.cfg['reward'], self.cfg['dt']
        v_cmd, w_cmd = core.action_to_cmd(action)
        v_prev = self.v
        self.v, self.w = core.limit_accel(v_cmd, w_cmd, self.v, self.w, dt)
        self.blocked = False
        if cfg['safety_rule']:             # uses the scan the policy just saw, like the ROS node
            v_safe, self.blocked = core.apply_safety(
                self.v, self.bins, tip_dist=core.TIP_SAFE_DIST if cfg['camera'] else 0.0)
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
