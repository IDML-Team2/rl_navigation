"""Quick checks (a few seconds):   cd training && python -m pytest tests"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rl_nav_sim import core  # noqa: E402
from rl_nav_sim.env import NavEnv  # noqa: E402

MAP = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'maps', 'my_map.yaml')


def test_env_api():
    from gymnasium.utils.env_checker import check_env
    for m in ('arena:4x4', MAP):
        check_env(NavEnv({'map': m}), skip_render_check=True)


def test_scan_bins():
    # one reading straight ahead (0 rad) at 1 m, one behind (pi) at 1.5 m
    bins = core.scan_to_bins([1.0, 1.5, np.inf], [0.0, np.pi, 1.0])
    assert bins[core.N_BINS // 2] == 1.0
    assert bins[0] == 1.5 or bins[-1] == 1.5
    assert (bins == core.MAX_RANGE).sum() == core.N_BINS - 2


def test_wall_ahead_seen():
    env = NavEnv({'map': 'arena:4x4', 'n_obstacles': [0, 0], 'scan_noise_std': 0, 'scan_dropout': 0})
    env.reset(seed=0)
    env.x, env.y, env.yaw = 0.0, 0.0, 0.0                 # center, facing +x; wall at x ~ 1.9
    bins = env._scan()
    assert abs(bins[core.N_BINS // 2] - 1.9) < 0.1


def test_export_matches_sb3(tmp_path):
    from stable_baselines3 import PPO
    from export_policy import export
    model = PPO('MlpPolicy', NavEnv(), n_steps=64, batch_size=64, device='cpu',
                policy_kwargs={'net_arch': [64, 64]})
    path = export(model, str(tmp_path / 'policy.npz'))
    policy = core.NumpyPolicy(path)
    obs = np.random.default_rng(0).uniform(-1, 1, (20, core.OBS_DIM)).astype(np.float32)
    sb3, _ = model.predict(obs, deterministic=True)
    assert np.allclose(policy(obs), sb3, atol=1e-5)


def test_gehege_config():
    """configs/gehege.yaml: map list, obstacle mix, always reachable, nothing too close at the start."""
    from rl_nav_sim.util import env_config
    cfg = env_config(os.path.join(os.path.dirname(MAP), '..', 'configs', 'gehege.yaml'))
    env = NavEnv(cfg)
    assert len(env.base_maps) == 2
    seen = set()
    for seed in range(60):
        env.reset(seed=seed)
        seen.add(env.map_index)
        assert env.bins.min() > env.cfg['robot_radius'] + 0.05
        n_cubes = sum(r < 0.05 for _x, _y, r in env.obstacles)
        assert 0 <= len(env.obstacles) - n_cubes <= 3 and n_cubes == 3
        assert env._reachable(env.x, env.y, *env.goal)
    assert seen == {0, 1}


def test_safety_rule():
    """Facing a wall closer than SAFE_DIST: full speed ahead does not move the robot."""
    env = NavEnv({'map': 'arena:4x4', 'n_obstacles': [0, 0], 'scan_noise_std': 0, 'scan_dropout': 0,
                  'robot_radius': 0.1, 'camera': False})
    env.reset(seed=0)
    env.x, env.y, env.yaw = 1.75, 0.0, 0.0                # wall at x ~ 1.9 -> 0.15 m ahead
    env.v = env.w = 0.0
    env._obs()
    for _ in range(20):
        _obs, _r, term, _trunc, _info = env.step(np.array([1.0, 0.0]))
    assert env.blocked and not term and abs(env.x - 1.75) < 1e-6
    v, blocked = core.apply_safety(0.1, np.full(core.N_BINS, 1.0))
    assert v == 0.1 and not blocked


def _quiet_env(**cfg):
    env = NavEnv({'map': 'arena:4x4', 'n_obstacles': [0, 0], 'scan_noise_std': 0, 'scan_dropout': 0,
                  'cam_noise_std': 0, 'cam_dropout': 0, 'camera': True, **cfg})
    env.reset(seed=0)
    env.x, env.y, env.yaw = 0.0, 0.0, 0.0
    return env


def _add_low_box(env, x, y, r):
    """An obstacle lower than the lidar plane: in the full map only."""
    env.map.add_disc(x, y, r)
    env.clear = env.map.clearance()


def test_camera_sees_low_obstacle_lidar_does_not():
    env = _quiet_env()
    _add_low_box(env, 1.0, 0.0, 0.1)                       # 0.9 m ahead, front face at x = 0.9
    bins = env._scan()
    ahead = core.N_BINS // 2
    assert env.lidar_bins[ahead] > 1.5                     # lidar: only the wall at 1.9 m
    assert abs(bins[ahead] - 0.9) < 0.06                   # camera: the low box


def test_camera_memory_after_turning_away():
    """The camera loses the box when the robot turns; the memory keeps it in the sectors."""
    env = _quiet_env()
    _add_low_box(env, 0.6, 0.0, 0.08)
    env._scan()
    env.yaw = np.pi / 2                                    # box now on the right, outside the view
    env.steps += 10                                        # 1 s later
    bins = env._scan()
    right = core.N_BINS // 2 - core.N_BINS // 4            # sector at -90 degrees
    assert env.lidar_bins[right] > 1.5
    assert bins[right] < 0.6 or bins[right - 1] < 0.6
    env.steps += int(core.CAM_MEMORY / env.cfg['dt']) + 5  # after CAM_MEMORY: forgotten
    bins = env._scan()
    assert min(bins[right], bins[right - 1]) > 1.5


def test_memory_clears_what_the_camera_sees_free():
    mem = core.CameraMemory()
    mem.update((0.0, 0.0, 0.0), 0.0, np.array([[1.0, 0.0]]))
    assert len(mem.xy) == 1
    mem.update((0.0, 0.0, 0.0), 0.1, np.zeros((0, 2)))     # camera looks there, sees nothing
    assert len(mem.xy) == 0


def test_camera_body_collides(monkeypatch):
    """A camera that sticks out: driving its front into the wall is a collision, the round body alone is not."""
    monkeypatch.setattr(core, 'CAM_FRONT', ((0.26, -0.04), (0.26, 0.0), (0.26, 0.04)))
    monkeypatch.setattr(core, 'CAM_STICKS_OUT', True)
    env = _quiet_env()
    env.x = 1.9 - 0.26 + 0.02                              # camera front 2 cm inside the wall (x = 1.9)
    assert 1.9 - env.x > env.cfg['robot_radius'] + 0.05    # the round body is far enough away
    assert env._collision()
    env.cfg['camera'] = False                              # without the camera: no collision
    assert not env._collision()


def test_our_camera_inside_body():
    """The team's D455 (x = 13 cm) sits inside the round body: no extra collision, no tip rule."""
    assert not core.CAM_STICKS_OUT and core.TIP_SAFE_DIST == 0.0
    env = _quiet_env()
    env.x = 1.9 - env.cfg['robot_radius'] - 0.06           # body 6 cm from the wall, facing it
    assert not env._collision()


def test_tip_rule():
    bins = np.full(core.N_BINS, 1.0)
    bins[core.N_BINS // 2] = 0.38                          # straight ahead, beyond SAFE_DIST
    assert core.apply_safety(0.1, bins, tip_dist=0.40) == (0.0, True)
    assert core.apply_safety(0.1, bins, tip_dist=0.0) == (0.1, False)


def test_old_policy_without_camera_still_loads(tmp_path):
    import json
    spec = {k: v for k, v in core.SPEC.items() if k not in core.SOFT_SPEC_KEYS}
    np.savez(tmp_path / 'p.npz', spec=json.dumps(spec), n_layers=1, activation='tanh',
             W0=np.zeros((2, core.OBS_DIM), np.float32), b0=np.zeros(2, np.float32))
    import warnings
    with warnings.catch_warnings(record=True):
        warnings.simplefilter('always')
        policy = core.NumpyPolicy(str(tmp_path / 'p.npz'))
    assert policy.warning and policy(np.zeros(core.OBS_DIM)).shape == (2,)


def test_cubes_only_camera_sees_them():
    """3 cm cubes: in the map with 1 cm cells, invisible to the lidar, seen by the cube detector up to CUBE_MAX_RANGE."""
    from rl_nav_sim.util import env_config
    cfg = env_config(os.path.join(os.path.dirname(MAP), '..', 'configs', 'gehege.yaml'))
    cfg.update({'n_obstacles': [0, 0], 'n_cubes': [1, 1], 'cube_on_path': 1.0,
                'scan_noise_std': 0, 'scan_dropout': 0, 'cam_noise_std': 0, 'cam_dropout': 0})
    env = NavEnv(cfg)
    env.reset(seed=3)
    (cx, cy, crad), = env.obstacles
    assert env.low == [True] and abs(crad - 0.017) < 0.001 and env.map.resolution == 0.01
    assert env.lidar_map.cells.sum() == env.base_maps[env.map_index].cells.sum()   # lidar: no cube
    # put the robot 0.8 m in front of the cube, looking at it
    env.x, env.y, env.yaw = cx - 0.8, cy, 0.0
    if env._collision():
        return
    env.memory.reset(); env.cube_memory.reset()
    bins = env._scan()
    ahead = core.N_BINS // 2
    assert abs(min(bins[ahead], bins[ahead - 1]) - (0.8 - crad)) < 0.05
    # 1.8 m away (camera ~1.67 m): beyond CUBE_MAX_RANGE -> not seen
    env.x = cx - 1.8
    env.memory.reset(); env.cube_memory.reset()
    env.steps += 100
    if not env._collision():
        bins = env._scan()
        assert min(bins[ahead], bins[ahead - 1]) > 1.7


def test_full_scan_does_not_erase_cubes():
    """The full camera scan looks over a flat cube; it must not clear the cube memory."""
    cubes = core.CameraMemory(max_range=core.CUBE_MAX_RANGE)
    full = core.CameraMemory()
    cubes.update((0.0, 0.0, 0.0), 0.0, np.array([[0.9, 0.0]]))
    full.update((0.0, 0.0, 0.0), 0.1, np.zeros((0, 2)))      # full scan: "free"
    cubes.update((0.0, 0.0, 0.0), 0.1, None)                 # no new detector frame
    assert len(cubes.xy) == 1
    cubes.update((0.0, 0.0, 0.0), 0.2, np.zeros((0, 2)))     # detector sees no cube there: gone
    assert len(cubes.xy) == 0
