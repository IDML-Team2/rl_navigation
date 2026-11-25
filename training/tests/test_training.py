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
        assert len(env.obstacles) == 2 and env._reachable(env.x, env.y, *env.goal)
    assert seen == {0, 1}


def test_safety_rule():
    """Facing a wall closer than SAFE_DIST: full speed ahead does not move the robot."""
    env = NavEnv({'map': 'arena:4x4', 'n_obstacles': [0, 0], 'scan_noise_std': 0, 'scan_dropout': 0,
                  'robot_radius': 0.1})
    env.reset(seed=0)
    env.x, env.y, env.yaw = 1.75, 0.0, 0.0                # wall at x ~ 1.9 -> 0.15 m ahead
    env.v = env.w = 0.0
    env._obs()
    for _ in range(20):
        _obs, _r, term, _trunc, _info = env.step(np.array([1.0, 0.0]))
    assert env.blocked and not term and abs(env.x - 1.75) < 1e-6
    v, blocked = core.apply_safety(0.1, np.full(core.N_BINS, 1.0))
    assert v == 0.1 and not blocked
