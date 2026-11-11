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
    # one reading straight ahead (0 rad) at 1 m, one behind (pi) at 2 m
    bins = core.scan_to_bins([1.0, 2.0, np.inf], [0.0, np.pi, 1.0])
    assert bins[core.N_BINS // 2] == 1.0
    assert bins[0] == 2.0 or bins[-1] == 2.0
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
