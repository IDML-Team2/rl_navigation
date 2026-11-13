"""Shared by train.py, eval.py and watch.py: config loading, policies, evaluation."""

import math
import os

import numpy as np
import yaml

from rl_nav_sim import core
from rl_nav_sim.env import NavEnv

TRAINING_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUTCOMES = ('goal', 'collision', 'timeout')


def map_paths(spec):
    """Map spec(s) from a config -> absolute paths (arena:WxH stays as it is)."""
    if isinstance(spec, list):
        return [map_paths(m) for m in spec]
    if spec.startswith('arena') or os.path.isabs(spec):
        return spec
    return os.path.join(TRAINING_DIR, spec)


def env_config(config_file=None, map_spec=None):
    """The 'env' part of a training config, ready for NavEnv."""
    cfg = {}
    if config_file:
        with open(config_file) as f:
            cfg = dict(yaml.safe_load(f).get('env', {}))
    if map_spec:
        cfg['map'] = map_spec
        cfg.pop('map_weights', None)
    cfg['map'] = map_paths(cfg.get('map', 'arena:4x4'))
    return cfg


def heading_policy(obs):
    """Hand-written baseline: turn towards the goal, drive if nothing is in front."""
    bins = obs[:core.N_BINS] * core.MAX_RANGE
    angle = math.atan2(obs[core.N_BINS + 1], obs[core.N_BINS + 2])
    v = 1.0 if abs(angle) < 0.4 and core.front_min(bins) > core.SAFE_DIST + 0.05 else -1.0
    return np.array([v, np.clip(2.0 * angle, -1, 1)])


def load_policy(name):
    """'random', 'heading' or a policy .npz -> function obs -> action."""
    if name == 'random':
        rng = np.random.default_rng(0)
        return lambda obs: rng.uniform(-1, 1, 2)
    if name == 'heading':
        return heading_policy
    return core.NumpyPolicy(name)


def run_episode(env, policy, seed):
    obs, _ = env.reset(seed=seed)
    done, info = False, {}
    while not done:
        obs, _, term, trunc, info = env.step(policy(obs))
        done = term or trunc
    length = float(np.sum(np.hypot(*np.diff(np.array(env.path), axis=0).T)))
    return {'outcome': info['outcome'], 'time': env.steps * env.cfg['dt'], 'length': length,
            'blocked': env.blocked_steps * env.cfg['dt']}


def evaluate(policy, env, episodes=100, seed=100000):
    """Fixed seeds -> the same episodes every time. Returns shares and averages."""
    results = [run_episode(env, policy, seed + ep) for ep in range(episodes)]
    out = {name: sum(r['outcome'] == name for r in results) / episodes for name in OUTCOMES}
    ok = [r for r in results if r['outcome'] == 'goal']
    out['time'] = float(np.mean([r['time'] for r in ok])) if ok else float('nan')
    out['length'] = float(np.mean([r['length'] for r in ok])) if ok else float('nan')
    out['blocked'] = float(np.mean([r['blocked'] for r in results]))
    return out
