"""Evaluate a policy in the simulator with fixed seeds (same episodes every time).

    python eval.py runs/arena_ppo_seed0/policy.npz
    python eval.py runs/.../policy.npz --map maps/my_map.yaml --plot eval.png
    python eval.py random        # baseline: random actions
    python eval.py heading       # baseline: turn to goal, drive, stop at obstacles

Uses the exported .npz with core.NumpyPolicy – exactly what runs on the robot.
"""

import argparse
import math
import os

import numpy as np

from rl_nav_sim import core
from rl_nav_sim.env import NavEnv

HERE = os.path.dirname(os.path.abspath(__file__))


def heading_policy(obs):
    """Hand-written baseline: turn towards the goal, drive if nothing is in front."""
    bins = obs[:core.N_BINS] * core.MAX_RANGE
    angle = math.atan2(obs[core.N_BINS + 1], obs[core.N_BINS + 2])
    front = bins[core.N_BINS // 2 - 2:core.N_BINS // 2 + 2].min()   # +-30 deg
    v = 1.0 if abs(angle) < 0.4 and front > 0.35 else -1.0
    return np.array([v, np.clip(2.0 * angle, -1, 1)])


def load(name):
    if name == 'random':
        rng = np.random.default_rng(0)
        return lambda obs: rng.uniform(-1, 1, 2)
    if name == 'heading':
        return heading_policy
    return core.NumpyPolicy(name)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('policy', help='policy.npz, "random" or "heading"')
    p.add_argument('--map', default='arena:4x4')
    p.add_argument('--episodes', type=int, default=100)
    p.add_argument('--seed', type=int, default=1000, help='first episode seed (not used in training)')
    p.add_argument('--obstacles', default='0,4', help='min,max random obstacles')
    p.add_argument('--plot', help='save trajectories of the first 20 episodes to this .png')
    args = p.parse_args()

    map_spec = args.map if args.map.startswith('arena') else os.path.join(os.getcwd(), args.map)
    env = NavEnv({'map': map_spec, 'n_obstacles': [int(s) for s in args.obstacles.split(',')]})
    policy = load(args.policy)
    results, episodes = [], []
    for ep in range(args.episodes):
        obs, _ = env.reset(seed=args.seed + ep)
        start = (env.x, env.y)
        done = False
        while not done:
            obs, _, term, trunc, info = env.step(policy(obs))
            done = term or trunc
        length = float(np.sum(np.hypot(*np.diff(np.array(env.path), axis=0).T)))
        results.append((info['outcome'], env.steps * env.cfg['dt'], length))
        if ep < 20:
            episodes.append((env.map.copy(), start, env.goal, np.array(env.path), info['outcome']))

    outcomes = [r[0] for r in results]
    ok = [r for r in results if r[0] == 'goal']
    print(f'{args.policy} on {args.map}, {args.episodes} episodes')
    for name in ('goal', 'collision', 'timeout'):
        print(f'  {name:9s} {outcomes.count(name) / len(outcomes):6.1%}')
    if ok:
        print(f'  successful drives: {np.mean([r[1] for r in ok]):.1f} s, '
              f'{np.mean([r[2] for r in ok]):.2f} m on average')

    if args.plot:
        plot(episodes, args.plot)


def plot(episodes, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    n = len(episodes)
    cols = min(5, n)
    fig, axes = plt.subplots((n + cols - 1) // cols, cols, figsize=(3 * cols, 3 * ((n + cols - 1) // cols)),
                             squeeze=False)
    colors = {'goal': 'tab:green', 'collision': 'tab:red', 'timeout': 'tab:orange'}
    for ax, (grid, start, goal, traj, outcome) in zip(axes.flat, episodes):
        ax.imshow(grid.cells, origin='lower', extent=grid.extent(), cmap='gray_r', vmin=0, vmax=2)
        ax.plot(traj[:, 0], traj[:, 1], color=colors[outcome], lw=1.5)
        ax.plot(*start, 'bo', ms=4)
        ax.plot(*goal, 'g*', ms=10)
        ax.set_title(outcome, fontsize=9)
        ax.set_xticks([])
        ax.set_yticks([])
    for ax in axes.flat[n:]:
        ax.axis('off')
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    print('wrote', path)


if __name__ == '__main__':
    main()
