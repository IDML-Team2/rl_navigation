"""Evaluate a policy in the simulator with fixed seeds (same episodes every time).

    python eval.py runs/arena_ppo_seed0/policy.npz
    python eval.py runs/.../policy.npz --map maps/my_map.yaml --plot eval.png
    python eval.py random        # baseline: random actions
    python eval.py heading       # baseline: turn to goal, drive, stop at obstacles
    python eval.py runs/gehege_ppo_seed0/policy.npz --config configs/gehege.yaml --plot eval.png

Uses the exported .npz with core.NumpyPolicy – exactly what runs on the robot.
"""

import argparse
import os

import numpy as np

from rl_nav_sim.env import NavEnv
from rl_nav_sim.util import OUTCOMES, env_config, load_policy, run_episode

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('policy', help='policy.npz, "random" or "heading"')
    p.add_argument('--config', help='use the env settings of this training config (map, obstacles, ...)')
    p.add_argument('--map', help='default: arena:4x4, or the map(s) from --config')
    p.add_argument('--episodes', type=int, default=100)
    p.add_argument('--seed', type=int, default=1000, help='first episode seed (not used in training)')
    p.add_argument('--obstacles', help='min,max random obstacles (overrides the config)')
    p.add_argument('--plot', help='save trajectories of the first 20 episodes to this .png')
    args = p.parse_args()

    map_spec = args.map
    if map_spec and not map_spec.startswith('arena'):
        map_spec = os.path.abspath(map_spec)
    env_cfg = env_config(args.config, map_spec)
    if args.obstacles:
        env_cfg['n_obstacles'] = [int(s) for s in args.obstacles.split(',')]
        env_cfg['obstacle_density'] = None
    env = NavEnv(env_cfg)
    policy = load_policy(args.policy)
    results, episodes = [], []
    for ep in range(args.episodes):
        r = run_episode(env, policy, args.seed + ep)
        results.append(r)
        if ep < 20:
            episodes.append((env.map.copy(), env.path[0], env.goal, np.array(env.path), r['outcome']))

    ok = [r for r in results if r['outcome'] == 'goal']
    print(f"{args.policy} on {env_cfg['map']}, {args.episodes} episodes")
    for name in OUTCOMES:
        print(f"  {name:9s} {sum(r['outcome'] == name for r in results) / len(results):6.1%}")
    if ok:
        print(f"  successful drives: {np.mean([r['time'] for r in ok]):.1f} s, "
              f"{np.mean([r['length'] for r in ok]):.2f} m on average")
    print(f"  blocked by the safety rule: {np.mean([r['blocked'] for r in results]):.1f} s per drive")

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
