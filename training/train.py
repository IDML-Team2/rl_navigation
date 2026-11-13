"""Train a PPO navigation policy in the 2D simulator.

    python train.py --config configs/gehege.yaml      # our enclosure, 0.34 m safety rule
    python train.py --config configs/gehege.yaml --seed 1     # run several seeds!
    python watch.py runs/gehege_ppo_seed0 --follow    # second terminal: watch it learn

Writes runs/<name>_seed<seed>/:
    progress.csv         success rate etc. on 100 fixed test drives, every eval_every steps
    checkpoints/policy_<steps>.npz   the policy at that moment (step 0 = untrained)
    policy.npz           final policy for the robot,  model.zip  for --init
    config.yaml          what was used,  tb_*/  TensorBoard logs
"""

import argparse
import csv
import os
import time

import yaml
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from export_policy import export
from rl_nav_sim import core
from rl_nav_sim.env import NavEnv
from rl_nav_sim.util import TRAINING_DIR, evaluate, map_paths

PROGRESS_FIELDS = ['steps', 'goal', 'collision', 'timeout', 'time', 'length', 'blocked', 'minutes']


class ProgressCallback(BaseCallback):
    """Every eval_every steps: save the policy as .npz and test it on fixed episodes."""

    def __init__(self, run_dir, env_cfg, eval_every, episodes):
        super().__init__()
        self.run_dir, self.eval_every, self.episodes = run_dir, eval_every, episodes
        self.env = NavEnv(env_cfg)
        self.next_eval, self.last_steps = 0, None
        self.start = time.time()
        os.makedirs(os.path.join(run_dir, 'checkpoints'), exist_ok=True)
        with open(os.path.join(run_dir, 'progress.csv'), 'w', newline='') as f:
            csv.writer(f).writerow(PROGRESS_FIELDS)

    def checkpoint(self):
        steps = self.model.num_timesteps
        if steps == self.last_steps:
            return
        self.last_steps = steps
        path = export(self.model, os.path.join(self.run_dir, 'checkpoints', f'policy_{steps:08d}.npz'))
        result = evaluate(core.NumpyPolicy(path), self.env, self.episodes)
        result.update(steps=steps, minutes=(time.time() - self.start) / 60.0)
        with open(os.path.join(self.run_dir, 'progress.csv'), 'a', newline='') as f:
            csv.writer(f).writerow([f'{result[k]:.4g}' for k in PROGRESS_FIELDS])
        print(f"== {steps:>9,} steps | goal {result['goal']:6.1%} | collision {result['collision']:6.1%} "
              f"| timeout {result['timeout']:6.1%} | {result['time']:5.1f} s per drive "
              f"| {result['minutes']:5.1f} min ==", flush=True)

    def _on_training_start(self):
        self.checkpoint()                       # the untrained policy
        self.next_eval = self.model.num_timesteps + self.eval_every

    def _on_step(self):
        if self.model.num_timesteps >= self.next_eval:
            self.checkpoint()
            self.next_eval += self.eval_every
        return True

    def _on_training_end(self):
        self.checkpoint()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--config', default=os.path.join(TRAINING_DIR, 'configs', 'default.yaml'))
    p.add_argument('--seed', type=int)
    p.add_argument('--timesteps', type=int, help='override total_timesteps (e.g. smoke test)')
    p.add_argument('--n-envs', type=int)
    p.add_argument('--init', help='start from this model.zip (fine-tuning)')
    args = p.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    for key, value in (('seed', args.seed), ('total_timesteps', args.timesteps),
                       ('n_envs', args.n_envs)):
        if value is not None:
            cfg[key] = value
    run_dir = os.path.join(TRAINING_DIR, 'runs', f"{cfg['name']}_seed{cfg['seed']}")
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, 'config.yaml'), 'w') as f:
        yaml.safe_dump(cfg, f)

    env_cfg = dict(cfg.get('env', {}))
    if 'map' in env_cfg:
        env_cfg['map'] = map_paths(env_cfg['map'])
    vec_cls = SubprocVecEnv if cfg['n_envs'] > 1 else None
    env = make_vec_env(NavEnv, n_envs=cfg['n_envs'], seed=cfg['seed'],
                       env_kwargs={'config': env_cfg}, vec_env_cls=vec_cls)

    if args.init:
        model = PPO.load(args.init, env=env, device='cpu', **{
            k: v for k, v in cfg['ppo'].items() if k != 'policy_kwargs'})
        model.tensorboard_log = run_dir
        # load() keeps the seed of the loaded model -> all --seed runs would be identical
        model.seed = cfg['seed']
        model.set_random_seed(cfg['seed'])
    else:
        model = PPO('MlpPolicy', env, seed=cfg['seed'], device='cpu',
                    tensorboard_log=run_dir, verbose=0, **cfg['ppo'])
    progress = ProgressCallback(run_dir, env_cfg, cfg.get('eval_every', 100_000),
                                cfg.get('eval_episodes', 100))
    model.learn(cfg['total_timesteps'], callback=progress, tb_log_name='tb',
                reset_num_timesteps=not args.init)
    model.save(os.path.join(run_dir, 'model.zip'))
    print('wrote', os.path.join(run_dir, 'model.zip'))
    print('wrote', export(model, os.path.join(run_dir, 'policy.npz')))
    env.close()


if __name__ == '__main__':
    main()
