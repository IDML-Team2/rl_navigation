"""Train a PPO navigation policy in the 2D simulator.

    python train.py                                   # configs/default.yaml
    python train.py --config configs/my_map.yaml --init runs/arena_ppo_seed0/model.zip
    python train.py --seed 1                          # run several seeds!
    tensorboard --logdir runs                         # watch the curves

Writes runs/<name>_seed<seed>/: model.zip, policy.npz (for the robot),
config.yaml (what was used), checkpoints/, TensorBoard logs.
"""

import argparse
import os

import yaml
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from export_policy import export
from rl_nav_sim.env import NavEnv

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--config', default=os.path.join(HERE, 'configs', 'default.yaml'))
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
    run_dir = os.path.join(HERE, 'runs', f"{cfg['name']}_seed{cfg['seed']}")
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, 'config.yaml'), 'w') as f:
        yaml.safe_dump(cfg, f)

    env_cfg = dict(cfg.get('env', {}))
    if 'map' in env_cfg and not env_cfg['map'].startswith('arena'):
        env_cfg['map'] = os.path.join(HERE, env_cfg['map'])
    vec_cls = SubprocVecEnv if cfg['n_envs'] > 1 else None
    env = make_vec_env(NavEnv, n_envs=cfg['n_envs'], seed=cfg['seed'],
                       env_kwargs={'config': env_cfg}, vec_env_cls=vec_cls)

    if args.init:
        model = PPO.load(args.init, env=env, device='cpu', **{
            k: v for k, v in cfg['ppo'].items() if k != 'policy_kwargs'})
        model.tensorboard_log = run_dir
    else:
        model = PPO('MlpPolicy', env, seed=cfg['seed'], device='cpu',
                    tensorboard_log=run_dir, verbose=1, **cfg['ppo'])
    checkpoints = CheckpointCallback(max(100_000 // cfg['n_envs'], 1),
                                     os.path.join(run_dir, 'checkpoints'))
    model.learn(cfg['total_timesteps'], callback=checkpoints, tb_log_name='tb',
                reset_num_timesteps=not args.init)
    model.save(os.path.join(run_dir, 'model.zip'))
    print('wrote', os.path.join(run_dir, 'model.zip'))
    print('wrote', export(model, os.path.join(run_dir, 'policy.npz')))
    env.close()


if __name__ == '__main__':
    main()
