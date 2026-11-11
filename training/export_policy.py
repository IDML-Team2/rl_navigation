"""SB3 PPO model.zip -> policy.npz that the ROS node runs with numpy only.

    python export_policy.py runs/arena_ppo_seed0/model.zip            # -> .../policy.npz
    python export_policy.py runs/.../model.zip -o ../imdl_nav_ws/src/imdl_rl_nav/policies/policy.npz
"""

import argparse
import json
import os

import numpy as np
import torch

from rl_nav_sim import core


def export(model, out_path):
    policy = model.policy
    linears = [m for m in policy.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)]
    acts = {type(m).__name__ for m in policy.mlp_extractor.policy_net
            if not isinstance(m, torch.nn.Linear)}
    activation = {'Tanh': 'tanh', 'ReLU': 'relu'}[acts.pop()] if acts else 'tanh'
    linears.append(policy.action_net)
    arrays = {}
    for i, layer in enumerate(linears):
        arrays[f'W{i}'] = layer.weight.detach().cpu().numpy().astype(np.float32)
        arrays[f'b{i}'] = layer.bias.detach().cpu().numpy().astype(np.float32)
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    np.savez(out_path, n_layers=len(linears), activation=activation,
             spec=json.dumps(core.SPEC), **arrays)
    return out_path


def main():
    from stable_baselines3 import PPO
    p = argparse.ArgumentParser()
    p.add_argument('model')
    p.add_argument('-o', '--out', help='default: policy.npz next to the model')
    args = p.parse_args()
    out = args.out or os.path.join(os.path.dirname(os.path.abspath(args.model)), 'policy.npz')
    print('wrote', export(PPO.load(args.model, device='cpu'), out))


if __name__ == '__main__':
    main()
