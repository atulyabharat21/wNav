#!/usr/bin/env python3
"""Train PPO and export the actor. Run inside the training venv, not ROS."""
import argparse
import os
import sys

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from wnav.env import WarehouseEnv  # noqa: E402


def export(model, path):
    layers = [m for m in model.policy.mlp_extractor.policy_net if hasattr(m, 'weight')]
    layers.append(model.policy.action_net)
    data = {}
    for i, m in enumerate(layers):
        data[f'W{i}'] = m.weight.detach().cpu().numpy().astype(np.float32)
        data[f'b{i}'] = m.bias.detach().cpu().numpy().astype(np.float32)
    np.savez(path, **data)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--steps', type=int, default=3_000_000)
    p.add_argument('--envs', type=int, default=8)
    p.add_argument('--map', default=os.path.join(ROOT, 'config/warehouse.yaml'))
    p.add_argument('--resume', action='store_true')
    a = p.parse_args()

    vec = SubprocVecEnv if a.envs > 1 and os.cpu_count() > 1 else DummyVecEnv
    env = make_vec_env(WarehouseEnv, n_envs=a.envs, env_kwargs={'map_file': a.map},
                       vec_env_cls=vec, seed=0)
    ckpt = os.path.join(ROOT, 'models/ppo_wnav.zip')
    if a.resume:
        model = PPO.load(ckpt, env=env, device='cpu')
    else:
        model = PPO('MlpPolicy', env, n_steps=8192 // a.envs, batch_size=256, n_epochs=8,
                    learning_rate=3e-4, gamma=0.99, gae_lambda=0.95, ent_coef=0.003,
                    policy_kwargs={'net_arch': [128, 128], 'log_std_init': -0.5},
                    device='cpu', verbose=1)
    chunk = 100_000
    done = 0
    while done < a.steps:
        model.learn(min(chunk, a.steps - done), reset_num_timesteps=False)
        done += chunk
        model.save(ckpt)
        export(model, os.path.join(ROOT, 'models/policy.npz'))
        print(f'saved after {model.num_timesteps} steps', flush=True)


if __name__ == '__main__':
    main()
