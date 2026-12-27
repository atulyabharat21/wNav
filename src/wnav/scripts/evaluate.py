#!/usr/bin/env python3
"""Score a controller on fixed seeds: success, collision, pace, route."""
import argparse
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from wnav import common as C  # noqa: E402
from wnav.env import WarehouseEnv  # noqa: E402
from wnav.policy import NumpyPolicy  # noqa: E402


def run(mode, episodes, boxes, safety, model):
    env = WarehouseEnv(os.path.join(ROOT, 'config/warehouse.yaml'),
                       max_boxes=boxes, safety=safety)
    policy = NumpyPolicy(model) if mode == 'policy' else None
    res = []
    for ep in range(episodes):
        obs, _ = env.reset(seed=10_000 + ep)
        done = False
        while not done:
            if policy:
                act = policy(obs)
            else:
                v, w = C.pursuit(env.pose, env.target)
                act = np.array([2 * v / C.V_MAX - 1, w / C.W_MAX])
            obs, _, term, trunc, info = env.step(act)
            done = term or trunc
        res.append(info)
    ok = [r for r in res if r['success']]
    mean = lambda k: np.mean([r[k] for r in ok]) if ok else float('nan')
    print(f'{mode:8s} boxes<={boxes} safety={safety!s:5s} '
          f'success={len(ok) / episodes:6.1%} '
          f'collision={np.mean([r["collision"] for r in res]):6.1%} '
          f'time={mean("time"):5.1f}s path_ratio={mean("ratio"):.2f} '
          f'min_clear={mean("min_clear"):.2f}m')


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--episodes', type=int, default=200)
    p.add_argument('--model', default=os.path.join(ROOT, 'models/policy.npz'))
    a = p.parse_args()
    for boxes in (0, 3):
        for mode, safety in (('pursuit', True), ('policy', False), ('policy', True)):
            if mode == 'policy' and not os.path.exists(a.model):
                continue
            run(mode, a.episodes, boxes, safety, a.model)
