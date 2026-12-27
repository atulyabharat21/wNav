"""Numpy inference for the exported actor, so robots need no PyTorch."""
import numpy as np


class NumpyPolicy:
    def __init__(self, path):
        d = np.load(path)
        n = len([k for k in d.files if k.startswith('W')])
        self.layers = [(d[f'W{i}'], d[f'b{i}']) for i in range(n)]

    def __call__(self, obs):
        x = obs
        for W, b in self.layers[:-1]:
            x = np.tanh(W @ x + b)
        W, b = self.layers[-1]
        return np.clip(W @ x + b, -1.0, 1.0)
