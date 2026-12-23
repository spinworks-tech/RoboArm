"""Run a trained push policy with numpy only (no torch): the console and the arm check use this.
    python3 -m rl.policy_np policy.pt policy.npz     (needs torch, once, to convert)"""
import sys

import numpy as np


def load(npz_path):
    w = np.load(npz_path)
    layers = [(w[f"W{i}"], w[f"b{i}"]) for i in range(3)]

    def policy_obs(obs):
        x = np.asarray(obs, np.float32)
        for i, (W, b) in enumerate(layers):
            x = W @ x + b
            if i < 2:
                x = np.maximum(x, 0.0)
        return np.tanh(x[:3])            # the first half of the output is the mean: deterministic action

    return policy_obs


def export(pt_path, npz_path):
    import torch
    sd = torch.load(pt_path, map_location="cpu")
    out = {}
    for i, k in enumerate((0, 2, 4)):
        out[f"W{i}"] = sd[f"net.{k}.weight"].numpy()
        out[f"b{i}"] = sd[f"net.{k}.bias"].numpy()
    np.savez(npz_path, **out)


if __name__ == "__main__":
    export(sys.argv[1], sys.argv[2])
