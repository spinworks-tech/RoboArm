"""Run a trained push policy with numpy only (no torch): the console and the arm check use this.
    python3 -m rl.policy_np policy.pt policy.npz     (needs torch, once, to convert)"""
import sys

import numpy as np


def forward(layers, obs):
    """-> (mean, log std) of the pre-tanh action."""
    x = np.asarray(obs, np.float32)
    for i, (W, b) in enumerate(layers):
        x = W @ x + b
        if i < 2:
            x = np.maximum(x, 0.0)
    return x[:3], np.clip(x[3:], -5.0, 1.5)


def sample(layers, obs, rng):
    mu, ls = forward(layers, obs)
    return np.tanh(mu + rng.normal(size=3) * np.exp(ls))


def layers_of(actor):
    """The (W, b) pairs of a torch Actor, as numpy, for the workers."""
    net = actor.net
    return [(net[k].weight.detach().numpy().copy(), net[k].bias.detach().numpy().copy()) for k in (0, 2, 4)]


def load(npz_path):
    w = np.load(npz_path)
    layers = [(w[f"W{i}"], w[f"b{i}"]) for i in range(3)]
    return lambda obs: np.tanh(forward(layers, obs)[0])      # the mean: the deterministic action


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
