"""The whole learning loop in the arm model, with a perfect human swapping the object (3 s each time).

  python run_sim_loop.py --episodes 100                  evaluate the policy, the hand-made rule and random pushes
  python run_sim_loop.py --finetune 400                  keep learning in the arm model (what the real run will do)
Needs mujoco, numpy and (for --finetune) torch."""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

import arm_world
from arm_world import ArmPushEnv

from rl import policy_np  # noqa: E402  (arm_world put console/ on the path)
from rl.baselines import heuristic_policy, random_policy  # noqa: E402
from rl.loop import run_episodes, summary  # noqa: E402
from rl.resetter import SimHuman  # noqa: E402


def show(name, recs):
    s = summary(recs)
    print(f"{name:16s} success {s['success']:.2f}  pushes {s['pushes']:.1f}  "
          f"{s['seconds_per_episode']:.0f} s/episode ({s['episodes_per_hour']:.0f}/hour)  {s['reasons']}")
    return s


def evaluate(args):
    pol = policy_np.load(args.policy)
    out = {}
    for name, ch in (("learned", lambda w, o: pol(o)), ("hand-made rule", lambda w, o: heuristic_policy(w, rng)),
                     ("random", lambda w, o: random_policy(w, rng))):
        world = ArmPushEnv(args.seed)
        t = time.time()
        out[name] = show(name, run_episodes(world, SimHuman(args.human_wait), ch, args.episodes))
        print(f"{'':16s} (wall time {time.time() - t:.0f} s for {args.episodes} episodes)")
    return out


def finetune(args):
    import torch
    from rl.train import SAC, Buffer, Actor, terminal
    from rl.push_env import PushEnv
    agent = SAC(args.seed)
    agent.actor.load_state_dict(torch.load(args.policy_pt))
    act = lambda o, det=False: agent.actor(torch.as_tensor(o).unsqueeze(0), det)[0][0].detach().numpy()
    # replay from the flat world, collected with the current policy (kept in the mix, half of every batch)
    sim, real = Buffer(60000), Buffer(20000)
    flat = PushEnv(args.seed + 5)
    o = flat.reset()
    for _ in range(20000):
        a = act(o)
        o2, r, d, info = flat.step(a)
        sim.add(o, a, r, o2, terminal(info))
        o = flat.reset() if d else o2
    # the critic starts empty: learn what the current policy is worth first, the policy held still
    for _ in range(3000):
        agent.update([sim], actor_update=False)
    world = ArmPushEnv(args.seed)
    human = SimHuman(args.human_wait)

    def learn(o, a, r, o2, info):
        real.add(o, a, r, o2, terminal(info))
        for _ in range(2):
            agent.update([sim, real])

    rng = np.random.default_rng(args.seed)
    block = 25
    for b in range(args.finetune // block):
        recs = run_episodes(world, human, lambda w, o: act(o), block, on_step=learn)
        show(f"episodes {b * block + 1}-{(b + 1) * block}", recs)
    torch.save(agent.actor.state_dict(), args.out)
    print("saved", args.out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument("--finetune", type=int, default=0, help="episodes of learning in the arm model")
    ap.add_argument("--human-wait", type=float, default=3.0, help="seconds the person takes to swap the object")
    ap.add_argument("--policy", default=os.path.expanduser("~/.config/roboarm/push_policy.npz"))
    ap.add_argument("--policy-pt", default=os.path.expanduser("~/.config/roboarm/push_policy.pt"))
    ap.add_argument("--out", default=os.path.expanduser("~/.config/roboarm/push_policy_arm.pt"))
    ap.add_argument("--seed", type=int, default=3)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed + 1)
    if args.finetune:
        finetune(args)
    else:
        evaluate(args)
