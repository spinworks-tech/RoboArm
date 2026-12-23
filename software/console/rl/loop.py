"""The learning loop, the same for the flat world, the arm-model world and (later) the real arm:
    reset (a person or the SO-ARM102 swaps the object; the arm rests) -> look -> push ... -> grasp or give up."""
import numpy as np

GRASP_S = 12.0     # lowering, closing, lifting, putting it in the bin
PARK_S = 2.0       # back to the resting pose after an episode that ended without a grasp


def run_episodes(world, resetter, choose, episodes, on_step=None):
    """choose(world, obs) -> action. on_step(obs, action, reward, next_obs, info) for learning.
    -> list of dicts: success, pushes, why, seconds (the world's clock)."""
    recs = []
    for _ in range(episodes):
        t0 = world.clock
        resetter.reset(world)
        obs, done, info = world.observe(), False, {"why": "", "success": False}
        while not done:
            a = choose(world, obs)
            o2, r, done, info = world.step(a)
            if on_step:
                on_step(obs, a, r, o2, info)
            obs = o2
        world.clock += GRASP_S if info["success"] else PARK_S
        recs.append(dict(success=bool(info["success"]), pushes=world.n, why=info["why"], seconds=world.clock - t0))
    return recs


def summary(recs):
    n = len(recs)
    wins = [r for r in recs if r["success"]]
    sec = float(np.mean([r["seconds"] for r in recs]))
    return dict(episodes=n, success=len(wins) / n, pushes=float(np.mean([r["pushes"] for r in wins])) if wins else float("nan"),
                seconds_per_episode=sec, episodes_per_hour=3600.0 / sec,
                reasons={w: sum(1 for r in recs if r["why"] == w) for w in sorted({r["why"] for r in recs})})
