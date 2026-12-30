"""Does the arm model ever throw the object? For every push, compare how far the object moved with how far the pusher went,
and for the suspicious ones (object moved > push length + 20 mm) print the moment of top speed: what touched the object, how
deep the overlap was, where the tip was.   python kick_diag.py --policy P.npz --episodes 100 --seed 77"""
import argparse
import math
import os

import mujoco
import numpy as np

from arm_world import ArmPushEnv
from rl import policy_np
from rl.resetter import SimHuman


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument("--seed", type=int, default=77)
    ap.add_argument("--no-clear", action="store_true", help="the old model, without the clearance rule")
    a = ap.parse_args()
    pol = policy_np.load(a.policy)
    world = ArmPushEnv(a.seed)
    world.clear_check = not a.no_clear
    human = SimHuman(3.0)
    rig, m, d = world.rig, world.rig.m, world.rig.d
    dof = m.body("box").dofadr[0]
    rig.frame_every = 1
    rec = []

    def cb():
        v = float(np.linalg.norm(d.qvel[dof:dof + 2])) * 1000.0                      # mm/s
        cons = []
        for c in d.contact[:d.ncon]:
            if rig.boxg in (c.geom1, c.geom2):
                o = c.geom2 if c.geom1 == rig.boxg else c.geom1
                cons.append((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, o) or f"geom{o}", float(c.dist) * 1000.0))
        rec.append((d.time, v, d.site_xpos[rig.tcp] * 1000.0, cons, d.qpos[rig.boxq:rig.boxq + 3] * 1000.0))

    rig.frame_cb = cb
    ratios, flagged, n, wins = [], 0, 0, []
    for ep in range(a.episodes):
        human.reset(world)
        obs, done, k = world.observe(), False, 0
        while not done:
            act = pol(obs)
            x0, y0 = world.x, world.y
            rec.clear()
            obs, r, done, info = world.step(act)
            k += 1
            if done:
                wins.append(info["success"])
            if world.last_push is None or info["why"] == "unreachable":
                continue
            w0, w1 = world.last_push
            L = float(np.hypot(*(w1 - w0)))
            disp = math.hypot(world.x - x0, world.y - y0)
            n += 1
            ratios.append(disp / max(L, 1.0))
            if disp > L + 20.0 or (ep == 35 and k == 1):
                flagged += 1
                i = int(np.argmax([r_[1] for r_ in rec]))
                t, v, tip, cons, bp = rec[i]
                print(f"ep {ep} push {k}: pusher went {L:.0f} mm, object moved {disp:.0f} mm; top speed {v:.0f} mm/s at t={t:.2f} s (push lasts {rec[-1][0] - rec[0][0]:.1f} s), "
                      f"tip at z={tip[2]:.0f} mm, box z={bp[2]:.1f}; touching: {[(c[0], round(c[1], 2)) for c in rec[i][3]]}", flush=True)
                if flagged <= 3:
                    for j in range(max(0, i - 40), min(len(rec), i + 5), 5):
                        tt, vv, tp, cc, bb = rec[j]
                        print(f"     t={tt:.3f} speed {vv:6.0f} mm/s  tip z {tp[2]:5.1f}  box z {bb[2]:5.1f}  contacts {[(c[0][:14], round(c[1], 2)) for c in cc]}")
    ratios = np.array(ratios)
    print(f"success {sum(1 for e in wins if e) / len(wins):.2f} over {len(wins)} episodes; refused pushes (noops) {world.noops}, reasons {world.refused}")
    print(f"{n} pushes; moved/length: median {np.median(ratios):.2f}, 90% {np.percentile(ratios, 90):.2f}, max {ratios.max():.2f}; flagged {flagged}")


if __name__ == "__main__":
    main()
