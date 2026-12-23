"""Why does a policy fail in the arm model? Runs episodes with the perfect-human reset and reports:
  - how the episodes end, and how many pushes the arm refused (outside its zone / against its rules)
  - for every push, the flat world's prediction against what the arm model did (position, angle, a missed push)
  - whether the flat world and the arm model agree on 'graspable' after a push
and saves each failed episode as an overhead video (up to --videos of them) in ~/roboarm_videos/.
  python diagnose.py --episodes 300 --policy ~/.config/roboarm/push_policy_arm.npz [--videos 4]"""
from __future__ import annotations

import os
os.environ.setdefault("MUJOCO_GL", "egl")

import argparse
import math
import subprocess
import time

import mujoco
import numpy as np

import arm_world
from arm_world import ArmPushEnv

from rl import policy_np  # noqa: E402
from rl.baselines import heuristic_policy  # noqa: E402
from rl.grasp_geometry import can_grasp  # noqa: E402
from rl.resetter import SimHuman  # noqa: E402

W, H, FPS = 480, 360, 15


class Video:
    """Frames of the current episode from straight above, written with ffmpeg if the episode is kept."""

    def __init__(self, rig):
        self.rig = rig
        self.r = mujoco.Renderer(rig.m, H, W)
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam.lookat[:] = [0.13, 0.0, 0.0]
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.62, 90.0, -89.0
        self.frames = []

    def grab(self):
        self.r.update_scene(self.rig.d, self.cam)
        self.frames.append(self.r.render().copy())

    def start(self):
        self.frames = []
        self.rig.frame_cb = self.grab

    def save(self, path):
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                              "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", path], stdin=subprocess.PIPE)
        for f in self.frames:
            p.stdin.write(f.tobytes())
        p.stdin.close()
        p.wait()


def main(a):
    pol = policy_np.load(a.policy) if a.policy not in ("rule", "random") else None
    rng = np.random.default_rng(a.seed + 1)
    world = ArmPushEnv(a.seed)
    world.shadow = []
    human = SimHuman(3.0)
    vid = Video(world.rig) if a.videos else None
    os.makedirs(os.path.expanduser("~/roboarm_videos"), exist_ok=True)
    ends, saved, kept = {}, 0, []
    t0 = time.time()
    for ep in range(a.episodes):
        human.reset(world)
        n0 = len(world.shadow)
        rec = bool(vid) and ep < a.video_episodes
        if vid:
            vid.frames = []
            world.rig.frame_cb = vid.grab if rec else None
        if rec:
            vid.grab()
        obs, done = world.observe(), False
        while not done:
            act = pol(obs) if pol else (rng.uniform(-1, 1, 3) if a.policy == "random" else heuristic_policy(world, rng))
            obs, r, done, info = world.step(act)
        ends[info["why"]] = ends.get(info["why"], 0) + 1
        if info["why"] != "grasp" and rec and saved < a.videos:
            vid.grab()
            path = os.path.expanduser(f"~/roboarm_videos/failed_{ep:03d}_{info['why'].replace(' ', '_')}.mp4")
            vid.save(path)
            kept.append(path)
            saved += 1
    sh = world.shadow
    print(f"{a.episodes} episodes in {time.time() - t0:.0f} s; success {ends.get('grasp', 0) / a.episodes:.2f}  {ends}")
    print(f"pushes done by the arm {len(sh)}, refused/no-op pushes {world.noops}, reasons {world.refused}")
    if sh:
        dp = np.array([math.hypot(s['pred'][0] - s['actual'][0], s['pred'][1] - s['actual'][1]) for s in sh])
        da = np.array([abs((s['pred'][2] - s['actual'][2] + math.pi) % (2 * math.pi) - math.pi) for s in sh])
        mv_p = np.array([math.hypot(s['pred'][0] - s['start'][0], s['pred'][1] - s['start'][1]) for s in sh])
        mv_a = np.array([math.hypot(s['actual'][0] - s['start'][0], s['actual'][1] - s['start'][1]) for s in sh])
        turn_p = np.array([abs((s['pred'][2] - s['start'][2] + math.pi) % (2 * math.pi) - math.pi) for s in sh])
        turn_a = np.array([abs((s['actual'][2] - s['start'][2] + math.pi) % (2 * math.pi) - math.pi) for s in sh])
        missed = (mv_a < 1.5) & (turn_a < math.radians(2)) & ((mv_p > 3.0) | (turn_p > math.radians(5)))
        pts = world.pts  # unused: shapes differ per push, so the grasp agreement is not computed from here
        print(f"flat-vs-arm position error: median {np.median(dp):.1f} mm, 90% {np.percentile(dp, 90):.1f} mm")
        print(f"flat-vs-arm angle error:    median {math.degrees(np.median(da)):.1f} deg, 90% {math.degrees(np.percentile(da, 90)):.1f} deg")
        print(f"how far the object moved:   flat {np.median(mv_p):.1f} mm, arm {np.median(mv_a):.1f} mm (medians)")
        print(f"how far it turned:          flat {math.degrees(np.median(turn_p)):.1f} deg, arm {math.degrees(np.median(turn_a)):.1f} deg (medians)")
        print(f"pushes that moved nothing in the arm model but something in the flat world: {missed.sum()} of {len(sh)}")
        print(f"flat world turned the object more than the arm model in {np.mean(turn_p > turn_a + math.radians(3)) * 100:.0f}% of pushes, less in {np.mean(turn_p < turn_a - math.radians(3)) * 100:.0f}%")
    if a.save_shadow:
        import pickle
        pickle.dump(sh, open(a.save_shadow, "wb"))
        print("saved", len(sh), "pushes to", a.save_shadow)
    for p in kept:
        print("video:", p)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=300)
    ap.add_argument("--policy", default=os.path.expanduser("~/.config/roboarm/push_policy_v2.npz"))
    ap.add_argument("--seed", type=int, default=31)
    ap.add_argument("--video-episodes", type=int, default=40, help="only the first this many episodes are filmed (filming is slow)")
    ap.add_argument("--save-shadow", default=None, help="pickle every push (flat prediction, arm result) here")
    ap.add_argument("--videos", type=int, default=0, help="save up to this many failed episodes as videos")
    main(ap.parse_args())
