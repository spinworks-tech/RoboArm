"""Videos of the best and worst episodes of a policy in the arm model, to see what is going on.
Pass 1 runs the episodes and picks some; pass 2 replays the same seed and films only the picked ones.
Each frame: from above (left) and from the side (right), the arm's reach zone (grey), the planned push (green),
and two yellow lines 22 mm apart across the closing direction of the fingers: the object fits the gripper when it
lies between them. A caption bar says what the object is, how wide it is across the fingers and what happened.
  python episode_videos.py --policy ~/.config/roboarm/push_policy_v4.npz --episodes 100 --seed 21"""
from __future__ import annotations

import os
os.environ.setdefault("MUJOCO_GL", "egl")

import argparse
import math
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import arm_world
from arm_world import ArmPushEnv

from rl import policy_np  # noqa: E402
from rl.push_env import PUSH_MAX, PUSH_MIN  # noqa: E402
from rl.grasp_geometry import GRIPPER_OPEN_MM, MARGIN_MM, R_MAX_MM, R_MIN_MM, AZ_MAX_DEG, closing_angle, width_along  # noqa: E402
from rl.resetter import SimHuman  # noqa: E402

W, H, FPS, BAR = 480, 360, 15, 44
ARM_ALPHA = 0.22
FONT = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
FONT_B = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 14)


def line(scene, p0, p1, width, rgba):
    if scene.ngeom >= scene.maxgeom:
        return
    g = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, np.asarray(p0, float), np.asarray(p1, float))
    scene.ngeom += 1


def xy(mm_x, mm_y, z=0.0015):
    return np.array([mm_x / 1000.0, mm_y / 1000.0, z])


class Filmer:
    def __init__(self, world):
        self.w, self.rig = world, world.rig
        self.r = mujoco.Renderer(self.rig.m, H, W)
        self.cams = []
        for az, el, dist in ((90.0, -89.0, 0.62), (150.0, -32.0, 0.55)):
            c = mujoco.MjvCamera()
            c.type = mujoco.mjtCamera.mjCAMERA_FREE
            c.lookat[:] = [0.13, 0.0, 0.01]
            c.distance, c.azimuth, c.elevation = dist, az, el
            self.cams.append(c)
        self.frames, self.caption, self.sub, self.show_push = [], "", "", True
        m = self.rig.m                                                  # see-through arm, so the box below stays visible
        for g in range(m.ngeom):
            if g != self.rig.boxg and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE:
                m.geom_matid[g] = -1
                m.geom_rgba[g, 3] = ARM_ALPHA
                if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) == "carico":
                    m.geom_rgba[g, 3] = 0.0                              # the model's payload marker: always hidden

    def start(self):
        self.frames = []
        self.rig.frame_cb = self.grab

    def grab(self, hold=1):
        d = self.rig.d
        mujoco.mj_forward(self.rig.m, d)
        views = []
        for cam in self.cams:
            self.r.update_scene(d, cam)
            sc = self.r.scene
            for sign in (-1, 1):                                        # the reach zone: two arcs and two edges
                pass
            for rad in (R_MIN_MM, R_MAX_MM):
                for k in range(28):
                    a0 = math.radians(-AZ_MAX_DEG + 2 * AZ_MAX_DEG * k / 28)
                    a1 = math.radians(-AZ_MAX_DEG + 2 * AZ_MAX_DEG * (k + 1) / 28)
                    line(sc, xy(rad * math.cos(a0), rad * math.sin(a0)), xy(rad * math.cos(a1), rad * math.sin(a1)), 0.0008, (0.4, 0.5, 0.6, 1))
            for sgn in (-1, 1):
                a = math.radians(sgn * AZ_MAX_DEG)
                line(sc, xy(R_MIN_MM * math.cos(a), R_MIN_MM * math.sin(a)), xy(R_MAX_MM * math.cos(a), R_MAX_MM * math.sin(a)), 0.0008, (0.4, 0.5, 0.6, 1))
            x, y, th, z = self.rig.box_pose()
            ca = closing_angle(x, y)
            u, v = np.array([math.cos(ca), math.sin(ca)]), np.array([-math.sin(ca), math.cos(ca)])
            c = np.array([x, y])
            half = (GRIPPER_OPEN_MM - MARGIN_MM) / 2.0
            for s in (-1, 1):
                line(sc, xy(*(c + s * half * u - 30 * v)), xy(*(c + s * half * u + 30 * v)), 0.0010, (1.0, 0.85, 0.1, 1))
            ct, st = math.cos(th), math.sin(th)                           # outline of the box, drawn at its top, always visible
            corners = [c + np.array([ct * px - st * py, st * px + ct * py]) for px, py in self.w.pts]
            zt = arm_world.P.BOX_H
            for i in range(len(corners)):
                line(sc, xy(*corners[i], zt + 0.0015), xy(*corners[(i + 1) % len(corners)], zt + 0.0015), 0.0013, (0.0, 1.0, 1.0, 1))
            if self.show_push and self.w.last_push is not None:
                w0, w1 = self.w.last_push
                line(sc, xy(*w0, 0.004), xy(*w1, 0.004), 0.0020, (0.1, 0.9, 0.2, 1))
            views.append(self.r.render().copy())
        img = Image.fromarray(np.hstack(views))
        canvas = Image.new("RGB", (img.width, img.height + BAR), (20, 20, 24))
        canvas.paste(img, (0, BAR))
        dr = ImageDraw.Draw(canvas)
        wid = width_along(self.w.pts, th, ca)
        fits = wid <= GRIPPER_OPEN_MM - MARGIN_MM
        dr.text((8, 4), self.caption, font=FONT_B, fill=(240, 240, 240))
        dr.text((8, 24), f"{self.sub}   width across the fingers {wid:.0f} mm: " + ("FITS" if fits else "too wide"), font=FONT,
                fill=(120, 230, 120) if fits else (240, 150, 100))
        arr = np.asarray(canvas)
        self.frames.extend([arr] * hold)

    def save(self, path):
        h, w = self.frames[0].shape[:2]
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r",
                              str(FPS), "-i", "-", "-pix_fmt", "yuv420p", "-crf", "23", path], stdin=subprocess.PIPE)
        for f in self.frames:
            p.stdin.write(f.tobytes())
        p.stdin.close()
        p.wait()


def run(args, film_eps=None):
    pol = policy_np.load(args.policy)
    world = ArmPushEnv(args.seed)
    human = SimHuman(3.0)
    film = Filmer(world) if film_eps else None
    out, log = [], {}
    for ep in range(args.episodes):
        human.reset(world)
        obs, done = world.observe(), False
        rec = film is not None and ep in film_eps
        w_mm, l_mm = world.box_size()
        r0 = math.hypot(world.x, world.y)
        notes = [f"object {w_mm:.0f} x {l_mm:.0f} mm, starts {r0:.0f} mm from the base"]
        if rec:
            film.start()
            film.caption, film.sub, film.show_push = f"episode {ep}: new {w_mm:.0f} x {l_mm:.0f} mm box (the person swaps it in)", "before the first push", False
            world.last_push = None
            film.grab(hold=22)
        k = 0
        while not done:
            a = pol(obs)
            if rec:
                film.caption, film.sub, film.show_push = f"episode {ep}: push {k + 1}", f"contact {a[0] * 180:+.0f} deg, turn {a[1] * 45:+.0f} deg, length {PUSH_MIN + (a[2] + 1) / 2 * (PUSH_MAX - PUSH_MIN):.0f} mm", True
            x0, y0 = world.x, world.y
            obs, r, done, info = world.step(a)
            k += 1
            ap_txt = ""
            if world.last_push is not None and info["why"] != "unreachable":
                ap = arm_world.approach(x0, y0, *world.last_push)
                ap_txt = (f"approach {ap['dir_deg']:+.0f} deg from outward, started {ap['side_mm']:+.0f} mm along the radial "
                          f"({'base side' if ap['side_mm'] < 0 else 'far side'}), arm azimuth {ap['az_deg']:+.0f} deg, ")
            notes.append(f"push {k}: contact {a[0] * 180:+.0f} deg, turn {a[1] * 45:+.0f} deg, length {PUSH_MIN + (a[2] + 1) / 2 * (PUSH_MAX - PUSH_MIN):.0f} mm, " + ap_txt + f"-> reward {r:+.2f}, "
                         f"object now at r={math.hypot(world.x, world.y):.0f} mm, gap {world.gap():+.1f} mm" + (", end: " + info["why"] if done else ""))
            if rec:
                film.show_push = False
                film.caption = f"episode {ep}: after push {k}"
                film.grab(hold=10)
        end = info["why"]
        if rec:
            film.caption = f"episode {ep}: " + {"grasp": "GRASP POSSIBLE - it fits between the fingers", "lost": "LOST - the object left the arm's zone",
                                                 "out of pushes": "OUT OF PUSHES - it never fitted"}.get(end, end)
            film.grab(hold=30)
            out.append((ep, end, k, film))
            log[ep] = notes
            path = os.path.join(args.out, f"{film_eps[ep]}_ep{ep:03d}_{end.replace(' ', '_')}_{k}pushes.mp4")
            film.save(path)
            print("video:", path)
            with open(path[:-4] + ".txt", "w") as f:
                f.write("\n".join(notes) + "\n")
        out.append(dict(ep=ep, why=end, pushes=k, size=(w_mm, l_mm), r0=r0)) if not rec else None
    return out


def pick(res, n_best=3, n_worst=4):
    wins = [r for r in res if r["why"] == "grasp"]
    best = sorted(wins, key=lambda r: -r["pushes"])[:2] + sorted(wins, key=lambda r: r["pushes"])[:1]
    lost = [r for r in res if r["why"] == "lost"]
    stuck = [r for r in res if r["why"] == "out of pushes"]
    worst = lost[:2] + stuck[:2]
    chosen = {}
    for i, r in enumerate(best):
        chosen.setdefault(r["ep"], "best" + ("_hard" if i < 2 else "_fast"))
    for r in worst:
        chosen.setdefault(r["ep"], "worst")
    return chosen


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=os.path.expanduser("~/.config/roboarm/push_policy_arm2_latest.npz"))
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument("--seed", type=int, default=77)
    ap.add_argument("--stats-only", action="store_true")
    ap.add_argument("--out", default=os.path.expanduser("~/roboarm_videos/arm2"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    res = run(a)
    for lo, hi in ((95, 125), (125, 150), (150, 176)):
        sub = [r for r in res if lo <= r["r0"] < hi]
        if sub:
            print(f"start {lo}-{hi} mm: {len(sub)} episodes, success {sum(r['why'] == 'grasp' for r in sub) / len(sub):.2f}, lost {sum(r['why'] == 'lost' for r in sub)}, out of pushes {sum(r['why'] == 'out of pushes' for r in sub)}")
    if a.stats_only:
        raise SystemExit
    print("pass 1:", {w: sum(1 for r in res if r["why"] == w) for w in ("grasp", "lost", "out of pushes")})
    chosen = pick(res)
    print("filming:", chosen)
    run(a, film_eps=chosen)
