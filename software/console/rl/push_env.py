"""A fast planar pushing world: one convex object on the table, a round pusher (the gripper tip), and the
question "can the gripper close on it yet?" (grasp_geometry.py). Quasi-static pushing (no inertia: the object
moves only while the pusher presses), numpy only, no dependencies. Lengths in mm, angles in radians.

One env step = one push primitive:  action a in [-1, 1]^3
  a0  where on the outline: the angle of the ray from the object's middle (a0 * pi, in the object's frame)
  a1  push direction: the inward normal turned by a1 * 45 degrees
  a2  push length: 10 .. 40 mm
The tip goes down just outside the object at that point, pushes, lifts; then the camera looks again.
"""
import math

import numpy as np

from .grasp_geometry import GRIPPER_OPEN_MM, can_grasp, closing_angle, grasp_gap, in_reach

PUSHER_R = 6.0              # radius of the tip that touches the object
STEP_MM = 1.5               # the pusher is moved in steps this long
PUSH_MIN, PUSH_MAX = 10.0, 40.0
CONE = math.radians(45.0)
MAX_PUSHES = 8
OBS_RAYS = 16
OBS_DIM = 4 + OBS_RAYS + 6
R_GONE = (60.0, 215.0)      # an object whose middle is outside this ring is lost for good


def _rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def make_shape(rng: np.random.Generator, kind: str = None, opening: float = GRIPPER_OPEN_MM, long_max: float = 62.0):
    """A convex polygon around its centroid. Every shape has a width that fits the fingers in some
    orientation (min width <= opening - 5), and most are too wide in the others."""
    kind = kind or rng.choice(["box", "box", "box", "ellipse", "triangle", "rhombus"])
    fit = opening - 5.0
    if kind == "box":
        w = rng.uniform(12.0, fit - 1.0)
        l = rng.uniform(w + 6.0, long_max)
        pts = np.array([[-l / 2, -w / 2], [l / 2, -w / 2], [l / 2, w / 2], [-l / 2, w / 2]])
    elif kind == "ellipse":
        b = rng.uniform(7.0, fit / 2 - 0.5)
        a = rng.uniform(b + 4.0, long_max / 2 + 1.0)
        t = np.linspace(0, 2 * math.pi, 20, endpoint=False)
        pts = np.stack([a * np.cos(t), b * np.sin(t)], 1)
    elif kind == "triangle":
        h = rng.uniform(12.0, fit - 1.0)       # height of the base's apex
        l = rng.uniform(h + 6.0, long_max - 2.0)
        pts = np.array([[-l / 2, -h / 2], [l / 2, -h / 2], [0.0, h / 2]])
    else:
        a = rng.uniform(22.0, 32.0)
        b = rng.uniform(6.0, fit / 2 - 0.5)
        pts = np.array([[a, 0.0], [0.0, b], [-a, 0.0], [0.0, -b]])
    # centroid of the area, so rotation turns about it
    x, y = pts[:, 0], pts[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cr = x * y1 - x1 * y
    A = cr.sum() / 2
    cx, cy = ((x + x1) * cr).sum() / (6 * A), ((y + y1) * cr).sum() / (6 * A)
    pts = pts - np.array([cx, cy])
    if A < 0:
        pts = pts[::-1]
    return kind, pts


def _gyration(pts):
    """Radius of gyration (mm) of the polygon's area about its centroid."""
    x, y = pts[:, 0], pts[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cr = x * y1 - x1 * y
    A = cr.sum() / 2
    I = ((x * x + x * x1 + x1 * x1 + y * y + y * y1 + y1 * y1) * cr).sum() / 12
    return math.sqrt(abs(I / A))


def _ray_hit(pts, ang):
    """Distance from the centroid to the outline along the angle ang (object frame; the centroid is inside)."""
    u = np.array([math.cos(ang), math.sin(ang)])
    v0 = pts
    e = np.roll(pts, -1, axis=0) - pts
    ue = u[0] * e[:, 1] - u[1] * e[:, 0]                       # u x e
    ue = np.where(np.abs(ue) < 1e-12, 1e-12, ue)
    t = (v0[:, 0] * e[:, 1] - v0[:, 1] * e[:, 0]) / ue         # (v0 x e) / (u x e)
    s = (v0[:, 0] * u[1] - v0[:, 1] * u[0]) / ue               # (v0 x u) / (u x e)
    ok = (t > 0) & (s >= -1e-9) & (s <= 1 + 1e-9)
    return float(t[ok].max()) if ok.any() else float(np.abs(pts).max())


def _closest(pts, p):
    """Signed distance from p to the convex outline (negative inside), the nearest outline point, and the
    outward normal there. All in the object's frame."""
    v0, v1 = pts, np.roll(pts, -1, axis=0)
    e = v1 - v0
    ln2 = (e * e).sum(1)
    n = np.stack([e[:, 1], -e[:, 0]], 1) / np.sqrt(ln2)[:, None]       # outward for a CCW polygon
    s = ((p - v0) * n).sum(1)
    if s.max() <= 0.0:                                                 # inside: nearest edge
        i = int(s.argmax())
        return float(s[i]), p - s[i] * n[i], n[i]
    t = np.clip(((p - v0) * e).sum(1) / ln2, 0.0, 1.0)
    q = v0 + t[:, None] * e
    d = np.sqrt(((p - q) ** 2).sum(1))
    i = int(d.argmin())
    c = q[i]
    nn = (p - c) / max(d[i], 1e-9)
    return float(d[i]), c, nn


class PushEnv:
    def __init__(self, seed=None, opening=GRIPPER_OPEN_MM, kinds=None, obs_noise=True, mu_range=(0.1, 0.7),
                 rho_range=(0.8, 1.2), noise=(1.5, 0.04), long_max=62.0):
        self.rng = np.random.default_rng(seed)
        self.opening = opening
        self.kinds = kinds
        self.obs_noise = obs_noise
        self.clock = 0.0                  # seconds the real arm would have spent (only the arm-model world counts)
        self.mu_range, self.rho_range, self.noise, self.long_max = mu_range, rho_range, noise, long_max
        self.reset()

    # ----- state -----
    def reset(self, kind=None):
        rng = self.rng
        self.kind, self.pts = make_shape(rng, kind or (rng.choice(self.kinds) if self.kinds else None), self.opening, self.long_max)
        self.rho = _gyration(self.pts) * rng.uniform(*self.rho_range)
        self.mu = rng.uniform(*self.mu_range)
        self.rays = np.array([_ray_hit(self.pts, 2 * math.pi * k / OBS_RAYS) for k in range(OBS_RAYS)])
        for _ in range(50):
            r, az = rng.uniform(95.0, 175.0), rng.uniform(-45.0, 45.0) * math.pi / 180
            self.x, self.y, self.th = r * math.cos(az), r * math.sin(az), rng.uniform(-math.pi, math.pi)
            if not self.graspable():
                break
        self.n = 0
        return self.observe()

    def graspable(self):
        return can_grasp(self.pts, self.x, self.y, self.th, self.opening)

    def gap(self):
        return grasp_gap(self.pts, self.x, self.y, self.th, self.opening)

    def observe(self):
        """What the camera gives after the arm has moved away: the object's pose, plus its outline."""
        x, y, th = self.x, self.y, self.th
        if self.obs_noise:
            x += self.rng.normal(0, self.noise[0])
            y += self.rng.normal(0, self.noise[0])
            th += self.rng.normal(0, self.noise[1])
        az = closing_angle(x, y)
        rel = th - az
        gap = grasp_gap(self.pts, x, y, th, self.opening)
        return np.concatenate([
            [(x - 140.0) / 60.0, y / 80.0, math.cos(th), math.sin(th)],
            self.rays / 30.0,
            [math.cos(2 * rel), math.sin(2 * rel), gap / 20.0, az / 1.0, math.hypot(x, y) / 150.0 - 1.0,
             1.0 - self.n / MAX_PUSHES],
        ]).astype(np.float32)

    # ----- the push primitive -----
    def plan(self, a):
        """action -> (start, end) of the tip on the table, world frame."""
        a = np.clip(np.asarray(a, float), -1, 1)
        ang = a[0] * math.pi
        d = _ray_hit(self.pts, ang)
        # the outline point and its outward normal, object frame
        c = np.array([math.cos(ang), math.sin(ang)]) * d
        _, c, n = _closest(self.pts, c)
        beta = a[1] * CONE
        direction = _rot(beta) @ (-n)                  # inward normal, turned
        start = c + n * (PUSHER_R + 1.0)
        length = PUSH_MIN + (a[2] + 1) / 2 * (PUSH_MAX - PUSH_MIN)
        R = _rot(self.th)
        o = np.array([self.x, self.y])
        w0 = o + R @ start
        w1 = w0 + R @ direction * length
        return w0, w1

    def _can_reach(self, w0, w1):
        return in_reach(*w0) and in_reach(*w1)

    def step(self, a):
        w0, w1 = self.plan(a)
        self.n += 1
        gap0 = self.gap()
        if not self._can_reach(w0, w1):
            # the arm can't go there: nothing moves
            reward, done, info = -0.1 - 0.02, False, {"why": "unreachable"}
        else:
            self._push(w0, w1)
            lost = not (R_GONE[0] <= math.hypot(self.x, self.y) <= R_GONE[1]) \
                or abs(math.atan2(self.y, self.x)) > math.radians(80)
            ok = self.graspable()
            reward = (gap0 - self.gap()) / 20.0 - 0.02
            done, info = False, {"why": ""}
            if ok:
                reward, done, info = reward + 1.0, True, {"why": "grasp"}
            elif lost:
                reward, done, info = reward - 0.5, True, {"why": "lost"}
        if not done and self.n >= MAX_PUSHES:
            done, info = True, {"why": "out of pushes"}
        info["success"] = info["why"] == "grasp"
        return self.observe(), float(reward), done, info

    def _push(self, w0, w1):
        d = w1 - w0
        dist = float(np.hypot(*d))
        k = max(1, int(math.ceil(dist / STEP_MM)))
        step = d / k
        p = w0.copy()
        for _ in range(k):
            p = p + step
            self._contact(p, step)

    def _contact(self, p, step):
        R = _rot(self.th)
        for _ in range(3):
            q = R.T @ (p - np.array([self.x, self.y]))
            dist, c, n = _closest(self.pts, q)
            pen = PUSHER_R - dist
            if pen <= 1e-6:
                return
            nw, cw = R @ n, R @ c
            tang = step - (step @ nw) * nw
            tn = float(np.hypot(*tang))
            f = -nw
            if tn > 1e-9:
                f = f + self.mu * tang / tn * min(1.0, tn / 1.0)
            omega = (cw[0] * f[1] - cw[1] * f[0]) / (self.rho ** 2)
            un = nw @ (f + omega * np.array([-cw[1], cw[0]]))
            if un > -0.2:
                return
            s = -pen / un
            self.x += s * f[0]
            self.y += s * f[1]
            self.th += s * omega
            R = _rot(self.th)
        self.th = (self.th + math.pi) % (2 * math.pi) - math.pi
