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
import os

import numpy as np

from .grasp_geometry import GRIPPER_OPEN_MM, can_grasp, closing_angle, grasp_gap, in_reach

PUSHER_R = 6.0              # radius of the round tip (used when blade=None)
BLADE = (9.6, 8.3)          # half sizes (along the closing axis, across it) of the closed fingers, mm:
                            # finger boxes of braccio_hd1910_light.xml pressed together. It turns with J1.
STEP_MM = 1.5               # the pusher is moved in steps this long
PUSH_MIN, PUSH_MAX = 3.0, 40.0          # v4 and older used 10 mm as the shortest push
CONE = math.radians(45.0)
MAX_PUSHES = 8
OBS_RAYS = 16
MEMORY = 4                   # the last push (3 numbers) and how much the gap closed
REACH = OBS_RAYS              # which of 16 contacts around the object the arm can push from
OBS_DIM = 4 + OBS_RAYS + 6 + MEMORY + REACH
# Fitted to pushes in the MuJoCo arm model (simulation/mujoco/fit_flat.py): a wide flat blade turns objects less
# than one contact point would, so the object's turning resistance is ~2x its radius of gyration; friction low.
FIT_MU, FIT_RHO = 0.1, 2.0
RADIUS_COST = float(os.environ.get("ROBOARM_RADIUS_COST", "0"))   # reward cost of pushing the object out towards the edge (0: none)
R_SOFT = 170.0                    # the cost starts where the object's middle is further than this from the base axis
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



def _blade_corners(p, hu, hv):
    """Corners (CCW) of the blade centred at p, turned with the arm's base angle there."""
    a = closing_angle(p[0], p[1])
    u, v = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    return np.array([p - hu * u - hv * v, p + hu * u - hv * v, p + hu * u + hv * v, p - hu * u + hv * v])


def _sat(P, B):
    """Two convex CCW polygons: None if apart, else (depth, n) with n the direction from P to B to separate them."""
    best, bn = 1e9, None
    for poly in (P, B):
        e = np.roll(poly, -1, axis=0) - poly
        n = np.stack([e[:, 1], -e[:, 0]], 1)
        n /= np.sqrt((n * n).sum(1))[:, None]
        for k in range(len(n)):
            pa, pb = P @ n[k], B @ n[k]
            ov = min(pa.max() - pb.min(), pb.max() - pa.min())
            if ov <= 0:
                return None
            if ov < best:
                best, bn = ov, n[k]
    if bn @ (B.mean(0) - P.mean(0)) < 0:
        bn = -bn
    return best, bn


def _clip(subject, clip):
    """Sutherland-Hodgman: the part of the convex polygon `subject` inside the convex CCW polygon `clip`."""
    out = [tuple(v) for v in subject]
    for i in range(len(clip)):
        c0, c1 = clip[i], clip[(i + 1) % len(clip)]
        e = c1 - c0
        inp, out = out, []
        if not inp:
            break
        for j in range(len(inp)):
            a, b = np.array(inp[j]), np.array(inp[(j + 1) % len(inp)])
            ina = e[0] * (a[1] - c0[1]) - e[1] * (a[0] - c0[0]) >= 0
            inb = e[0] * (b[1] - c0[1]) - e[1] * (b[0] - c0[0]) >= 0
            if ina != inb:
                da, db = b - a, c1 - c0
                den = da[0] * db[1] - da[1] * db[0]
                t = ((c0[0] - a[0]) * db[1] - (c0[1] - a[1]) * db[0]) / den if abs(den) > 1e-12 else 0.0
                out.append(tuple(a + t * da))
            if inb:
                out.append(tuple(b))
    return np.array(out)

class PushEnv:
    def __init__(self, seed=None, opening=GRIPPER_OPEN_MM, kinds=None, obs_noise=True, mu_range=(0.05, 0.5),
                 rho_range=(1.4, 2.8), noise=(1.5, 0.04), long_max=62.0, blade=BLADE, snap=True,
                 push_min=PUSH_MIN, memory=True, far_bias=0.0, reach_flags=True, gain=True):
        self.rng = np.random.default_rng(seed)
        self.opening = opening
        self.kinds = kinds
        self.obs_noise = obs_noise
        self.blade = blade                # None: a round tip of PUSHER_R
        self.push_min, self.memory, self.far_bias = push_min, memory, far_bias   # far_bias: share of starts 150-175 mm out, on top of the even spread
        self.reach_flags, self.gain = reach_flags, gain   # gain: far objects move differently in the arm model than in the flat push
        self.snap = snap                  # an unreachable contact is moved to the nearest reachable one
        self.obs_bias = np.zeros(3)       # a constant error of the camera: x mm, y mm, angle rad (for drift tests)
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
            far = self.far_bias > 0 and rng.random() < self.far_bias
            r, az = rng.uniform(150.0 if far else 95.0, 175.0), rng.uniform(-45.0, 45.0) * math.pi / 180
            self.x, self.y, self.th = r * math.cos(az), r * math.sin(az), rng.uniform(-math.pi, math.pi)
            if not self.graspable():
                break
        self.fit_fraction = 0.0
        # measured against the arm model (push_compare.py): far out, a push towards the base moves the object only ~0.6 times as far,
        # sideways and outward pushes a little more; and the arm model turns objects ~1.4 times more everywhere
        self.g_in = rng.uniform(0.45, 0.85) if self.gain else 1.0
        self.g_side = rng.uniform(1.0, 1.3) if self.gain else 1.0
        self.g_out = rng.uniform(0.95, 1.25) if self.gain else 1.0
        self.g_turn = rng.uniform(1.2, 1.6) if self.gain else 1.0
        self.n = 0
        self.last = np.zeros(MEMORY, np.float32)
        return self.observe()

    def graspable(self):
        return can_grasp(self.pts, self.x, self.y, self.th, self.opening)

    def gap(self):
        return grasp_gap(self.pts, self.x, self.y, self.th, self.opening)

    def observe(self):
        """What the camera gives after the arm has moved away: the object's pose, plus its outline."""
        x, y, th = self.x + self.obs_bias[0], self.y + self.obs_bias[1], self.th + self.obs_bias[2]
        if self.obs_noise:
            x += self.rng.normal(0, self.noise[0])
            y += self.rng.normal(0, self.noise[0])
            th += self.rng.normal(0, self.noise[1])
        az = closing_angle(x, y)
        rel = th - az
        gap = grasp_gap(self.pts, x, y, th, self.opening)
        parts = [
            [(x - 140.0) / 60.0, y / 80.0, math.cos(th), math.sin(th)],
            self.rays / 30.0,
            [math.cos(2 * rel), math.sin(2 * rel), gap / 20.0, az / 1.0, math.hypot(x, y) / 150.0 - 1.0,
             1.0 - self.n / MAX_PUSHES],
        ]
        if self.memory:
            parts.append(self.last)
        if self.reach_flags:
            parts.append(self._reach())
        return np.concatenate(parts).astype(np.float32)

    def _reach(self):
        """For 16 contacts spread round the object: can the arm start a short push from there (1) or not (0)?"""
        keep, out = self.fit_fraction, np.zeros(REACH, np.float32)
        for k in range(REACH):
            w0, w1 = self.plan([2.0 * k / REACH - 1.0, 0.0, -0.5])
            out[k] = self._fit(w0, w1) is not None
        self.fit_fraction = keep
        return out

    # ----- the push primitive -----
    def _clear(self, nw, pos):
        """How far the pusher's middle must stay from the outline, along the outward normal nw, to be clear of it."""
        if self.blade is None:
            return PUSHER_R + 1.0
        a = closing_angle(pos[0], pos[1])
        u, v = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        return self.blade[0] * abs(nw @ u) + self.blade[1] * abs(nw @ v) + 1.0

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
        length = self.push_min + (a[2] + 1) / 2 * (PUSH_MAX - self.push_min)
        R = _rot(self.th)
        o = np.array([self.x, self.y])
        cw, nw = o + R @ c, R @ n
        clear = self._clear(nw, cw + nw * 8.0)
        for _ in range(2):                              # the blade's turn depends on where it stands
            clear = self._clear(nw, cw + nw * clear)
        w0 = cw + nw * clear
        w1 = w0 + R @ direction * length
        return w0, w1

    def _can_reach(self, w0, w1):
        return in_reach(*w0) and in_reach(*w1)

    def _fit(self, w0, w1):
        """The push as asked if the arm can do it, else the longest shorter one it can (at least 6 mm, or 90 % of the shortest push), else None."""
        d = w1 - w0
        L = float(np.hypot(*d))
        for frac in (1.0, 0.8, 0.6, 0.45, 0.3):
            if frac * L >= min(6.0, 0.9 * self.push_min):
                e = w0 + d * frac
                if self._can_reach(w0, e):
                    self.fit_fraction = frac
                    return e
        return None

    def _on_refused(self, w0, w1):
        pass

    def _snap(self, a):
        """The asked contact is out of the arm's reach: the nearest other contact on the outline that it can do
        (same push direction and length). -> (w0, w1) or None."""
        a = np.clip(np.asarray(a, float), -1, 1).copy()
        for k in range(1, 17):
            for sign in (1, -1):
                b = a.copy()
                b[0] = (a[0] + sign * k / 16.0 + 1.0) % 2.0 - 1.0
                w0, w1 = self.plan(b)
                e = self._fit(w0, w1)
                if e is not None:
                    self.executed = b
                    return w0, e
        return None

    def step(self, a):
        w0, w1 = self.plan(a)
        self.n += 1
        gap0 = self.gap()
        r_before = math.hypot(self.x, self.y)
        self.fit_fraction = 0.0
        self.snapped = False
        self.executed = np.clip(np.asarray(a, float), -1, 1)
        w1 = self._fit(w0, w1) if self._fit_ok else (w1 if self._can_reach(w0, w1) else None)
        snapped = False
        if w1 is None and self.snap:
            hit = self._snap(a)
            if hit is not None:
                (w0, w1), snapped = hit, True
        if w1 is None:
            # the arm can't go there: nothing moves
            self._on_refused(w0, w1)
            reward, done, info = -0.1 - 0.02, False, {"why": "unreachable"}
        else:
            self._push(w0, w1)
            lost = not (R_GONE[0] <= math.hypot(self.x, self.y) <= R_GONE[1]) \
                or abs(math.atan2(self.y, self.x)) > math.radians(80)
            ok = self.graspable()
            reward = (gap0 - self.gap()) / 20.0 - 0.02 - (0.03 if snapped else 0.0)
            if RADIUS_COST:        # moving out past R_SOFT costs, moving back in pays it back (a shaping that cancels over an episode)
                reward -= RADIUS_COST * (max(math.hypot(self.x, self.y), R_SOFT) - max(r_before, R_SOFT)) / 20.0
            done, info = False, {"why": ""}
            if ok:
                reward, done, info = reward + 1.0, True, {"why": "grasp"}
            elif lost:
                reward, done, info = reward - 0.5, True, {"why": "lost"}
        if not done and self.n >= MAX_PUSHES:
            done, info = True, {"why": "out of pushes"}
        info["success"] = info["why"] == "grasp"
        self.snapped = snapped                     # for the diagnostics
        if info["why"] != "unreachable" and 0.0 < self.fit_fraction < 1.0:                  # a shortened push: the length it really had
            L = float(np.hypot(*(w1 - w0))) if w1 is not None else 0.0
            self.executed = np.array(self.executed, float)
            self.executed[2] = np.clip((L - self.push_min) / (PUSH_MAX - self.push_min) * 2 - 1, -1, 1)
        info["action_done"] = np.array(self.executed, np.float32)
        moved = info["why"] != "unreachable"
        self.last = np.array([*np.clip(np.asarray(a, float), -1, 1), np.clip((gap0 - self.gap()) / 20.0, -1, 1) if moved else 0.0], np.float32)
        return self.observe(), float(reward), done, info

    _fit_ok = True

    def _push(self, w0, w1):
        start = (self.x, self.y, self.th)
        self._push_flat(w0, w1)
        if self.gain:
            r = math.hypot(start[0], start[1])
            far = float(np.clip((r - 140.0) / 30.0, 0.0, 1.0))
            d = np.asarray(w1, float) - np.asarray(w0, float)
            d = d / max(float(np.hypot(*d)), 1e-6)
            radial = float(d @ (np.array(start[:2]) / max(r, 1e-6)))
            g = self.g_in if radial < -0.5 else (self.g_out if radial > 0.5 else self.g_side)
            move = np.array([self.x - start[0], self.y - start[1]])
            along = float(move @ d)
            move = move + (far * (g - 1.0) * along) * d             # only the part along the push is scaled
            self.x, self.y = start[0] + move[0], start[1] + move[1]
            turn = self.g_turn * ((self.th - start[2] + math.pi) % (2 * math.pi) - math.pi)
            if far > 0 and getattr(self, "far_noise", True):       # far out the arm model is less predictable (measured)
                n = np.array([-d[1], d[0]])
                lat = self.rng.normal(0.0, far * (7.0 if radial < -0.5 else 2.5))
                self.x += lat * n[0]
                self.y += lat * n[1]
                if self.rng.random() < 0.22 * far:                 # it turns the other way in about a quarter of far pushes
                    turn = -turn
            self.th = start[2] + turn

    def _push_flat(self, w0, w1):
        d = w1 - w0
        dist = float(np.hypot(*d))
        k = max(1, int(math.ceil(dist / STEP_MM)))
        step = d / k
        p = w0.copy()
        for _ in range(k):
            p = p + step
            self._contact(p, step)

    def _geometry(self, p):
        """Pusher at p against the object: None if apart, else (depth, outward normal, contact point relative
        to the object's middle), all in the world frame."""
        R = _rot(self.th)
        o = np.array([self.x, self.y])
        if self.blade is None:
            q = R.T @ (p - o)
            dist, c, n = _closest(self.pts, q)
            pen = PUSHER_R - dist
            return None if pen <= 1e-6 else (pen, R @ n, R @ c)
        P = o + self.pts @ R.T
        B = _blade_corners(p, *self.blade)
        hit = _sat(P, B)
        if hit is None:
            return None
        clipped = _clip(P, B)
        if len(clipped) == 0:
            return None
        return hit[0], hit[1], clipped.mean(0) - o

    def _contact(self, p, step):
        for _ in range(3):
            g = self._geometry(p)
            if g is None:
                return
            pen, nw, cw = g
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
        self.th = (self.th + math.pi) % (2 * math.pi) - math.pi
