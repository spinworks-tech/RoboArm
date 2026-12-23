"""Python port of web-console/js/arm-ik.js: where the gripper tip is for given joint angles (fk), the angles
that put it at a point (ik) and the rules a pose must keep (violation). Degrees in the MuJoCo model's direction
(0 = upright), positions in mm in the model's world frame. A change here needs the same change in the JS."""
import math

GEO = {"h": 78.9052, "L2": 104.0, "L3": 122.402, "off": 16.7}
WORK = {"tipZ": 15.0, "elbowZ": 20.0, "baseR": 75.0, "baseZ": 70.0, "minR": 40.0}
RAD = math.pi / 180


def wrap_deg(a):
    return ((a + 540.0) % 360.0) - 180.0


def fk(q):
    """q = (J1, J2, J3) degrees -> (tip, elbow) as (x, y, z) mm."""
    h, L2, L3, off = GEO["h"], GEO["L2"], GEO["L3"], GEO["off"]
    a, b = -q[1] * RAD, q[2] * RAD
    c1, s1 = math.cos(q[0] * RAD), math.sin(q[0] * RAD)

    def place(rho, z):
        return (rho * c1 - off * s1, rho * s1 + off * c1, z)

    return (place(L2 * math.sin(a) + L3 * math.sin(a + b), h + L2 * math.cos(a) + L3 * math.cos(a + b)),
            place(L2 * math.sin(a), h + L2 * math.cos(a)))


def ik(p, elbow_up=True):
    """p = (x, y, z) -> (reach, (J1, J2, J3) or None)."""
    h, L2, L3, off = GEO["h"], GEO["L2"], GEO["L3"], GEO["off"]
    r2 = p[0] ** 2 + p[1] ** 2
    if r2 < off * off:
        return False, None
    rho = math.sqrt(r2 - off * off)
    q1 = math.atan2(p[1], p[0]) - math.atan2(off, rho)
    zp = p[2] - h
    D = (rho * rho + zp * zp - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    reach = -1.0 <= D <= 1.0
    D = min(1.0, max(-1.0, D))
    b = (1 if elbow_up else -1) * math.acos(D)
    a = math.atan2(rho, zp) - math.atan2(L3 * math.sin(b), L2 + L3 * math.cos(b))
    return reach, (wrap_deg(q1 / RAD), wrap_deg(-a / RAD), b / RAD)


def violation(q, ranges=None):
    """How far the pose breaks the rules (0 = allowed). ranges = {0: (lo, hi), 1: ..., 2: ...} in degrees."""
    v = 0.0
    for k, r in (ranges or {}).items():
        v += max(0.0, r[0] - q[k]) + max(0.0, q[k] - r[1])
    tip, elbow = fk(q)
    r = math.hypot(tip[0], tip[1])
    v += max(0.0, WORK["tipZ"] - tip[2]) + max(0.0, WORK["elbowZ"] - elbow[2]) + max(0.0, WORK["minR"] - r)
    if r < WORK["baseR"]:
        v += max(0.0, WORK["baseZ"] - tip[2])
    return v
