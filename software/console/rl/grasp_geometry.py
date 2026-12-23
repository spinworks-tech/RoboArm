"""When can the gripper close on an object lying on the table? (all lengths in mm, the model's frame:
x = the arm's front, y = its left, origin under the base axis).

The arm has no wrist. The fingers slide along the arm's own plane (the fingers' axis in
braccio_hd1910_light.xml is the forearm's x axis, and J2 / J3 turn about y), so they close along the radial
line through the base axis. The direction depends only on where the tip is. The arm's plane is shifted sideways by OFF_MM from the base
axis (arm-ik.js GEO.off), so the fingers close along the base angle J1 = azimuth - atan(OFF / rho), not along
the line to the tip: 5 to 12 degrees off, which adds several mm to the width of a long object.
An object can be taken when its width measured along that line fits between the open fingers.
"""
import math

import numpy as np

# Inner gap of the open fingers: finger inner faces sit 6.2 mm either side of the middle (dito_*_dito_collision:
# centre 10.95, half width 4.75) and each slides 6.2 to 7.0 mm outward -> ~25 mm. A starting guess: read the
# real number from the calibrated gripper (Save open) and pass it in.
GRIPPER_OPEN_MM = 25.0
MARGIN_MM = 3.0             # room to spare on the width
# Where the tip may go (arm-ik.js WORK.minR / baseR and PointTab reachShare 0.95 of L2 + L3 = 226 mm)
R_MIN_MM = 80.0
R_MAX_MM = 200.0
AZ_MAX_DEG = 70.0           # base angle either side of the front
OFF_MM = 16.7               # the arm plane's sideways offset (arm_ik.GEO['off'])


def width_along(poly: np.ndarray, theta: float, u_angle: float) -> float:
    """Extent of a polygon (vertices in the object's frame, turned by theta) along the direction u_angle."""
    a = u_angle - theta
    proj = poly @ np.array([math.cos(a), math.sin(a)])
    return float(proj.max() - proj.min())


def closing_angle(x: float, y: float) -> float:
    """Direction the fingers close along when the tip is at (x, y): the base angle J1."""
    rho = math.sqrt(max(x * x + y * y - OFF_MM * OFF_MM, 1e-9))
    return math.atan2(y, x) - math.atan2(OFF_MM, rho)


def in_reach(x: float, y: float) -> bool:
    r = math.hypot(x, y)
    return R_MIN_MM <= r <= R_MAX_MM and abs(math.degrees(math.atan2(y, x))) <= AZ_MAX_DEG


def grasp_gap(poly: np.ndarray, x: float, y: float, theta: float, opening: float = GRIPPER_OPEN_MM) -> float:
    """How much too wide the object is for the fingers when the tip stands over its middle (<= 0: it fits)."""
    return width_along(poly, theta, closing_angle(x, y)) - (opening - MARGIN_MM)


def can_grasp(poly, x, y, theta, opening: float = GRIPPER_OPEN_MM) -> bool:
    return in_reach(x, y) and grasp_gap(poly, x, y, theta, opening) <= 0.0
