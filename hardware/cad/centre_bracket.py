"""Centre bracket: holds the arm in its reference pose (every joint at 0°) while the
servos are centred.

Coordinates are the arm's CAD frame, in mm: x and y as in HD1910_light.blend, z up,
the top of the base plate at z = 6.45 (the same for Base.stl and the pedestal,
Base_arrow.stl). The J1 axis is the z axis. The engraved arrow on the base runs
along -y, from the J1 axis to the cable notch (shaft x ±0.8, y -32 .. -12, 0.6 deep).

In the reference pose the upper arm (Part A, the long bar) stands straight up over
the arrow. Between its round ends (z 69 .. 135) it is 16 mm wide (x ±8) and 4.8 mm
thick, its faces at y = -16.8 and -12.0. The bracket is a U that goes round the bar
from behind (from -y):

- its two walls hold the bar's edges with 0.05 mm of play a side: this sets J2 (the
  bar can't tilt) and J1 (the bar is 14.4 mm from the J1 axis, so the base can't
  turn);
- no screws: two tapered pegs under the foot drop into two Ø3.1 mm holes, 5 mm
  deep, in the pedestal's top (either side of the arrow). A tapered peg centres
  itself in its hole, so they place the bracket with almost no play. The plate is
  6.5 mm thick, so the holes don't reach the servo board under it.

To fit it: hold the bracket about 5 mm above the base, behind the arm, slide it
along the arrow onto the arm, then let it drop so the pegs go into the holes.

Above the J3 servo the spine goes on up and a second pair of walls straddles the
forearm (the same 16 x 4.8 mm section, faces at y = 14.3 and 19.1, z 176 .. 230) with
0.1 mm of play a side: this sets J3, to about 0.1° (0.1 mm at 58 mm from the J3
axis). These walls never cross the forearm's outline, so they slide past it: the
bracket can slide on along the arrow, from behind.

J4 (the gripper) is not held.

Printing: `centre_bracket_print` is the same part lying on its back, as it prints
(no supports). PLA, 0.20 mm layers.
Check: cad model dfm "$ID" --process printing --technology fdm --material pla
"""

import build123d as bd
from cad import model

# --- The arm and the base (CAD frame, mm) ---
PLATE_TOP = 6.45            # top of the base plate
BAR_HALF = 8.0              # half width of the upper-arm bar between its round ends (z 69 .. 135)
BAR_BACK = -16.8            # bar's back face (the side over the arrow)
BAR_FRONT = -12.0           # bar's front face there (the bar is 4.8 mm thick between its ends)

# --- The bracket ---
TAPER = 0.0                 # wall half-width change per mm of y (0: straight walls)
BAR_PLAY = 0.05             # play a side between the upper arm and its walls
GRIP_Z = (80.0, 128.0)      # height of the walls: above the J2 bracket (z 73), under the J3 servo (z 140)
WALL_OUT = 14.0             # outer half width of the walls and spine
SPINE_Y = (-25.5, -20.5)    # spine, behind the bar (screw heads on the bar's back face clear it)
MOUTH_Y = -12.5             # front end of the walls (just short of the bar's front face)
FORE = dict(half=8.0, back=14.3, front=19.1)   # forearm between its round ends (z 176 .. 230)
FORE_Z = (180.0, 223.0)     # forearm walls: above the J3 servo (z 174.5); 7 mm under where the forearm widens (z 230), so they clear it when lifted 5 mm to drop the pegs in
FORE_PLAY = 0.1             # play a side between the forearm and its walls
SPINE_TOP = 232.0           # top of the spine, under the J4 plate
FOOT = dict(x=26.0, y=(-25.5, -13.0), t=5.0)
PEG_X = 21.0                # pegs at x = ±21, y = the foot's middle
PEG = dict(d_root=3.0, d_tip=2.0, length=4.5)   # tapered pegs under the foot
HOLE = dict(d=3.1, depth=5.0, chamfer=0.5)      # holes in the pedestal for them


def half_gap(y):
    """Half width of the gap between the walls at y: the bar's half width plus the play."""
    return BAR_HALF + BAR_PLAY + TAPER * (y - BAR_BACK)


def peg_y():
    return sum(FOOT["y"]) / 2


def bracket_body():
    z0 = PLATE_TOP
    # Foot on the base plate
    foot = bd.Pos(0, sum(FOOT["y"]) / 2, z0 + FOOT["t"] / 2) * bd.Box(
        2 * FOOT["x"], FOOT["y"][1] - FOOT["y"][0], FOOT["t"])
    # Spine standing behind the bar
    spine_h = SPINE_TOP - z0
    spine = bd.Pos(0, sum(SPINE_Y) / 2, z0 + spine_h / 2) * bd.Box(
        2 * WALL_OUT, SPINE_Y[1] - SPINE_Y[0], spine_h)
    # The two walls: plan view is a U whose inner faces taper (1:10) towards the spine
    y_in, y_out = SPINE_Y[1], MOUTH_Y
    wall_h = GRIP_Z[1] - GRIP_Z[0]
    walls = []
    for s in (1, -1):
        pts = [(s * half_gap(y_in), y_in), (s * WALL_OUT, y_in),
               (s * WALL_OUT, y_out), (s * half_gap(y_out), y_out)]
        if s < 0:
            pts.reverse()  # mirrored outline runs clockwise: extrude would go down, not up
        # Profile drawn at z = 0, then moved up: placed by hand, as checked in centre_bracket()
        walls.append(bd.Pos(0, 0, GRIP_Z[0]) * bd.extrude(bd.Polygon(*pts, align=None), wall_h))
    # Forearm walls: straight, from the spine to the forearm's front face
    fore_in, fore_out = FORE["half"] + FORE_PLAY, WALL_OUT
    for s in (1, -1):
        walls.append(bd.Pos(s * (fore_in + fore_out) / 2, (SPINE_Y[1] + FORE["front"]) / 2,
                            sum(FORE_Z) / 2) * bd.Box(fore_out - fore_in,
                                                      FORE["front"] - SPINE_Y[1],
                                                      FORE_Z[1] - FORE_Z[0]))
    body = foot + spine
    for w in walls:
        body += w
    # Lead-in at the mouth: 1 mm chamfer on the walls' inner front edges
    mouth = body.edges().filter_by(bd.Axis.Z).filter_by(
        lambda e: abs(e.center().Y - MOUTH_Y) < 1e-3 and abs(e.center().X) < WALL_OUT - 1)
    body = bd.chamfer(mouth, 1.0)
    mouth = body.edges().filter_by(bd.Axis.Z).filter_by(
        lambda e: abs(e.center().Y - FORE["front"]) < 1e-3 and abs(e.center().X) < WALL_OUT - 1)
    assert len(mouth) == 2
    body = bd.chamfer(mouth, 1.0)
    # Gussets between foot and spine at the sides (stiffen the spine along y)
    for s in (1, -1):
        # Triangle drawn in the XY plane as (y, z), extruded 4 mm, then turned so that
        # local x -> world y, local y -> world z, local z -> world x
        tri = bd.extrude(bd.Polygon((SPINE_Y[1], 0), (FOOT["y"][1], 0), (SPINE_Y[1], 18),
                                    align=None), 4)
        tri = bd.Location((0, 0, 0), (1, 0, 0), 90) * tri            # local y -> z, z -> -y
        tri = bd.Location((0, 0, 0), (0, 0, 1), 90) * tri            # x -> y, -y -> x
        body += bd.Pos(s * (WALL_OUT - 2) - 2, 0, z0 + FOOT["t"]) * tri
    # Tapered pegs under the foot (a cone frustum: Ø3.0 at the foot, Ø2.0 at the tip)
    for s in (1, -1):
        peg = bd.Cone(PEG["d_tip"] / 2, PEG["d_root"] / 2, PEG["length"],
                      align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        body += bd.Pos(s * PEG_X, peg_y(), z0 - PEG["length"]) * peg
    body.label = "centre_bracket"
    body.color = "#f0f0f0"
    return body


def peg_holes():
    """Where the pedestal's two holes are (CAD frame, x, y)."""
    return [(s * PEG_X, peg_y()) for s in (1, -1)]


@model
def centre_bracket():
    b = bracket_body()
    bb = b.bounding_box()
    # The pegs must fit their holes: shorter than the hole, root narrower than the hole
    assert PEG["length"] < HOLE["depth"] and PEG["d_root"] < HOLE["d"]
    assert abs(half_gap(BAR_BACK) - BAR_HALF - BAR_PLAY) < 1e-9
    assert bb.max.Z <= SPINE_TOP + 1e-6 and SPINE_TOP < 236.8
    # Each feature where it is meant to be (a misplaced profile once put the walls 35 mm low)
    inside = lambda *p: b.is_inside(bd.Vector(*p), tolerance=1e-4)
    for s in (1, -1):
        assert inside(s * 11, -15, 100), "wall missing at the grip height"
        assert not inside(s * 11, -15, GRIP_Z[0] - 1), "wall reaches below the grip height"
        assert not inside(s * (BAR_HALF + BAR_PLAY - 0.02), -16.8, 100), "gap too narrow for the bar"
        assert inside(s * (BAR_HALF + BAR_PLAY + 0.02), -16.8, 100), "gap too wide for the bar"
        assert inside(s * PEG_X, peg_y(), PLATE_TOP - PEG["length"] + 0.1), "peg missing"
        assert not inside(s * PEG_X + PEG["d_tip"] / 2 + 0.05, peg_y(), PLATE_TOP - PEG["length"] + 0.05)
        assert inside(s * (WALL_OUT - 2), -18, PLATE_TOP + FOOT["t"] + 2), "gusset missing"
        assert inside(s * 11, 16, 200), "forearm wall missing"
        assert not inside(s * 11, 16, FORE_Z[0] - 1), "forearm wall reaches the J3 servo"
        assert not inside(s * (FORE["half"] + FORE_PLAY - 0.02), 16, 200), "forearm gap too narrow"
        assert inside(s * (FORE["half"] + FORE_PLAY + 0.02), 16, 200), "forearm gap too wide"
    assert not inside(0, -15, 100) and inside(0, -23, 100) and inside(0, -23, 230)
    assert not inside(0, 16, 200)
    return b


@model
def centre_bracket_print():
    """Lying on its back (the spine's back face, y = -25.5, on the bed)."""
    b = bracket_body()
    b = bd.Rot(90, 0, 0) * b   # installed -y (the spine's back) becomes print -z: the bed
    bb = b.bounding_box()
    b = bd.Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * b
    b.label = "centre_bracket"
    b.color = "#f0f0f0"
    return b


if __name__ == "__main__":
    centre_bracket()
    centre_bracket_print()
