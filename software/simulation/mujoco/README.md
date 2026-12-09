# MuJoCo simulation

MuJoCo model of the RoboArm (`braccio_hd1910_light`): 3 joints plus a rack-and-pinion gripper, driven by 4 Feetech HD1910 servos.

## Files

| File | What it is |
|---|---|
| `braccio_hd1910_light.xml` | MJCF model, ready to open |
| `meshes/` | 18 STL meshes (in metres) used by the XML; keep the folder next to the XML. The M2 screws have no mesh: they count in the masses and inertias but aren't drawn |
| `modello_light.json` | Masses, centres of mass, inertias, axes, gripper travel and collision shapes exported from the Blender CAD |
| `braccio_hd1910_light.py` | Servo model and simulation; also regenerates the XML from the JSON |
| `esporta_da_blender.py` | Run inside Blender with `HD1910_light.blend` open: exports `modello_light.json` and `meshes/` |
| `loop_forze.py` | Repeats a motion sequence; push the arm with the mouse |
| `free_move.py` | Free-move test bench (issue #15): a pretend hand drags the gripper tip around and lets go, with gravity compensation in force mode |
| `tests/` | Tests for `free_move.py` (`pytest tests`) |
| `confronta_collisioni.py` | Compares the collision shape sets and draws the images in `docs/images/collisions/` |

## Quick start

Python 3.10 or newer:

```
pip install mujoco numpy matplotlib
python -m mujoco.viewer --mjcf braccio_hd1910_light.xml   # view the model (no motors)
python loop_forze.py                                      # looping motion, apply forces with the mouse
python braccio_hd1910_light.py                            # static torques + simulation, plot in risultati/
```

Viewing the model on its own has no motors: the arm falls under gravity, and the "Control" sliders apply torques by hand.

More options:

```
python loop_forze.py --morbido 0.3 --lento 2 --carico 0.02   # softer servos, slower motion, 20 g payload
python braccio_hd1910_light.py --viewer                     # play the trajectory in the viewer
python braccio_hd1910_light.py --compensa                   # gravity compensation: the arm stays where you leave it
```

In the viewer, double-click a part to select it, then:

- **Ctrl + right-drag** pushes it (force)
- **Ctrl + left-drag** twists it (torque)
- **Space** pauses, **Backspace** resets

## Model

At zero on every joint the arm points straight up and the gripper is in its CAD pose.

- **J1** base, yaw around z (±180°)
- **J2** shoulder, axis -y (±120°); -90° lays the arm horizontal towards +x
- **J3** elbow, axis +y (±149°)
- **J4** gripper pinion (module 0.5, 20 teeth, 5 mm pitch radius); the two fingers are linked slides that move 5 mm per radian of J4
- Upper arm and forearm are 104 mm long; default payload 10 g at the fingers (change it with `--carico`)

Masses come from the CAD, assuming solid PLA (1240 kg/m³), steel screws and 21 g servos.

### Collisions

The arm collides with the floor and with itself. The meshes you see aren't used for contact. There are two sets of collision shapes, and you choose which one is used:

- **Hand-made boxes** (`manuali`, the default): one or two boxes per part, drawn by hand in Blender by the designer and exported with the rest of the CAD. Geom group 3.
- **Part outlines** (`contorni`): the convex hull of each part's mesh, worked out by MuJoCo when it loads the model, like shrink-wrapping the part. Hollow and L-shaped parts get "filled in". Geom group 4. Nothing to draw or export: the generator adds one outline per mesh, so they follow the CAD automatically.

The hand-made boxes:

| Body | Collision shapes |
|---|---|
| base (`world`) | plate, J1 servo |
| shoulder (`spalla`) | bracket with the J2 servo |
| upper arm (`braccio`) | link, J3 servo |
| forearm (`avambraccio`) | link, head (plate, J4 servo and gripper frame) |
| each finger (`dito_dx`, `dito_sx`) | slide, finger with pad |

The screws, the washer and the pinion sit inside the other shapes, so they have none.

Which pairs are checked:

- The floor has `contype="1" conaffinity="0"`, the shapes `contype="2" conaffinity="3"` (class `collisione`, geom group 3). So every shape touches the floor and every other shape.
- MuJoCo skips each link against its parent (the J3 servo always touches the forearm link at the horn, for example).
- `<contact>` also excludes the shoulder against the base, since it turns on top of the J1 servo, and the two fingers against each other, since the J4 end stop already limits them.
- What is left: the base against the upper arm, forearm and fingers; the shoulder against the forearm and fingers; the upper arm against the fingers. Within the joint limits, the forearm and gripper hit the base and the shoulder when the arm is folded down (J2 near -120° with J3 past about 120°).

The boxes always contain the real parts. For the floor, over every pose in the joint limits (2.5° steps, gripper open, centred and closed), no pose puts a part into the floor while its boxes stay above it, and the boxes reach at most 7.4 mm lower than the real parts.

The outlines cover every part with a mesh except the pinion and its washer (body `pignone`), which sit inside the gripper frame and mesh with the racks, as with the boxes. Each outline uses its own copy of the mesh (`<name>_contorno`), so the viewer can draw the hull without changing how the part looks. They start switched off (`contype="4"`, which matches no `conaffinity`, but is enough for MuJoCo to build the hull).

#### Choosing the shapes and what collides

Both scripts take the same options:

```
python loop_forze.py --forme contorni                  # use the part outlines
python loop_forze.py --senza-tavolo                    # the arm passes through the table
python braccio_hd1910_light.py --viewer --senza-autocollisioni   # parts pass through each other
```

In the viewer, **7** switches between the two sets, **8** turns the table on and off, and **9** turns collisions between parts on and off. The current choice is shown at the top left. Parts touching the table turn **orange**, parts touching another part turn **red**, and contact points are drawn. Only the active set is shown (group 3 or 4).

Switching never reloads the model: `Collisioni` in `braccio_hd1910_light.py` only changes `contype` / `conaffinity`. The floor keeps `contype="1" conaffinity="0"`. The active set gets `contype="2"` and `conaffinity` 1 (table) + 2 (other parts), and the other set gets 0 / 0. The browser playground does the same.

#### How the two sets compare

`confronta_collisioni.py` runs every set over the same 23,280 poses (J1 at 0° and 45°, the two extremes for the square base; J2 and J3 in 2.5° steps over their limits; gripper centred), measures how much space the shapes take compared with the real parts, and writes the images below to [`docs/images/collisions/`](../../../docs/images/collisions). Run it again after changing the CAD or adding a set:

```
python confronta_collisioni.py                 # needs a screen for the last image; on a server: xvfb-run python confronta_collisioni.py
python confronta_collisioni.py --senza-render  # skip the rendered picture
```

| | Hand-made boxes | Part outlines |
|---|---|---|
| Shapes | 11 | 16 |
| Poses into the table | 5,892 | 5,766 |
| Poses with parts hitting each other | 1,332 | 1,270 |
| Poses refused (either reason) | 5,919 | 5,793 |
| Time per pose (`mj_kinematics` + `mj_collision`) | ≈ 80 µs | ≈ 90 µs |

**Where they disagree.** Every pose drawn by its result. The outlines refuse 126 poses fewer, all on the edge of the refused areas, and never refuse a pose the boxes allow.

![Poses refused by each set](../../../docs/images/collisions/disagreement.png)

**What that means for the gripper tip.** The red dots are tip positions only the outlines allow: a few millimetres lower over the table.

![Reachable gripper tip positions](../../../docs/images/collisions/reach.png)

**Why.** How much more space each set takes than the real parts. The boxes are bigger everywhere, most of all on the shoulder and the small fingers. Neither set leaves part of a real part uncovered (no bar below 0).

![Extra space taken by the collision shapes](../../../docs/images/collisions/extra_volume.png)

| Part (real volume) | Hand-made boxes | Part outlines |
|---|---|---|
| base (65.4 cm³) | +8% | +6% |
| shoulder (26.5 cm³) | +79% | +29% |
| upper arm (24.8 cm³) | +47% | +33% |
| forearm (26.8 cm³) | +90% | +71% |
| right finger (2.1 cm³) | +202% | +105% |
| left finger (2.1 cm³) | +195% | +103% |

The real volumes come from the meshes; the space taken by the shapes is counted on a 0.5 mm grid of points, so overlapping shapes count once.

![Folded pose with each set](../../../docs/images/collisions/folded_pose.png)

### Updating the model from the CAD

1. Open [`hardware/cad/HD1910_light.blend`](../../../hardware/cad/HD1910_light.blend) in Blender with the arm upright (every joint at zero).
2. In the Scripting tab, open `esporta_da_blender.py` from this folder and run it. It rewrites `modello_light.json` and `meshes/` here and doesn't change the `.blend` file.
3. Run `python braccio_hd1910_light.py` to rebuild `braccio_hd1910_light.xml`.

To add or change a collision shape, add a mesh in Blender whose name ends in `_collision` (for example `avambraccio_testa_collision`) and parent it to the body's reference empty: `rot_J1` for the shoulder, `rot_J2` for the upper arm, `rot_J3` for the forearm, `slitta_dx` / `slitta_sx` for the fingers. The base has no empty: parent its shapes to `J1_base`. The custom property `mj_tipo` sets the shape (`box`, `cylinder`, `capsule` or `sphere`; default `box`), and the size comes from the object's dimensions, with cylinders and capsules along their local z axis. The existing shapes are in the `Collisioni` collection. The `_collision` suffix is the same convention LinkForge uses, so the shapes would carry over if the arm is later exported as URDF.

### Free move: gravity compensation with a pretend hand

`free_move.py` tests the *Free move* idea from issue #15 before it goes into the consoles. A pretend hand (a spring of 300 N/m, at most 10 N) takes the gripper tip, drags it to six points around the arm, waits until the arm is still, and lets go. Then it measures how far the tip moves in the next 2 s: **stays** (< 5 mm), **creeps** (5 to 30 mm) or **drops** (> 30 mm).

The motors run the controller the consoles would run: 20 readings a second, 10 ms bus delay, angles in 4096 steps per turn, currents in 6.5 mA steps capped at 600 mA. The shoulder and elbow get the current that cancels gravity in the pose just read (from the model, `qfrc_bias` at zero speed). The base gets none, and the gripper holds its angle. Within 5° of the end of its safe range a joint switches to holding its angle. It goes free again when the hand pulls it 3° back. The arm starts with the elbow bent. Straight up is a dead point, because pulling the tip cannot bend a straight elbow.

The real arm can be made to differ from the model the controller believes:

```
python free_move.py                                 # model's own numbers
python free_move.py --mass 1.3 --friction 0.06      # links 30 % heavier, stiffer gearbox
python free_move.py --kt 0.8                        # motor 20 % weaker than believed
python free_move.py --strength 0                    # no compensation (Relax), for comparison
python free_move.py --friction-ma 30                # add friction compensation
python free_move.py --scenario limit                # the hand pushes the elbow past its range
python free_move.py --sweep                         # table below (about 20 s)
python free_move.py --viewer                        # watch it: the green ball is the hand
python free_move.py --plot                          # angles, currents, hand force in risultati/
pytest tests                                        # needs pytest
```

What it shows (worst drift over the six points, mm):

| real mass / model | no friction | 0.02 N·m (model) | 0.05 N·m | 0.10 N·m |
|---|---|---|---|---|
| 80 % | 229 drops | 3.6 stays | 3.8 stays | 3.3 stays |
| 100 % | 32 drops | 0.2 stays | 0.4 stays | 0.2 stays |
| 120 % | 276 drops | 3.0 stays | 2.7 stays | 3.0 stays |
| 150 % | 310 drops | 194 drops | 22 creeps | 7.1 creeps |

- With the model's numbers the arm stays everywhere. Holding it takes 0.2 to 1.2 N at the hand and at most ~190 mA (shoulder, arm straight out).
- Gearbox friction is what holds the arm still. With none, even an exact model drifts, because the arm is perfectly balanced. Friction then covers mass errors of about ±20 %. The real friction is the first thing to measure.
- When the arm does fall, it stops at the shoulder's range edge (-115°) and holds there instead of hitting the table.
- A motor 20 % weaker than believed (`--kt 0.8`) drops the arm straight out (the heaviest pose), but not the others.
- Friction compensation must stay below the real friction. 30 mA cancels the model's 0.02 N·m, so the arm floats away after letting go.
- Don't ramp the current up from zero when switching on. With the arm straight out, a 1 s ramp lets it sag 36 mm (11° at the shoulder) before the current catches up. Switching straight from holding to full compensation moves it about 1 mm. From the bent starting pose the ramp costs only 0.5 mm (`--ramp 1`).

### Servo parameters

The Feetech HD1910 values are starting values from the datasheet, not measurements. Change them in the `HD1910` class in `braccio_hd1910_light.py`.

| Parameter | Value |
|---|---|
| Supply | 6 V |
| Torque constant | 0.65 N·m/A |
| Winding resistance | 3.3 Ω |
| Stall torque / no-load speed | 1.18 N·m / 9.2 rad/s |
| Current limit | 2 A |
| Reflected inertia | 0.002 kg·m² |
| Friction: dry / viscous | 0.02 N·m / 0.005 N·m·s/rad |
| Position control: Kp / Kd | 30 V/rad / 0.5 V·s/rad |

## Changelog

**9 December 2026**: `free_move.py`, a test bench for gravity compensation (free move, issue #15) with a pretend hand, and its tests. See [Free move](#free-move-gravity-compensation-with-a-pretend-hand).

**8 December 2026 (2)**: a second set of collision shapes, the part outlines, and options to choose the set and to switch off the table or collisions between parts, with orange / red colours for contacts in the viewer (issue #8). See [Collisions](#collisions).

**8 December 2026**: collisions with the floor and between parts (issue #6). Eleven boxes drawn in `HD1910_light.blend` as `*_collision` objects are exported to `modello_light.json` and added to the XML; see [Collisions](#collisions). The Blender export script is now in the repo (`esporta_da_blender.py`). The three M2 screws still count in the masses and inertias, but their meshes (`spalla__vite_M2x6`, `avambraccio__vite_M2x6_output_J4_001` and `pignone__vite_M2x6_output_J4`, 1.8 MB each) are no longer exported or drawn. The script triangulates with Blender's own triangulation, which changes the left finger slide (`Trapezio.002`, a non-manifold boolean result) from 1.43 to 1.45 g; every other exported part is unchanged.

**5 December 2026**: re-exported from the current CAD (`HD1910_light.blend`) to match the arm as it is printed and assembled now.

| Body | Mass | Change |
|---|---|---|
| base | 68.9 → 82.0 g | thicker `J1_base` plate (6.5 mm); J1 servo sits 1.45 mm higher |
| shoulder (`spalla`) | 33.3 → 34.2 g | `J2_base` replaces `J1_spalla` (mesh `spalla__J1_spalla.stl` removed, `spalla__J2_base.stl` added) |
| upper arm (`braccio`) | 32.0 → 31.8 g | `link_L2.001` touched up |
| forearm (`avambraccio`) | 35.0 → 35.4 g | lighter `link_L2.002` (10.2 → 6.4 g) and new `placca_j3` plate under the J4 servo |
| gripper pinion (`pignone`) | 0.75 → 0.93 g | heavier main gear |
| fingers | unchanged | |

Moving mass above J1 goes from 116.4 to 117.6 g. The static J2 torque with the arm horizontal and a 10 g payload goes from 0.123 to 0.124 N·m (10.5% of stall). The HD1910 parameters, joint ranges and gripper travel are unchanged, so the scripts are unchanged.

