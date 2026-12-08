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

The arm collides with the floor and with itself. The meshes are only for display: each part has one or two boxes that cover it, drawn in Blender and exported with the rest of the CAD.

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

The boxes always contain the real parts. For the floor, over every pose in the joint limits (2.5° steps, gripper open, centred and closed), no pose puts a part into the floor while its boxes stay above it, and the boxes reach at most 7.4 mm lower than the real parts. To see them in the MuJoCo viewer, turn on geom group 3 (key `3`).

### Updating the model from the CAD

1. Open [`hardware/cad/HD1910_light.blend`](../../../hardware/cad/HD1910_light.blend) in Blender with the arm upright (every joint at zero).
2. In the Scripting tab, open `esporta_da_blender.py` from this folder and run it. It rewrites `modello_light.json` and `meshes/` here and doesn't change the `.blend` file.
3. Run `python braccio_hd1910_light.py` to rebuild `braccio_hd1910_light.xml`.

To add or change a collision shape, add a mesh in Blender whose name ends in `_collision` (for example `avambraccio_testa_collision`) and parent it to the body's reference empty: `rot_J1` for the shoulder, `rot_J2` for the upper arm, `rot_J3` for the forearm, `slitta_dx` / `slitta_sx` for the fingers. The base has no empty: parent its shapes to `J1_base`. The custom property `mj_tipo` sets the shape (`box`, `cylinder`, `capsule` or `sphere`; default `box`), and the size comes from the object's dimensions, with cylinders and capsules along their local z axis. The existing shapes are in the `Collisioni` collection. The `_collision` suffix is the same convention LinkForge uses, so the shapes would carry over if the arm is later exported as URDF.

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

