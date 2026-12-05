# MuJoCo simulation

MuJoCo model of the RoboArm (`braccio_hd1910_light`): 3 joints plus a rack-and-pinion gripper, driven by 4 Feetech HD1910 servos. Full notes in Italian are in [`LEGGIMI.txt`](LEGGIMI.txt).

## Files

| File | What it is |
|---|---|
| `braccio_hd1910_light.xml` | MJCF model, ready to open |
| `meshes/` | 21 STL meshes (in metres) used by the XML; keep the folder next to the XML |
| `modello_light.json` | Masses, centres of mass, inertias, axes and gripper travel exported from the Blender CAD |
| `braccio_hd1910_light.py` | Servo model and simulation; also regenerates the XML from the JSON |
| `loop_forze.py` | Repeats a motion sequence; push the arm with the mouse |

## Quick start

Python 3.10 or newer:

```
pip install mujoco numpy matplotlib
python -m mujoco.viewer --mjcf braccio_hd1910_light.xml   # view the model (no motors)
python loop_forze.py                                      # looping motion, apply forces with the mouse
python braccio_hd1910_light.py                            # static torques + simulation, plot in risultati/
```

## Model

- **J1** base, yaw around z (±180°)
- **J2** shoulder (±120°)
- **J3** elbow (±149°)
- **J4** gripper pinion (module 0.5, 20 teeth, 5 mm pitch radius); the two fingers slide 5 mm per radian of J4
- Upper arm and forearm are 104 mm long; default payload 10 g at the fingers

The HD1910 parameters in the scripts are starting values, not measurements.

## Changelog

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

