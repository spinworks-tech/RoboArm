# MuJoCo simulation

MuJoCo model of the RoboArm (`braccio_hd1910_light`): 3 joints plus a rack-and-pinion gripper, driven by 4 Feetech HD1910 servos. Full notes in Italian are in [`LEGGIMI.txt`](LEGGIMI.txt).

## Files

| File | What it is |
|---|---|
| `braccio_hd1910_light.xml` | MJCF model, ready to open |
| `meshes/` | 20 STL meshes (in metres) used by the XML; keep the folder next to the XML |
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
