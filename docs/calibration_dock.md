# Calibration dock: pose, DH table and joint angles

The calibration dock (issue #20) holds the arm in one known pose, whatever tool is mounted on J4. Once the arm is resting in the dock with the torque off, the angles of J1, J2 and J3 are known from the CAD, so each servo can be told what it reads there. This page gives the dock's position, the arm's DH table, and the joint angles in the dock, worked out with the inverse kinematics.

**To calibrate with it:** both consoles have **Calibrate in the dock** on tab **2 · Centre**. Slide the dock onto the base, switch the motors off, lay the arm in it (gripper servo in the fork, facing down) and press the button: the base, shoulder and elbow servos learn that they read +90°, −50° and +130°. The gripper is set separately, from its two ends (*Save closed*, *Save open*). The dock's angles are part of the arm profile (tab 5), so a dock printed or mounted differently can be given its own angles there. See the [web console README](../software/web-console/README.md#the-centre-tab).

![The arm resting in the dock, on the one-piece base for the Waveshare board](images/calibration_dock/dock_render.png)

## Parts

| Part | CAD (`hardware/cad/HD1910_light.blend`) | Printable file |
|---|---|---|
| One-piece base for the Waveshare Bus Servo Adapter (A), with the dovetail for the dock | collection `Base_unica_Waveshare_board` | `hardware/print/Bases/Waveshare driver board compatible/Base with quickrelease docking for Waveshare board.stl` |
| Quick-release calibration dock | collection `Dock_station_removeable` | `hardware/print/Bases/Waveshare driver board compatible/Docking station quickrelease.stl` |

The dock slides onto the base's dovetail on the +y side and comes off when it isn't needed.

## Where the dock holds the arm

All positions are in the **base frame**: origin on the J1 axis at the underside of the top plate (the plate the J1 servo sits on), z up, x and y as in the CAD. The J1 axis is the line x = y = 0.

The dock is a fork that holds the **J4 servo** in the 20 mm band between the plate under the servo and the tool, so it never touches the tool:

- **z:** the plate under the J4 servo is 2 mm wider than the servo on each side, and its rim rests on top of the fork's arms (z = 51.2 mm).
- **Across the fork:** the servo's sides sit between the arms, with 0.2 mm of play per side.
- **Along the fork:** the servo's front face rests against the end wall. With the torque off, the arm's weight keeps it there.

These three contacts fix the **centre of the J4 output face (the tool flange)** at

| | x | y | z |
|---|---|---|---|
| J4 flange centre in the dock [mm] | −16.70 | 79.67 | 25.73 |

![Top view of the base and the dock](images/calibration_dock/dock_top.png)

![Side view in the arm's plane, with the joint angles](images/calibration_dock/dock_side.png)

The forearm hangs exactly vertical in the dock, with the J4 output facing down. The tool, of any kind, hangs below the flange through the open middle of the dock.

## DH table

Standard (distal) Denavit-Hartenberg convention:

T(i−1 → i) = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i)

The lengths come from the CAD export (`software/simulation/mujoco/modello_light.json`) and match the MuJoCo model within 0.02 mm over 300 random poses.

| Joint | d [mm] | a [mm] | α | θ0 (offset) |
|---|---|---|---|---|
| J1 | 61.00 | 0 | +90° | 0° |
| J2 | −16.70 | 104.00 | 180° | +90° |
| J3 | 0 | 0 | +90° | +90° |
| J4 | 102.12 | 0 | 0° | 0° |

- Frame 4 is on the J4 output face (the tool flange). The grip point of the parallel gripper is 20.28 mm further along the tool axis.
- d2 = −16.70 mm is the sideways offset of the forearm and tool from the J1 axis: the J3 and J4 axes run 16.70 mm off the J1 axis, along the J2 axis.
- In the CAD every joint is also 0.011 mm off the x = 0 plane. The table ignores that.

![DH frames on the upright arm](images/calibration_dock/dh_frames.png)

## Two ways to count the angles

The same pose can be given in two ways, which differ only by the offset θ0:

- **DH angles θ:** the joint variable of the DH table above. With these, the upright arm is at θ = (0°, 90°, 90°, 0°).
- **Zero-upright angles q = θ − θ0:** every joint reads 0° when the arm stands straight up. These are the angles used by the MuJoCo model and the console.

Signs (for the q angles):

- **J1:** positive anticlockwise seen from above, about +z, from the +x axis.
- **J2:** about the J2 axis, which points along −y at J1 = 0. Negative J2 leans the upper arm forward, away from the J1 axis on the side the arm faces.
- **J3:** about the J3 axis, along +y at J1 = 0. Positive J3 folds the forearm forward and down.
- **J4:** about the tool axis.

| Pose | DH angles θ1, θ2, θ3 | Zero-upright angles q1, q2, q3 |
|---|---|---|
| Arm upright | 0°, +90°, +90° | 0°, 0°, 0° |
| **In the dock** | **+90°, +40°, +220° (= −140°)** | **+90°, −50°, +130°** |

J4 is not set by the dock (its zero depends on the tool), so it has no value in the table.

## Inverse kinematics in the dock

Closed form, from the flange position p = (x, y, z) = (−16.70, 79.67, 25.73) mm, with H = 61.00, L2 = 104.00, L3 = 102.12, d = 16.70 mm.

**J1.** The arm's plane is offset by d from the J1 axis, so:

- reach in the arm's plane: ρ = √(x² + y² − d²) = 79.67 mm
- q1 = atan2(y, x) − atan2(d, ρ) = 101.84° − 11.84° = **+90.00°**

**J3.** Height of the flange above the J2 axis: h = z − H = −35.27 mm.

- cos q3 = (ρ² + h² − L2² − L3²) / (2 · L2 · L3) = −0.6428
- q3 = +acos(−0.6428) = **+130.00°**

The elbow-up solution (q3 > 0) is the one that fits in the dock.

**J2.**

- q2 = −[atan2(ρ, h) − atan2(L3 sin q3, L2 + L3 cos q3)] = −(113.88° − 63.88°) = **−50.00°**

**Check.** The forward kinematics of (90°, −50°, 130°) puts the flange back at (−16.70, 79.67, 25.73) mm with the tool axis along (0, 0, −1), and the MuJoCo model agrees. With the arm in the dock in MuJoCo, the plate under the J4 servo rests on the fork (0.02 mm), the servo has its 0.2 mm of play, and nothing else touches the dock or the base.

## Accuracy

A printed dock that is 0.2 mm off the CAD moves the angles by about 0.1° (J2, J3) and tilts the forearm by about 0.1°. That is close to the servo's resolution of 0.088° per step:

| Dock error | J2 | J3 |
|---|---|---|
| ±0.2 mm along the fork | −50.00° | 129.89° / 130.11° |
| ±0.2 mm in height | −49.86° / −50.14° | 130.05° / 129.95° |

The dock sits on the base through the dovetail, so its play there adds to these numbers.

## Turning the dock to another side

The whole arm turns about the J1 axis, so a dock turned about z by any angle gives the same J2 and J3 and only changes J1 by that angle. Turned by 90° (dock on +y), J1 is +90°; on +x it would be 0°. The base is not symmetric about the J1 axis (it extends 40 mm towards −y and 50 mm towards +y, and has the connector window on −y), so another side needs its own dovetail.
