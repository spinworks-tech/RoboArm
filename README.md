# RoboArm

**Our open source desktop robot arm.** A small 3-joint arm with a rack-and-pinion gripper, made from 3D-printed PLA parts and four Feetech HD1910 coreless bus servos. The repository holds everything needed to build it: printable parts, the bill of materials, a MuJoCo simulation, a console to set up and drive the servos, and (soon) the electronics and firmware.

<table>
  <tr>
    <td align="center"><img src="docs/images/arm_prototype.jpg" alt="First RoboArm prototype on the bench" height="420"></td>
    <td align="center"><img src="docs/images/mujoco_model.png" alt="RoboArm model in the MuJoCo simulator" height="420"></td>
  </tr>
  <tr>
    <td align="center"><em>First prototype, printed in white PLA</em></td>
    <td align="center"><em>The same arm in the MuJoCo simulator</em></td>
  </tr>
</table>

**▶ Try it in your browser:** the [RoboArm playground](https://huggingface.co/spaces/robomotic/roboarm-playground) on Hugging Face lets you move the joints and drag a target for inverse kinematics, using the real MuJoCo model running in WebAssembly.

**▶ Drive the real arm from your browser:** the [RoboArm console](https://huggingface.co/spaces/robomotic/roboarm-console) sets up, calibrates and moves the servos from Chrome, with the USB board plugged into your laptop: move the arm by hand with *Free move*, drive it with an Xbox gamepad, teach it a sequence of poses and play it back, and compare it with the simulator over a webcam picture. Nothing to install; there's a demo mode too.

## At a glance

| | |
|---|---|
| **Joints** | J1 base yaw (±180°), J2 shoulder (±120°), J3 elbow (±149°), J4 gripper |
| **Reach** | 104 mm upper arm + 104 mm forearm, gripper at the end |
| **Gripper** | Two fingers on racks driven by one pinion (module 0.5, 20 teeth): 5 mm of finger travel per radian |
| **Servos** | 4 × [Feetech HD1910](https://openelab.io/products/feetech-hd1910-microduck-coreless-servo): coreless, metal gears, 360° magnetic encoder (4096 steps), TTL bus with position, speed, load, current and temperature feedback |
| **Bus** | All servos daisy-chained on one TTL serial bus, connected to a PC through a Feetech URT-2 USB adapter |
| **Power** | 6 V (servo range 4.8–8.4 V) |
| **Structure** | 3D-printed PLA, sliced for a Bambu Lab A1 |
| **Payload** | ~140 g at the fingers, keeping the shoulder at half its stall torque (from the simulation) |

## How it works

The arm is a vertical chain. The **base servo (J1)** rotates the whole arm around the vertical axis. The **shoulder (J2)** and **elbow (J3)** servos sit at the joints and swing the two 104 mm links in the same plane. The **gripper servo (J4)** at the end turns a small pinion that pushes two racks in opposite directions, so both fingers open and close together.

Each servo has two bus connectors, so one cable runs from the URT-2 adapter to the base servo and then hops from servo to servo up the arm. Every servo has its own ID (1–4) on the bus, and reports its position, load and temperature back to the PC.

## Repository layout

| Folder | Contents |
|---|---|
| [`hardware/BOM.csv`](hardware/BOM.csv) | Bill of materials: servos, printed parts, electronics, cable lengths, fasteners |
| [`hardware/print`](hardware/print) | Printable STL parts, Bambu Studio project and print presets |
| [`hardware/pcb`](hardware/pcb) | Electronics and PCB design |
| [`software/simulation/mujoco`](software/simulation/mujoco) | MuJoCo model of the arm, with servo model and simulation scripts |
| [`software/web`](software/web) | Browser playground (forward/inverse kinematics with MuJoCo WASM), published as a Hugging Face Space |
| [`software/web-console`](software/web-console) | Web console (Chrome, over USB): servo IDs, calibration, moving, readings, settings, camera overlay, free move, teach and replay, gamepad. [Online](https://huggingface.co/spaces/robomotic/roboarm-console) |
| [`software/console`](software/console) | Terminal console: the same, without the camera, free move and gamepad tabs |
| [`software`](software) | Host-side control software |
| [`firmware`](firmware) | Controller firmware |
| [`docs/calibration_dock.md`](docs/calibration_dock.md) | Calibration dock: where it holds the arm, DH table, joint angles in the dock |
| [`docs/images`](docs/images) | Pictures used in the documentation |

## Getting started

1. **Print the parts.** Open `hardware/print/RoboArm_A1_all_parts.3mf` in Bambu Studio (two plates: arm parts and gripper), or slice the STLs with the presets in `hardware/print/profiles/`. See the [print README](hardware/print/README.md).
2. **Get the hardware.** Everything is listed in [`hardware/BOM.csv`](hardware/BOM.csv).
3. **Open a console.** The [web console](https://huggingface.co/spaces/robomotic/roboarm-console) runs in Chrome or Edge with nothing to install ([README](software/web-console/README.md)); press *Try the demo* to learn it without hardware. The [terminal console](software/console/README.md) does the same from Python:
   ```
   pip install -r software/console/requirements.txt
   python software/console/roboarm_console.py          # --demo to try it without hardware
   ```
4. **Set the servo IDs** (tab *1 · Servo IDs*). They all ship with the same ID, so connect one servo at a time to the USB board and give them IDs 1–4 (base, shoulder, elbow, gripper), before chaining them.
5. **Assemble and wire.** Daisy-chain the servos from the base up, leaving a loop at each joint so the cable doesn't pull when the joint turns. Suggested cable lengths are in the BOM. (To fit the parts at a known angle, press *Go to 0°* on tab *2 · Centre* first and attach each part pointing straight up.)
6. **Calibrate** (tab *2 · Centre*). Lay the arm in the [calibration dock](docs/calibration_dock.md) with the motors off and press *Calibrate in the dock*. Then close the gripper tight (*Save closed*) and open it fully (*Save open*). *Stand the arm straight up* checks the result against the simulator.
7. **Move it.** Tab *3 · Move* drives each joint (and sets limits for short cables), *4 · Readings* shows voltage, current and temperature, *5 · Settings* holds the servo settings and saves the arm profile to a file. In the web console, *7 · Free move* lets you push the arm around by hand, and *8 · Teach* (tab 6 in the terminal console) records poses and plays them back.
8. **Try it in simulation.** See the [MuJoCo README](software/simulation/mujoco/README.md):
   ```
   pip install mujoco numpy matplotlib
   python -m mujoco.viewer --mjcf software/simulation/mujoco/braccio_hd1910_light.xml
   ```

## Status

Early prototype. The first arm is assembled and driven by the consoles: servo IDs, centring, moving, readings and settings have been used on it. Calibration in the dock and Free move are being tuned on it, and Teach is new and still to be tried on the real arm. The printed parts and the BOM are still being completed, and the PCB and firmware are next.

## License

[Apache License 2.0](LICENSE)
