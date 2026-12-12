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

**▶ Drive the real arm from your browser:** the [RoboArm console](https://huggingface.co/spaces/robomotic/roboarm-console) sets up, centres and moves the servos from Chrome, with the USB board plugged into your laptop. Nothing to install; there's a demo mode too.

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
| [`software/console`](software/console) | Terminal console: set servo IDs, centre the joints, move the arm, live readings, servo settings |
| [`software`](software) | Host-side control software |
| [`firmware`](firmware) | Controller firmware |
| [`docs/calibration_dock.md`](docs/calibration_dock.md) | Calibration dock: where it holds the arm, DH table, joint angles in the dock |
| [`docs/images`](docs/images) | Pictures used in the documentation |

## Getting started

1. **Print the parts.** Open `hardware/print/RoboArm_A1_all_parts.3mf` in Bambu Studio (two plates: arm parts and gripper), or slice the STLs with the presets in `hardware/print/profiles/`. See the [print README](hardware/print/README.md).
2. **Get the hardware.** Everything is listed in [`hardware/BOM.csv`](hardware/BOM.csv).
3. **Set the servo IDs.** They all ship with the same ID, so do this before chaining them. Connect one servo at a time to the URT-2 and give the servos IDs 1–4 (J1 to J4) in the tab *1 · Servo IDs* of the [console](software/console/README.md):
   ```
   pip install -r software/console/requirements.txt
   python software/console/roboarm_console.py          # --demo to try it without hardware
   ```
   The same console centres the joints (tab *2 · Centre*: move each servo to 0° before fitting the parts so the arm stands upright), moves the arm, and shows voltage, current and temperature.
4. **Assemble and wire.** Daisy-chain the servos from the base up, leaving a loop at each joint so the cable doesn't pull when the joint turns. Suggested cable lengths are in the BOM.
5. **Try it in simulation.** See the [MuJoCo README](software/simulation/mujoco/README.md):
   ```
   pip install mujoco numpy matplotlib
   python -m mujoco.viewer --mjcf software/simulation/mujoco/braccio_hd1910_light.xml
   ```

## Status

Early prototype. The first arm is assembled and the servo console is ready for hardware testing. The printed parts and the BOM are still being completed, and the PCB and firmware are next.

## License

[Apache License 2.0](LICENSE)
