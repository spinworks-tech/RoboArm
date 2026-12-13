# RoboArm console

A program that runs in the terminal to set up and drive the arm's four Feetech HD1910M servos over USB, through the Feetech URT-2 board. Use it with the mouse or the keyboard.

| Tab | What it does |
|---|---|
| **1 · Servo IDs** | Finds the servos on the cable and gives each one its ID (Base 1, Shoulder 2, Elbow 3, Gripper 4) |
| **2 · Centre** | Calibrates the arm: tells each servo where its 0° (straight up) is. **Calibrate in the dock** with the arm resting in the [calibration dock](../../docs/calibration_dock.md) (base +90°, shoulder −50°, elbow +130° by default: see the arm profile), **Calibrate with the bracket** with the [centre bracket](../../hardware/print/README.md#centre-bracket) on, or *Save this as 0°* one joint at a time. Calibrating doesn't move the arm; **Stand the arm straight up** then checks it. The gripper is set from its two ends: *Save closed*, then *Save open* |
| **3 · Move** | Drives one joint to an angle, at a steady speed, or with a set force, and shows the whole arm |
| **4 · Readings** | Live angle, speed, current, effort, voltage, temperature and health of every servo; records them to a CSV file |
| **5 · Settings** | Stiffness and damping (P, D, I), angle limits, current and power limits, temperature and voltage limits. The **arm profile**: each joint's direction and the dock's angles, saved to and loaded from a file with every servo's calibration |
| **6 · Teach** | Teach the arm a sequence of poses (waypoints) and play it back, once or in a loop; save it to a file. (Tab 8 in the web console) |

**Space stops every motor at any time.** The red button at the top does the same.

The same console also runs as a web page in Chrome, with nothing to install: see [`../web-console`](../web-console).

## Install and run

Python 3.9 or newer.

```
pip install -r requirements.txt
python roboarm_console.py            # finds the URT-2 board by itself
python roboarm_console.py --demo     # simulated arm: try everything without hardware
python roboarm_console.py --check    # print what is on the cable and exit (changes nothing)
python roboarm_console.py --port COM5
```

With [uv](https://docs.astral.sh/uv/) and the repository's `.venv`, install the requirements into it once, then run:

```
uv pip install -r requirements.txt
uv run python roboarm_console.py
```

- **Linux:** the board appears as `/dev/ttyACM0` (CH343 chip, USB ID `1a86:55d3`). Your user must be in the `dialout` group. Some USB cables only carry power: if `lsusb` does not list `1a86:55d3`, try another cable.
- **Windows:** pass the COM port with `--port`.
- The servos must have their own power supply (6 V) to move. Powered only through the USB board they answer at about 4 V: enough to read them and set their IDs, but not to drive the arm.


## Arm profile, and limits for short cables

**Where things are kept.** Centres, the gripper's two ends, angle limits and every other setting on tab 5 are stored **inside the servos**: they stay after power-off, whichever computer or console you use. The **arm profile** holds what the servos can't: which way each joint turns compared with the simulator, and the dock's angles. The terminal console keeps it in `~/.config/roboarm/profile.json`, so a new version of the console keeps it. With no profile, the console uses its built-in values.

**Save profile to file** (tab 5) writes one small file (`roboarm_profile_<date>.json`) with the profile and a copy of every servo's calibration. **Load profile from file** shows what would change and asks first; then it offers to put back the servos' settings, and, separately, their centres (only right for the very same servos: a replaced servo needs calibrating again). Both consoles read and write the same file.

**Limits.** If a cable is short, or a joint must keep away from something, set limits on the **Move** tab: select the joint, move it to the furthest it may go and press **Lowest = here** or **Highest = here** (**No limits** removes them). To type exact angles, use **Lowest / Highest angle allowed** on tab 5. Each save asks first, and is refused if the joint is outside the new range. The console keeps to them as well as the servo: moves are clamped, speed and force modes stop before them, free move pushes back near them, and tab 3's slider ends there. They can only narrow the simulator's safe range. On the gripper they are its two ends, set by *Save closed* / *Save open*: tab 3 then shows the gripper from **open** to **closed**.

## Teach and replay

On tab **6 · Teach**, put the arm in a pose (by hand with the motors off, or with tab 3) and press **Add this pose**; repeat for each step. Select a row to move it up or down, replace it with the pose now, go there slowly, set what the gripper does there (open, close, or leave it) and how long to wait there. **Play once** or **Play in a loop** asks first, switches every motor on holding where it is, goes **slowly** to waypoint 1, then moves from waypoint to waypoint with all joints starting and arriving together. **Stop** ends it with the joints holding; STOP (Space) switches every motor off. **slower / faster** sets the fastest joint's top speed (5–60°/s).

Waypoints are angles in the simulator's direction, so a sequence works on any calibrated arm. A pose outside a joint's allowed range can't be added, and a sequence with a waypoint outside it (marked **!**) won't play. The replay ends with the joints holding if a joint loses contact, switches its motor off, changes mode, or doesn't reach a waypoint. The sequence is kept in `~/.config/roboarm/sequence.json`; **Save sequence to file** / **Load from file** use the same format as the web console. The web console's README explains the details: [The Teach tab](../web-console/README.md#the-teach-tab).

## First time with a new arm

1. **IDs.** All new servos come with the same ID. Connect them **one at a time**, open *Servo IDs*, press *Scan*, pick the joint and press *Give it this ID*. Label each servo, then chain them: Base → Shoulder → Elbow → Gripper.
2. **Centre.** Before fitting the printed parts, press *Go to 0°* on each servo and attach the part so that the arm points straight up. If the arm is already assembled, nudge each joint until it points straight up and press *Save this as 0°*. With the [centre bracket](../../hardware/print/README.md#centre-bracket) on, press *Calibrate with the bracket* instead: it saves the base, shoulder and elbow at once. With the [calibration dock](../../docs/calibration_dock.md) on the one-piece base, lay the arm in it with the motors off and press *Calibrate in the dock*: the dock holds the base at +90°, the shoulder at −50° and the elbow at +130°, whatever tool is mounted. Calibrating doesn't move the arm: take it out of the dock (or the bracket off) and press *Stand the arm straight up* to check it. For the gripper, close it tight and press *Save closed*, then open it all the way and press *Save open*: closed reads +71.4° (as in the simulator), and the two ends become the servo's angle limits.
3. **Move.** Pick a joint, keep *Go to an angle*, press *Hold* and type an angle. 0° is upright.

## How it works

| File | Contents |
|---|---|
| `hd1910.py` | HD1910M register map (Feetech HLS layout), the serial link, and the simulated servo used by `--demo` and the tests |
| `arm.py` | The arm: joint names and safe ranges, moving, centring, IDs, settings, recording, free move, teach and replay. No screen code |
| `roboarm_console.py` | The screens ([Textual](https://textual.textualize.io/)) and the command line |
| `tests/` | `pytest tests`: the arm logic and the screens, run against the simulated arm |

**Safety built in:**
- Switching a motor on holds the joint where it is, so nothing jumps.
- Changing mode switches the motor off first.
- Target angles are kept inside each joint's safe range, the same range as the MuJoCo model.
- In speed and force modes the console stops the joint before it reaches the end of its range.
- On quit you choose between relaxing the motors and keeping them holding. Relaxing also restores the servo's original mode.

**Units:** angles are degrees from upright (servo step 2048 = 0°, 4096 steps per turn). One speed unit is about 50 steps/s (4.4°/s). Current is in mA (6.5 mA per unit).

### Centring and the position offset

The STS servos (e.g. STS3215) have a "set this as the middle" command. The HLS table used by the HD1910M doesn't document one. So *Save this as 0°* writes the **position offset** (address 31) instead. It isn't yet confirmed on the HD1910M which bit holds the offset's sign (bit 15 per the HLS table, bit 11 on STS servos), or which direction the servo applies it in. The console therefore tries each possibility, checks the servo's own position reading after each one, and puts the old offset back if none gives 0°. The message after saving says which encoding worked.

**Found on the first arm (11 December 2026):** the shoulder's saved offset reads `0x8384` (900 steps, sign in **bit 15**) and the arm reads 0° upright, so the HD1910M uses bit 15, as the HLS table says. The console keeps trying all four encodings anyway.

### Force mode: the current's direction

On the HD1910M a **positive current turns the joint towards negative angles**, the opposite of its own position reading. This was measured on the shoulder and felt on the elbow on 11 December 2026. It is the servo's convention, not the way it is mounted, so it is the same on every joint. `CURRENT_SIGN = -1` in `hd1910.py` (and `hd1910.js`) records it, and `arm.py` multiplies every current it sends by it. So a **+** force on screen pushes towards **+** angles, and Force mode's stop before the end of the range watches the correct end. The simulated servos turn the same way.

`measure_free_move.py` measures this, and what Free move needs, on the real arm. It refuses to start unless the shoulder and elbow are at least 15° inside their safe range, and it stops at once if a joint leaves that range or doesn't get back to its start angle:

```
python measure_free_move.py --direction            # from upright: which way does + current turn the shoulder?
python measure_free_move.py                        # arm leaning out: the current that carries the shoulder
python measure_free_move.py --demo                 # on the simulated arm
```

### Factory values (read from a new HD1910M, firmware 3.46)

P 32, D 40, I 0 · angle limits 0-4095 (no limit) · current limit 500 × 6.5 mA = 3250 mA · maximum power 100 % · shut-off 80 °C · voltage 4.0-10.0 V · over-current delay 2 s · dead zone 1 step · mode 4 (undocumented factory mode).

The *Settings* tab shows these next to each value and can fill them back in.

## References

- FeetechURT2 test bench (separate project): earlier HD1910M findings: HLS layout, speed unit, EEPROM lock, mode 4
- [HLS memory table](https://aifitlab-wiki.super.site/feetech-servo-motor-docs/feetech-hls-servo-memory-table-analysis)
- [ElRobotSysId](https://github.com/robomotic/ElRobotSysId): STS3215 register notes and servo model
