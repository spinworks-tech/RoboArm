# RoboArm console

A program that runs in the terminal to set up and drive the arm's four Feetech HD1910M servos over USB, through the Feetech URT-2 board. Use it with the mouse or the keyboard.

| Tab | What it does |
|---|---|
| **1 · Servo IDs** | Finds the servos on the cable and gives each one its ID (Base 1, Shoulder 2, Elbow 3, Gripper 4) |
| **2 · Centre** | Calibrates the arm: tells each servo where its 0° (straight up) is. **Calibrate in the dock** with the arm resting in the [calibration dock](../../docs/calibration_dock.md) (base +90°, shoulder −50°, elbow +130° by default: see the arm profile), or *Save this as 0°* one joint at a time. Calibrating doesn't move the arm; **Stand the arm straight up** then checks it. The gripper is set from its two ends: *Save closed*, then *Save open*; **Measure closing** finds how hard it must close |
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


## What changed recently

| Date | Tab | Change |
|---|---|---|
| 15 Dec 2026 | **2 · Centre** | **Measure closing**: with the gripper empty, finds how much current it needs to close smoothly (stiff rails got a gentle grab stuck, and the console thought it held something). Grabs then close with it to find the object; kept in the arm profile |
| 14 Dec 2026 | **7 · Measure** (new) | Measure how strong the shoulder and elbow motors really are and how much their gears hold back, step by step, then save the result (`~/.config/roboarm/sysid.json`) for the simulator and the web console |
| 13 Dec 2026 | **3 · Move** | The shoulder starts with a 1300 mA strength limit (800 mA stalled it with the arm straight out). A joint that can't reach its target because it uses all the current it is allowed now says so, with what to do |
| 13 Dec 2026 | **6 · Teach** | **Teach a grab**: with the object in the gripper, press *Squeeze (try it)* and set how hard it holds; each waypoint keeps its own strength. Sequence files are now version 3; older files still load |
| 13 Dec 2026 | **6 · Teach** | The gripper can also **grab** (close until it holds something, at a grab strength you set) or **open to** a set opening. Sequence files are now version 2; older files still load |
| 13 Dec 2026 | **6 · Teach** (new) | Teach a sequence of poses and play it back, once or in a loop; save it to a file (issue #25) |
| 13 Dec 2026 | **3 · Move** | **Lowest = here**, **Highest = here** and **No limits**: set a joint's limits where it is |
| 13 Dec 2026 | **5 · Settings** | New **arm profile**: each joint's direction and the dock's angles, kept in `~/.config/roboarm/profile.json` and saved to a file with every servo's calibration. Angle limits work on every joint |
| 13 Dec 2026 | **2 · Centre** | Clearer names: *Calibrate in the dock*, *Save this as 0°*, *Stand the arm straight up*. Calibrating with the centre bracket is gone: the dock replaces it |
| 13 Dec 2026 | all | All four servos count the other way to the simulator; the console now flips them, so + on screen is + in the simulator. If you calibrated in the dock, saved the gripper's ends or set limits before this, do it again (a centre set at 0° stays right) |
| 12 Dec 2026 | **2 · Centre** | **Calibrate in the dock** with the [calibration dock](../../docs/calibration_dock.md) |
| 11 Dec 2026 | **2 · Centre** | The gripper's two ends (*Save closed*, *Save open*) |
| 11 Dec 2026 | **3 · Move** | Force mode pushes the right way (the HD1910M turns against the current's sign) |

The web console has three more tabs, **Camera**, **Free move** and **Gamepad** (an Xbox pad), and calls Teach tab 8: see [its README](../web-console/README.md).

## The tabs, one by one

Use the mouse, or <kbd>Tab</kbd> and <kbd>Enter</kbd>. **Space** stops every motor from anywhere; **q** quits (it asks whether to relax the motors or keep them holding). Everything that saves into a servo asks first.

### 1 · Servo IDs

New servos all come with ID 1, and two servos with the same ID hide each other, so set them up **one at a time**: connect one servo (6 V on), press **Scan** (tick *Search every ID 0-253* if it doesn't show up), select it, pick its joint or type an ID, and press **Give it this ID**. Unplug it, label it, repeat. Then chain them from the base up: Base 1 → Shoulder 2 → Elbow 3 → Gripper 4.

### 2 · Centre

Calibrating tells each servo where its 0° (straight up, as in the simulator) is. It doesn't move the arm, and the servos keep it after power-off.

- **Calibrate in the dock** (recommended): motors off, the arm resting in the [calibration dock](../../docs/calibration_dock.md), gripper servo in the fork facing down. The base, shoulder and elbow learn they are at +90°, −50°, +130° (the dock's angles, in the arm profile).
- **One joint at a time**: nudge it (**−5° −1° +1° +5°**) until it points straight up, then **Save this as 0°**. **Relax** switches its motor off.
- **Go to 0°** before fitting the printed parts, then attach each part pointing straight up.
- **Stand the arm straight up** checks the result: the arm should stand upright and match the simulator.
- **The gripper**, by hand with its motor off: close it tight, **Save closed**; open it all the way, **Save open**. The servo and the console then keep to those two ends.
- **Measure closing** (gripper empty): a grab closes gently until it touches the object, and stiff rails can stop a gentle close on the way, which looks like an object. This opens and closes the gripper slowly, a little harder each time (150, 200, 250 … 600 mA), until it closes smoothly twice. Grabs then close with that current. It is kept in the arm profile, not in the servo. Measure again after changing the rails; if it still drags at 600 mA, the rails need sanding or grease.

### 3 · Move

On the left pick the **joint** and **how to move it** (*Go to an angle*, *Spin at a steady speed*, *Push with a set force*; changing it switches the motor off), then **Hold (motor on)** or **Relax**. Holding never makes the joint jump. On the right:

- the joint's angle, target, speed, current, temperature, allowed range and health;
- **−10 −1 +1 +10** (or <kbd>←</kbd> <kbd>→</kbd>, <kbd>PgDn</kbd> <kbd>PgUp</kbd>), a value field with **Go**, and **Stop here**;
- **slower / faster** (move speed) and **weaker / stronger** (current limit: the shoulder starts at 1300 mA, the others at 800 mA; if a joint can't reach its target because it uses all of it, the hint line says so);
- **Lowest = here**, **Highest = here**, **No limits**: limits for a short cable or something in the way (not the gripper: its ends come from tab 2);
- **Whole arm**: every joint on a bar, with where it is (●), its target (◇) and upright (┼).

In speed and force modes the joint stops by itself before the end of its range.

### 4 · Readings

Every servo's motor state, mode, angle, speed, current, effort, voltage, temperature and health, the total current with a chart of the last 6 s, **Start recording to a file** (a CSV for a spreadsheet, in the folder you started the console from) and **Reset peaks**.

### 5 · Settings

Pick a servo, **Read from servo**, change values, **Save to servo** (it shows old → new and asks). Each setting has a one-line explanation and its factory value; **Fill in factory values** fills them in, *Show advanced settings* shows the rarer ones. Further down, the **arm profile** (each joint's direction, the dock's angles) with **Use these values**, **Back to the built-in values**, and **Save to file** / **Load from file** for the path in the box (see below).

### 6 · Teach

On tab **6 · Teach**, put the arm in a pose (by hand with the motors off, or with tab 3) and press **Add this pose**; repeat for each step. Select a row to move it up or down, replace it with the pose now, go there slowly, set what the gripper does there and how long to wait there. **Gripper here: change** goes through: *leave it*, *Open it* / *Close it* (all the way), *Grab (gentle)* (it closes until it holds something, then keeps squeezing with that waypoint's strength, wherever the object sits; the message box says whether it got hold of something. To teach the strength, hold the object in the gripper, press **Squeeze (try it)**, then *gentler* / *firmer* until it holds firmly without crushing it; the squeeze follows at once, and **Open the gripper** lets go. A gripper that is squeezing keeps squeezing when the replay ends or stops), and *Open to* an opening: **Opening = now** takes the gripper's angle now, **Opening −5° / +5°** adjust it. **Play once** or **Play in a loop** asks first, switches every motor on holding where it is, goes **slowly** to waypoint 1, then moves from waypoint to waypoint with all joints starting and arriving together. **Stop** ends it with the joints holding; STOP (Space) switches every motor off. **slower / faster** sets the fastest joint's top speed (5–60°/s).

Waypoints are angles in the simulator's direction, so a sequence works on any calibrated arm. A pose outside a joint's allowed range can't be added, and a sequence with a waypoint outside it (marked **!**) won't play. The replay ends with the joints holding if a joint loses contact, switches its motor off, changes mode, or doesn't reach a waypoint. The sequence is kept in `~/.config/roboarm/sequence.json`; **Save sequence to file** / **Load from file** use the same format as the web console. The web console's README explains the details: [The Teach tab](../web-console/README.md#the-teach-tab).

### 7 · Measure

Measures your arm so the simulator can behave like it: how strong the **shoulder** and **elbow** motors really are, and how much their gears hold back. It takes about 15 minutes and goes step by step: **1 Get ready**, **2 Shoulder**, **3 Elbow**, **4 Result**. Each step says what will happen. **Next step** and **Back** move between them.

- **Get ready.** Switch on the 6 V supply. Hold the arm and press **Relax shoulder and elbow**, stand the arm straight up by hand, and let go once it balances. **Check the arm** says whether it is ready to start.
- **Shoulder** (7 poses) and **Elbow** (6 poses). **Start** asks first. The shoulder and elbow switch on and hold. Then, at each pose, the motor lets go a little at a time until the arm just starts to sink a degree or two, and moves on to the next pose, lower down. The arm only ever moves downwards, because the shoulder can hardly lift the arm from standing still. Keep a hand close under the forearm. Before the elbow, stand the arm straight up again: the console refuses to start while the shoulder leans forward. The status line shows which pose it is on.
- **If it stops** (the arm drifts more than 6° from a pose, a joint doesn't get where it should, a warning comes up), the joints hold where they are. **Carry on from pose N** continues from the next pose; **Start** begins again. **STOP** (Space) switches every motor off and nothing switches back on: catch the arm. While it measures, the other tabs' buttons wait.
- **Result** says, in plain words, what it found. For example: "Shoulder: its motor gives about 34 % of the force the console counts on", or "Elbow: its gears hold the arm up on their own". **Save the result** keeps it in `~/.config/roboarm/sysid.json`, and the readings themselves stay in `~/.config/roboarm/sysid_logs/`. The web console can read that file. Nothing in the servos changes.

The base isn't measured. `sysid.py` does the same from the command line, with more tests for developers: see [Measuring the arm for the simulator](#measuring-the-arm-for-the-simulator-system-identification).

## Arm profile, and limits for short cables

**Where things are kept.** Centres, the gripper's two ends, angle limits and every other setting on tab 5 are stored **inside the servos**: they stay after power-off, whichever computer or console you use. The **arm profile** holds what the servos can't: which way each joint turns compared with the simulator, and the dock's angles. The terminal console keeps it in `~/.config/roboarm/profile.json`, so a new version of the console keeps it. With no profile, the console uses its built-in values.

**Save profile to file** (tab 5) writes one small file (`roboarm_profile_<date>.json`) with the profile and a copy of every servo's calibration. **Load profile from file** shows what would change and asks first; then it offers to put back the servos' settings, and, separately, their centres (only right for the very same servos: a replaced servo needs calibrating again). Both consoles read and write the same file.

**Limits.** If a cable is short, or a joint must keep away from something, set limits on the **Move** tab: select the joint, move it to the furthest it may go and press **Lowest = here** or **Highest = here** (**No limits** removes them). To type exact angles, use **Lowest / Highest angle allowed** on tab 5. Each save asks first, and is refused if the joint is outside the new range. The console keeps to them as well as the servo: moves are clamped, speed and force modes stop before them, free move pushes back near them, and tab 3's slider ends there. They can only narrow the simulator's safe range. On the gripper they are its two ends, set by *Save closed* / *Save open*: tab 3 then shows the gripper from **open** to **closed**.

## First time with a new arm

1. **IDs.** All new servos come with the same ID. Connect them **one at a time**, open *Servo IDs*, press *Scan*, pick the joint and press *Give it this ID*. Label each servo, then chain them: Base → Shoulder → Elbow → Gripper.
2. **Centre.** Before fitting the printed parts, press *Go to 0°* on each servo and attach the part so that the arm points straight up. If the arm is already assembled, nudge each joint until it points straight up and press *Save this as 0°*. Better: with the [calibration dock](../../docs/calibration_dock.md) on the one-piece base, lay the arm in it with the motors off and press *Calibrate in the dock*: the dock holds the base at +90°, the shoulder at −50° and the elbow at +130°, whatever tool is mounted, and the three are saved at once. Calibrating doesn't move the arm: take it out of the dock and press *Stand the arm straight up* to check it. For the gripper, close it tight and press *Save closed*, then open it all the way and press *Save open*: closed reads +71.4° (as in the simulator), and the two ends become the servo's angle limits.
3. **Limits** (optional). If a cable is short, set the joint's limits on *Move* (*Lowest = here*, *Highest = here*).
4. **Move.** Pick a joint, keep *Go to an angle*, press *Hold* and type an angle. 0° is upright.
5. **Save the profile.** On *Settings*, press *Save to file* under the arm profile, to keep a copy of the calibration.
6. **Teach.** On *Teach*, add a few poses and play them back slowly.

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
- Target angles are kept inside each joint's allowed range: the MuJoCo model's safe range, narrowed by the joint's limits (the gripper: its two calibrated ends).
- In speed and force modes the console stops the joint before it reaches the end of its range.
- A replay (Teach) refuses waypoints outside the allowed range, goes slowly to its first waypoint, and stops with the joints holding if a joint is lost, switches off or doesn't arrive. A joint that stops 2–4° short without pushing hard (friction in its gears) doesn't stop it: the console says so and carries on.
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

### Measuring the arm for the simulator (system identification)

`sysid.py` measures how the real joints behave, so the MuJoCo model can be fitted to them (`software/simulation/mujoco/sysid_fit.py`). It moves one joint at a time (shoulder or elbow; the base only with `--base-ok`, once its servo lead is long enough to twist it) while the others hold, and saves every reading to a JSON file in `software/simulation/mujoco/sysid_logs/`. It has the same safety rules as `measure_free_move.py`. It refuses to start unless each joint is at least 15° inside its safe range and the arm is well above the table. A first start upright is fine. Every target stays inside those limits, and every return to a start angle is checked. On any problem or Ctrl+C the joints hold where they are. Keep a hand close under the arm and the 6 V supply on.

```
python sysid.py rate                      # how many readings a second the bus gives (nothing moves)
python sysid.py poses --joint J2          # shoulder (7 poses), then --joint J3 (6): the current below which it lets the arm down
python sysid.py sweep --joint J2          # slow moves at 4 speeds, back and forth (also J3)
python sysid.py steps --joint J2          # short pushes in force mode (also J3)
python sysid.py sweep --joint J2 --demo   # on the simulated arm
```

`poses` only lets the joint down, never lifts it back: the real shoulder lets down easily but hardly lifts from standing still (14 December 2026). Each pose is lower than the last, and if a run stops, `--from-pose N` carries on from pose N. It stops if the tested joint drifts more than 6° from its pose, and moves on to the next pose if the joint creeps the wrong way.

Then, in `software/simulation/mujoco`: `python sysid_fit.py` (see that folder's README). Weigh the printed parts first: the fit can only tell the motor's strength apart from the arm's weight if the model's masses are right.

### Factory values (read from a new HD1910M, firmware 3.46)

P 32, D 40, I 0 · angle limits 0-4095 (no limit) · current limit 500 × 6.5 mA = 3250 mA · maximum power 100 % · shut-off 80 °C · voltage 4.0-10.0 V · over-current delay 2 s · dead zone 1 step · mode 4 (undocumented factory mode).

The *Settings* tab shows these next to each value and can fill them back in.

## Learning to push, then grasp (`rl/`, experimental, console only)

The arm has no wrist, so a box wider than the open gripper must be pushed until a narrow side faces the fingers. `rl/` holds a policy that learned where to push, in the MuJoCo simulator (nothing here has run on the real arm yet; no web twin).

- **Result in the simulator** (arm model, 100 episodes, seed 77, with the rule that the forearm may not press on the box): 98 % of boxes reach a pose where the gripper can take them. Far starts (160 to 175 mm) can still creep past the 215 mm edge, because the arm can only push from the base side. A different pusher shape would be the next fix, not another reward.
- **Policy:** `~/.config/roboarm/push_policy_arm3_latest.npz`. Training is done on cheap CPU machines in the cloud, never on a laptop.
- **Test on the real arm:** [`rl/REAL_ARM_PROTOCOL.md`](rl/REAL_ARM_PROTOCOL.md): stages 0 to 6 with pass lines, safety rules and what to log (always the pusher's approach angles). Still to build first: `perception.py` (D415), `real_env.py` (the real-arm world) and a camera-to-table calibration good to a few mm.
- **Hardware:** the policy and the camera step are light, so the Linux PC that drives the arm is enough for stages 0 to 5. A Raspberry Pi 4 can run the SO-ARM102 reset arm, but would struggle with the MuJoCo reach checks, the D415 driver build and the fine-tuning in stage 6 (an estimate, not measured). If one small computer must do everything, take a Pi 5 or a mini PC, and test it first.
- **Simulator checks:** `simulation/mujoco/kick_diag.py` (objects thrown), `drift_diag.py` (outward drift and approach angles), `reach_clear.py` (what the clearance rule refuses).

## References

- FeetechURT2 test bench (separate project): earlier HD1910M findings: HLS layout, speed unit, EEPROM lock, mode 4
- [HLS memory table](https://aifitlab-wiki.super.site/feetech-servo-motor-docs/feetech-hls-servo-memory-table-analysis)
- [ElRobotSysId](https://github.com/robomotic/ElRobotSysId): STS3215 register notes and servo model
