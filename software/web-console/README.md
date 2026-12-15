# RoboArm web console

The [terminal console](../console) as a web page. Set up, centre, move and monitor the arm's four HD1910M servos from **Chrome or Edge on a laptop**, with the servo USB board plugged into the laptop. Nothing to install.

| Tab | What it does |
|---|---|
| **1 · Servo IDs** | Finds the servos on the cable and gives each one its ID (Base 1, Shoulder 2, Elbow 3, Gripper 4) |
| **2 · Centre** | Calibrates the arm: tells each servo where its 0° (straight up) is. **Calibrate in the dock** with the arm resting in the [calibration dock](../../docs/calibration_dock.md) (base +90°, shoulder −50°, elbow +130° by default: see the arm profile), or *Save this as 0°* one joint at a time. Calibrating doesn't move the arm; **Stand the arm straight up** then checks it. The gripper is set from its two ends: *Save closed*, then *Save open*; **Measure closing** finds how hard it must close |
| **3 · Move** | All four joints at once, each with a motor switch, *Angle / Speed / Force* buttons and a slider |
| **4 · Readings** | Live angle, speed, current, effort, voltage, temperature and health of every servo, a chart of the total current, and recording to a CSV file |
| **5 · Settings** | Stiffness and damping (P, D, I), angle limits, current and power limits, temperature and voltage limits. The **arm profile**: each joint's direction and the dock's angles, saved to and loaded from a file with every servo's calibration |
| **6 · Camera** | A webcam picture next to (or under) the MuJoCo model of the arm, which copies the real arm's angles: see at a glance whether the real arm is where the model thinks it is |
| **7 · Free move** | The motors carry the arm's weight: push it by hand to any position, and it stays there when you let go |
| **8 · Teach** | Teach the arm a sequence of poses (waypoints) and play it back, once or in a loop; save it to a file |
| **9 · Gamepad** | Drive the arm with an Xbox gamepad: the sticks move the gripper's tip, the triggers squeeze and open, the pad rumbles when it grips something; save waypoints and play them from the pad |

**The Space key stops every motor at any time.** The red button at the top does the same.

## What changed recently

| Date | Tab | Change |
|---|---|---|
| 15 Dec 2026 | **9 · Gamepad** | **Record only part of the camera picture**, for privacy: tick the box, then drag the frame around what you want to show |
| 15 Dec 2026 | **2 · Centre** | **Measure closing**: with the gripper empty, finds how much current it needs to close smoothly (stiff rails got a gentle grab stuck, and the console thought it held something). Grabs then close with it to find the object; kept in the arm profile |
| 13 Dec 2026 | **3 · Move** | The shoulder starts with a 1300 mA strength limit (800 mA stalled it with the arm straight out). A joint that can't reach its target because it uses all the current it is allowed now says so, with what to do |
| 13 Dec 2026 | **9 · Gamepad** | Shows the **simulated arm** copying the real one as you drive; **on top of the camera picture** if the camera was lined up on tab 6 |
| 13 Dec 2026 | **9 · Gamepad** (new) | Drive the arm with an Xbox pad, in crane or table mode, with the squeeze on the triggers, rumble, and waypoints saved and played from the pad |
| 13 Dec 2026 | **8 · Teach** | **Teach a grab**: with the object in the gripper, press *Squeeze* and set how hard it holds; each waypoint keeps its own strength. Sequence files are now version 3; older files still load |
| 13 Dec 2026 | **8 · Teach** | The gripper can also **grab** (close until it holds something, at a grab strength you set) or **open to** a set opening. Sequence files are now version 2; older files still load |
| 13 Dec 2026 | **8 · Teach** (new) | Teach a sequence of poses and play it back, once or in a loop; save it to a file (issue #25) |
| 13 Dec 2026 | **3 · Move** | Each joint has a **Limits** panel: *Lowest = here*, *Highest = here*, or type the two angles. The joint's slider then ends at its limits |
| 13 Dec 2026 | **5 · Settings** | New **arm profile**: each joint's direction and the dock's angles, kept in the browser and saved to a file with every servo's calibration. Angle limits now work on every joint, not just the gripper |
| 13 Dec 2026 | **2 · Centre** | Clearer names: *Calibrate in the dock*, *Save this as 0°*, *Stand the arm straight up*. Calibrating with the centre bracket is gone: the dock replaces it |
| 13 Dec 2026 | all | All four servos count the other way to the simulator; the console now flips them, so + on screen is + in the simulator. If you calibrated in the dock, saved the gripper's ends or set limits before this, do it again (a centre set at 0° stays right) |
| 13 Dec 2026 | **7 · Free move** | The weight setting starts at 155 % |
| 12 Dec 2026 | **2 · Centre** | **Calibrate in the dock**: the arm resting in the [calibration dock](../../docs/calibration_dock.md) sets the base, shoulder and elbow in one go |
| 11 Dec 2026 | **2 · Centre** | The gripper's two ends (*Save closed*, *Save open*) |
| 11 Dec 2026 | **3 · Move**, **7 · Free move** | Force mode pushes the right way (the HD1910M turns against the current's sign) |
| 9 Dec 2026 | **6 · Camera**, **7 · Free move** (new) | The MuJoCo arm over a webcam picture; gravity compensation |
| 9 Dec 2026 | **3 · Move** | Rebuilt: one row per joint, all visible at once, with sliders and keys |

## The tabs, one by one

### The Servo IDs tab

Every servo needs its own ID on the cable: Base 1, Shoulder 2, Elbow 3, Gripper 4. New servos all come with ID 1, and two servos with the same ID hide each other, so set them up **one at a time**:

1. Connect one servo to the USB board, with the 6 V supply on, and press **Scan**. (Tick *Search every ID 0–253* if it doesn't show up.)
2. Select it in the list, pick its joint, and press **Give it this ID** (or type any ID). The page asks first; the ID is saved inside the servo.
3. Unplug it, label it, and repeat with the next one. Then chain them from the base up.

### The Centre tab

Calibrating tells each servo where its 0° is (0° = the joint points straight up, as in the simulator). It never moves the arm, and the servos keep it after power-off. Every button asks first. Pick one way:

- **Calibrate in the dock** (recommended): slide the [calibration dock](../../docs/calibration_dock.md) onto the base, switch the motors off, and lay the arm in it with the gripper servo in the fork, facing down. The base, shoulder and elbow learn that they are at +90°, −50° and +130° (the dock's angles, in the arm profile on tab 5).
- **One joint at a time**: nudge it with **−5° −1° +1° +5°** until it points straight up, then **Save this as 0°**. **Relax** switches its motor off again.
- **Go to 0°** before the printed parts are fitted: then attach each part pointing straight up.

To check, take the arm out of the dock and press **Stand the arm straight up**: it should stand upright and match the simulator.

**The gripper** has no "straight up", so it is set from its two ends, by hand with its motor off: close it tight and press **Save closed**, then open it all the way and press **Save open**. The servo then never drives it past these ends (open stops 2° short, so the motor never stalls on it), and the console keeps to them too.

**Measure closing** (gripper empty): a grab closes gently until it touches the object, and stiff rails can stop a gentle close on the way, which looks like an object. This opens and closes the gripper slowly, a little harder each time (150, 200, 250 … 600 mA), until it closes smoothly twice. Grabs (Teach, Gamepad) then close with that current. It is kept in the arm profile (in this browser, and in the profile file), not in the servo. Measure again after changing the rails; if it still drags at 600 mA, the rails need sanding or grease.

### The Move tab

Every joint has its own row, so there is nothing to switch between. The toolbar at the top has **Hold all**, **Relax all** and **Stand straight up (all to 0°)**.

- **Motor** switch: on = the joint holds where it is (it never jumps) and can be moved; off = relaxed.
- **Angle / Speed / Force**: how the slider drives the joint. Changing it switches the motor off first.
  - **Angle**: drag the slider to where the joint should go. The green mark under the slider is where the joint is now. With the motor off the slider follows the joint (handy when you move it by hand) and can't be dragged.
  - **Speed**: the slider is a joystick. Hold it to spin, further = faster; let go and the joint stops.
  - **Force**: the slider sets how hard the joint pushes. It keeps pushing until you press **Stop**.
  - In speed and force modes the joint stops by itself before the end of its range.
- **− / +**, the number field, **Stop** and **0°** next to each slider.
- **Move speed & strength**: how fast the joint moves to a new angle, and the most current it may use (lower = gentler). The shoulder starts at 1300 mA, because it lifts the whole arm; the others at 800 mA. It goes back to these when you reconnect. If a joint can't reach its target because it already uses all of it, its row says so in orange (and the message box too): raise the strength limit, or check that nothing is in the way.
- **Limits** (base, shoulder, elbow): for a short cable or something in the way. Move the joint to the furthest it may go and press **Lowest = here** or **Highest = here**, or type both angles and press **Save**. **No limits** gives back the full range. Each save asks first and is stored in the servo; the slider then ends at the limits. The gripper's ends come from tab 2.

Keys: <kbd>1</kbd>–<kbd>4</kbd> select a joint, <kbd>←</kbd> <kbd>→</kbd> move it, <kbd>A</kbd> <kbd>S</kbd> <kbd>F</kbd> pick the mode, <kbd>H</kbd> / <kbd>R</kbd> hold / relax. The full list is under [Shortcuts](#shortcuts).

### The Readings tab

A table of every servo: motor on or off, mode, angle, speed, current, effort, supply voltage, temperature and health (*OK*, or what is wrong: voltage low, getting hot, overload…). Below it, the total current of the arm and a chart of the last 6 seconds. **Start recording** keeps every reading; **Stop recording and download** saves them as a CSV file for a spreadsheet. **Reset peaks** clears the highest currents seen.

### The Settings tab

Settings stored inside each servo. Pick a servo, press **Read from servo**, change a value, then **Save to servo** (it asks first, showing old → new). Each setting is explained in one sentence next to it, with its factory value. *Show advanced settings* adds the rarer ones; **Fill in factory values** puts the factory values back in the fields (still to be saved).

- Stiffness and damping take effect at once.
- **Lowest / Highest angle allowed** are the same limits as on tab 3 (and the gripper's two ends).

**Arm profile**, further down: which way each joint turns compared with the simulator, and the dock's angles. Change them and press **Use these values**, or **Back to the built-in values**. **Save profile to file** / **Load profile from file**: see [Arm profile, and limits for short cables](#arm-profile-and-limits-for-short-cables).

### The Camera tab

Real arm and simulated arm, side by side or one on top of the other (sim-to-real).

1. Press **Start the camera** and allow it. With several cameras, pick one in the list (for an Intel RealSense, the one called *RGB*).
2. Line the 3D view up with the camera, once:
   - **Automatic:** press **Print the marker sheet** and print it on A4 at 100 % (check the 100 mm line). Lay it flat under the arm, with the base on the dashed square and the arm's front towards the arrow. The front is where the arm leans when the Base is at 0° and the Shoulder goes below 0°. Then press **Find the sheet**. The page finds the six markers, works out where the camera is and how wide its lens is, and switches to *On top of the picture*.
   - **By hand:** drag the 3D view to turn it, right-drag or <kbd>Shift</kbd>+drag to slide it, and use the wheel to come closer. **Lens** and **Tilt** do the rest.
3. Move the arm. The simulated arm follows the real one. Where they don't overlap, a joint is off: its centre, its direction, or the model.

The view, the camera and the look are kept in the browser, so the next time only *Start the camera* is needed, as long as the camera hasn't moved. If the arm stands on the lower plate, enter its height under *The base stands … mm above the sheet*.

The tab only reads the angles the page already reads: it never moves a motor. The first time it is opened it loads three.js, MuJoCo (WebAssembly) and the arm model, about 10 MB. The marker finder is [js-aruco2](https://github.com/damianofalcioni/js-aruco2) (ArUco *MIP_36h12* markers); the camera maths is in `js/camera-pose.js`.

### The Free move tab

The motors carry the arm's weight, so you can move it by hand and it stays where you leave it (issue #15).

1. Hold the arm with one hand and switch **Free move** on (or press <kbd>F</kbd>). The page asks first.
2. The shoulder and elbow switch to force mode. About 20 times a second they get the current that carries their weight in the pose just read. The base relaxes, so it turns by hand. The gripper stays as it was.
3. **How much of the arm's weight the motors carry** starts at 155 % and goes up to 250 %. Adjust it (<kbd>↑</kbd> <kbd>↓</kbd>) until the arm stays where you leave it. Too low and it sinks; too high and it drifts up. On the first arm about 155 % works best, once the joints' directions were fixed: the motors give less force per mA than the estimate, which is still to be measured.
4. Switch it off: the shoulder and elbow hold where they are.

The HD1910M's reversed current direction is built in (see [Force mode: the current's direction](../console/README.md#force-mode-the-currents-direction)), so the arm should feel *lighter* as soon as Free move is on. If a joint feels heavier, tick **Push the other way** for it. The setting and the ticks are kept in the browser. Ticks saved before the direction was built in are not used, since they would reverse it a second time.

- **STOP lets the arm drop**, because it switches every motor off. Hold the arm first.
- Near the end of its range a joint meets a **soft wall**: in the last 10° it gets an extra push back (50 mA per degree, plus some against its speed, at most 300 mA). It stays in force mode, so it lets go as soon as you pull the joint back.
- The current is capped at 600 mA.
- Free move ends, and the joints hold where they are, when you switch to another browser tab (the browser then slows the readings to about one a second), when a joint loses contact or switches its motor off, or when you change the shoulder or elbow on tab 3.
- The gravity formula is `gravityTorques()` in `js/arm.js`. Its numbers (`js/gravity-model.js`) are generated from the MuJoCo model by [`gravity_table.py`](../simulation/mujoco/gravity_table.py), and the tests check it against MuJoCo. It was tried first on a simulated arm with a pretend hand: [`free_move.py`](../simulation/mujoco/README.md#free-move-gravity-compensation-with-a-pretend-hand).

### The Teach tab

Teach the arm a sequence of poses (**waypoints**) and play it back (issue #25).

1. Put the arm in its first pose: by hand with the motors off, with **Free move** on (tab 7), or with tab 3. Press **Add this pose** (or <kbd>A</kbd>). Each waypoint holds all four joints' angles.
2. Repeat for every step. Each row can be moved up or down, replaced with the pose the arm is in now, removed, or visited with **Go here** (slowly, the gripper included). **Wait** is how long the arm stays at that waypoint. **Gripper here** says what the gripper does once the arm has arrived: *Open it* / *Close it* (all the way), *Grab (gentle)*, or *Open to…* an opening you type (or press **now** to take the gripper's angle). A **grab** closes until it holds something, then keeps squeezing with that waypoint's strength, wherever the object sits in the gripper; the message box says whether it got hold of something. **To teach how hard it squeezes**, choose *Grab* (or press **Teach…** next to it): hold the object between the fingers, press **Squeeze**, and move **Strength** until the object is held firmly without being crushed (the squeeze follows the slider at once). **Open** lets go. When a replay ends or you press Stop, a gripper that is squeezing something keeps squeezing it, so nothing drops; STOP (Space) switches it off like every motor. If any waypoint sets the gripper, the gripper moves *only* there, and the other gripper angles in the list (greyed out) are not used.
3. Set the speed (the fastest joint's top speed, 5–60°/s) and press **Play once** (<kbd>P</kbd>) or **Play in a loop** (<kbd>L</kbd>). The page asks first, switches every motor on holding where it is, says so, and goes **slowly** (10°/s) to waypoint 1. Then it moves from waypoint to waypoint: all joints start and arrive together, with smooth starts and stops. **Stop** (<kbd>S</kbd>) ends it with every joint holding. **Restart** starts again from waypoint 1.

**Save sequence to file** writes `roboarm_sequence_<date>.json`; **Load sequence from file** reads one back. The terminal console reads and writes the same files. The page also keeps the sequence in the browser.

- Waypoints are angles in the simulator's direction (what the page shows), so a sequence works on any calibrated arm.
- Each joint keeps to its allowed range: tab 3's limits, and the gripper's ends from *Save closed* / *Save open*. A pose outside it can't be added. A waypoint that is outside it now (limits changed, or another arm's file) shows in red, and the sequence won't play.
- The replay ends, with the joints still on holding where they are, when you switch to another browser tab, when a joint loses contact or switches its motor off, or when a joint changes mode on tab 3. If a joint stops 2–4° short of a waypoint without pushing hard, that is friction in its gears: the replay says so and carries on. If it is further away, still moving or pushing hard 1.5 s after it should have arrived, the replay stops: something may be in the way, or the joint's strength limit on tab 3 is too low. Free move ends before a replay starts, and starting Free move ends a replay.
- How it moves: every joint follows the same smooth curve (zero speed and acceleration at both ends), and the page sends each joint its next point on it at every reading, about 20 a second. A servo's own speed setting comes in steps of about 4.4°/s, too coarse to make every joint arrive together. The logic is `startPlay()` and `TeachSequence` in `js/arm.js`.

### The Gamepad tab

Drive the arm with an **Xbox gamepad** (USB or Bluetooth; most pads work, as Chrome reads them the same way). Plug it in, open tab **9 · Gamepad** and press any button on the pad: the tab shows its name and whether rumble works. Press **Menu ☰** to take control: every motor switches on, holding where it is. The sticks move the **gripper's tip**, and the page works out the joint angles (inverse kinematics). Let go of the sticks and the arm holds where it is.

Above the controls the tab shows the **simulated arm**, copying the real one as it moves. If you lined up the camera on tab **6 · Camera** (with the sheet, or by hand and then *On top of the picture*), the simulated arm is drawn **on top of the camera picture** instead: the camera starts by itself if the browser already allows it, and stops when you leave the tab, unless you started it on tab 6. The view can't be dragged here, so the line-up stays as it is.

| On the pad | Does |
|---|---|
| **Menu ☰** | Start / stop controlling. **Hold it 1 s: play the Teach sequence** (no dialog: the long press is the confirmation) |
| **B** (red) | **STOP all motors** (the arm drops), like Space |
| **Left stick** | **Crane mode** (the default), as if you sat on the arm: ↔ swings the arm, ↕ reaches out / pulls in. **Table mode**, as you see it standing in front of the arm: ↕ moves the tip away from you / towards you, ↔ to your left / right |
| **Right stick ↕** | Raise / lower the tip |
| **LB** (hold) | Precision: one fifth of the speed |
| **RT** | **Squeeze**: the further you pull, the harder (200–1000 mA). As soon as it holds something the pad gives a firm pulse and the grip **stays**: you can let go of the trigger. Pull harder to squeeze harder |
| **LT** | Open the gripper, faster the further you pull; all the way: open fully |
| **A** / **X** | Grab in one press (at the grab strength) / let go |
| **Y** | Go slowly to the ready pose (arm leaning towards you, gripper forward) |
| **RB** | **Save this pose as a waypoint** on the Teach tab, with what the gripper does: a grab at the strength it squeezes with, *open* if it is fully open. **Hold it 1 s: remove the last waypoint** |
| **D-pad** | ↑ ↓ speed (slow, normal, fast); ← → grab strength for A, 25 mA a step |
| **View ⧉** | Crane mode / table mode |

**Record a video**: the camera picture alone, or with the simulated arm on top (once the camera is lined up). Press **● Record**, then **■ Stop recording**, and use the **Download** link. The video is made in your browser and is not sent anywhere; leaving the tab stops it.

To keep the rest of the room out of it, tick **Only part of the picture (privacy)**. A live preview shows a box: drag it to move it, or a corner to change its size. Only what is inside the box goes into the video file. The browser remembers the box. If the camera was off, the first press of Record only starts it, so you can check the box before anything is recorded. The box can't be changed while recording, and it doesn't follow the camera: if the camera is moved, check it again.

**Rumble**: a firm pulse = got hold of something; two quick buzzes = closed on nothing; a gentle rumble while you pull RT on something held, stronger as it squeezes harder; a soft bump = an edge; a long buzz = STOP. If the computer passes no rumble to the pad, everything else still works.

- **Edges**: the tip keeps at least 15 mm above the table, 70 mm high near the base, and out of the base's axis; each joint keeps to its allowed range (tab 3's limits). At an edge the tip stops there (and still slides along it), and the pad bumps.
- The arm has **no wrist**: the sticks place the tip, and the fingers always point along the forearm.
- **Straight arm**: with the arm (nearly) straight, the sticks can't move the tip (it can't go further, and every other way needs the elbow to bend first). The tab says so: **press Y** to go to the ready pose, then drive. Close to straight the tip slows down, so no joint turns faster than 150°/s.
- Control ends, with the joints holding where they are, when you press Menu again, unplug the pad, leave the tab, switch to another browser tab, or when a joint is lost or switches its motor off. A gripper that is squeezing something keeps squeezing. Free move and a replay end when control starts.
- The 3D view is the Camera tab's own (`lend` / `giveBack` in `js/camera-panel.js`): it moves to this tab while it is open, with the same line-up and look settings.
- How it works: `js/gamepad.js` reads the pad and moves the tip, `js/arm-ik.js` turns the tip into joint angles (the arm's sizes come from the MuJoCo model, checked by a test), and `Arm.startJog` / `setJogTarget` in `js/arm.js` send the target to the joints at every reading, like a replay. The terminal console has the same arm logic, but no gamepad tab.

### Shortcuts

Press <kbd>?</kbd> on the page for this list.

| Keys | What they do |
|---|---|
| <kbd>Space</kbd> | Stop every motor |
| <kbd>Shift</kbd>+<kbd>1</kbd>…<kbd>9</kbd> | Go to tab 1…9 |
| <kbd>1</kbd>…<kbd>4</kbd>, <kbd>↑</kbd> <kbd>↓</kbd> | Move tab: select Base, Shoulder, Elbow, Gripper |
| <kbd>←</kbd> <kbd>→</kbd> | Move the selected joint a little; with <kbd>Shift</kbd> (or <kbd>PgDn</kbd> <kbd>PgUp</kbd>) a lot |
| <kbd>A</kbd> <kbd>S</kbd> <kbd>F</kbd> | Angle, Speed or Force |
| <kbd>H</kbd> / <kbd>R</kbd> | Hold (motor on) / Relax; with <kbd>Shift</kbd>: all joints |
| <kbd>0</kbd> | Stop the selected joint where it is |
| <kbd>C</kbd> | Move the selected joint to 0°; <kbd>Shift</kbd>+<kbd>C</kbd>: stand the arm straight up (asks first) |
| <kbd>F</kbd>, <kbd>↑</kbd> <kbd>↓</kbd> | Free move tab: on / off, carry more / less of the weight |
| <kbd>A</kbd>, <kbd>P</kbd>, <kbd>L</kbd>, <kbd>S</kbd> | Teach tab: add this pose, play once, play in a loop, stop (the joints hold) |

With the mouse: click a row to select it, turn the **wheel over a slider** to nudge it (<kbd>Shift</kbd> for big steps), and **double-click a slider** to go back to 0.

## Open it

Chrome only lets a page use USB boards (and cameras) when the page comes from `https://` or `http://localhost`. Opening `index.html` as a file does not work. From this folder:

```
python3 -m http.server 8000      # then open http://localhost:8000
```

The Camera tab also needs the arm model from `software/simulation/mujoco/`. Either serve the `software/` folder and open `http://localhost:8000/web-console/`, or build the Space (`python build_space.py`) and serve `dist/`.

Then:

1. Plug the USB board into the laptop and switch on the servos' 6 V supply.
2. Press **Connect to the arm (USB)** and pick the board in Chrome's list. It may be called *USB Single Serial* or *CH343*. Chrome remembers it for next time.
3. If the arm is new, go through the tabs in order: **1 · Servo IDs** (one servo at a time), **2 · Centre** (calibrate in the dock, then the gripper's two ends), **3 · Move** (check each joint; set limits if a cable is short), **5 · Settings** (save the arm profile to a file). Then try **7 · Free move** and **8 · Teach**.

**Try the demo** drives a simulated arm, and works in any browser. You can also open `http://localhost:8000/?demo`.

It is also online, at the [RoboArm console Space](https://huggingface.co/spaces/robomotic/roboarm-console) on Hugging Face. The page still talks to the board straight from your browser: nothing goes through a server.

### Browsers and computers

- **Works:** Chrome and Edge (version 89 or newer) on Windows, macOS and Linux.
- **Not supported:** Firefox and Safari (no Web Serial), and phones and tablets. The page says so and offers only the demo.
- **Linux:** your user must be in the `dialout` group, as for the terminal console: `sudo usermod -aG dialout $USER`, then log out and back in.
- **Ubuntu's Chromium (a snap):** if Chrome's list says *no compatible devices found* although the board is plugged in, the snap is not allowed to use USB devices. Run `sudo snap connect chromium:raw-usb`, then quit Chromium completely and start it again. Google Chrome installed from its `.deb` does not need this.
- Only one program can use the board at a time. Close the terminal console, or another tab with this page, first.


## Arm profile, and limits for short cables

**Where things are kept.** Centres, the gripper's two ends, angle limits and every other setting on tab 5 are stored **inside the servos**: they stay after power-off, whichever computer or console you use. The **arm profile** holds what the servos can't: which way each joint turns compared with the simulator, and the dock's angles. The page keeps it in the browser, so a new version of the console keeps it. With no profile, the console uses its built-in values.

**Save profile to file** (tab 5) writes one small file (`roboarm_profile_<date>.json`) with the profile and a copy of every servo's calibration. **Load profile from file** shows what would change and asks first; then it offers to put back the servos' settings, and, separately, their centres (only right for the very same servos: a replaced servo needs calibrating again). Both consoles read and write the same file.

**Limits.** If a cable is short, or a joint must keep away from something, set limits on tab 3: open **Limits** under the joint, move it to the furthest it may go and press **Lowest = here** or **Highest = here**, or type the two angles and press **Save** (**No limits** removes them). They are the servo's **Lowest / Highest angle allowed**, also on tab 5. Each save asks first, and is refused if the joint is outside the new range. The console keeps to them as well as the servo: moves are clamped, speed and force modes stop before them, free move pushes back near them, and tab 3's slider ends there. They can only narrow the simulator's safe range. On the gripper they are its two ends, set by *Save closed* / *Save open*: tab 3 then shows the gripper from **open** to **closed**.

## Safety

The same rules as the terminal console:

- Switching a motor on holds the joint where it is, so nothing jumps.
- Changing mode switches the motor off first.
- Target angles are kept inside each joint's allowed range: the MuJoCo model's safe range, narrowed by the joint's limits (the gripper: its two calibrated ends).
- In speed and force modes the page stops the joint before it reaches the end of its range.
- Free move, a replay (Teach) and gamepad control end with the joints holding when the page goes to the background or a joint is lost or switches off. On the gamepad, B is STOP.
- Saving to a servo's memory (IDs, centre, settings) always asks first.

Specific to the browser:

- **STOP jumps the queue.** Only one message can be on the cable at a time, so the page queues them. STOP goes to the front of the queue. A task that was already running, such as *Move ALL joints to centre* or the start of a replay, does not switch any motor back on afterwards. STOP also ends a replay or Free move with every motor off, so the arm drops.
- **Disconnect** asks whether to relax the motors or keep them holding, like quitting the terminal console. Relaxing also restores each servo's original mode.
- **Closing the tab:** if a motor is on, Chrome asks first. When the page closes it sends *every motor off*. The browser does not wait for anything when a tab closes, so this is a best effort: press STOP or Disconnect before closing.
- **Unplugging the board** is noticed straight away. The motors may still be holding: switch off the 6 V supply if needed.

## How it works

Plain JavaScript modules. There is no build step and no npm dependencies. [Pico CSS](https://picocss.com) v2.1.1 (MIT) is copied into `css/`, so the page works without internet.

| File | Contents | Port of |
|---|---|---|
| `js/feetech.js` | Feetech packets (`FF FF`, ID, length, instruction, checksum), waiting for replies with a time limit and one retry, Web Serial (`navigator.serial`, 1,000,000 baud, boards with USB vendor `1a86`), and a byte-level simulated cable for the tests | `scservo_sdk` |
| `js/hd1910.js` | HD1910M register map (Feetech HLS layout), sign-magnitude numbers, the simulated servo, and the `Bus` message queue | `hd1910.py` |
| `js/arm.js` | Joints and safe ranges, moving, centring, IDs, settings, recording. No page code | `arm.py` |
| `js/app.js` | The page: connecting, tabs, dialogs, keys | `roboarm_console.py` |
| `js/move-panel.js` | The Move tab: one row per joint, sliders, the Move tab's keys and mouse wheel | `roboarm_console.py` (Move tab) |
| `js/free-panel.js` | The Free move tab. The logic (`startFreeMove`, `freeMoveCurrents`, `gravityTorques`) is in `arm.js` | `arm.py` has the logic; the terminal console has no Free move screen yet |
| `js/teach-panel.js` | The Teach tab. The logic (`TeachSequence`, `startPlay`, `poseNow`) is in `arm.js` | `roboarm_console.py` (Teach tab) |
| `js/gamepad-panel.js`, `js/gamepad.js`, `js/arm-ik.js` | The Gamepad tab: the pad, the tip's moves and the inverse kinematics. Streaming to the joints is `startJog` / `setJogTarget` in `arm.js` | (no gamepad tab; `start_jog` in `arm.py`) |
| `js/recorder.js`, `js/record-region.js` | Recording a video on the Gamepad tab, and the box for recording only part of the picture | (web only) |
| `js/gravity-model.js` | Masses and centres of mass for the gravity formula, generated from the MuJoCo model | `gravity_model.py` |

Why Web Serial and not WebUSB: the USB boards (CH343 chip on the URT-2) show up as serial ports, and the computer's own driver holds them, so WebUSB cannot open them.

When you change `hd1910.py` or `arm.py`, make the same change here, and the other way round.

### Hugging Face Space

`python build_space.py` copies the page into `dist/` with the Space's `README.md` (its settings). The GitHub Action [`deploy-console-space.yml`](../../.github/workflows/deploy-console-space.yml) runs the tests, builds and uploads on every push to `main` that touches this folder. It uses the same `HF_TOKEN` secret as the playground, and creates the Space on its first run. To upload by hand:

```
python build_space.py
hf upload robomotic/roboarm-console dist . --repo-type space
```

### Tests

Node.js 18 or newer:

```
npm test          # or: node --test tests/*.test.mjs
```

- `tests/arm.test.mjs`: the cases from `../console/tests/test_arm.py`. Each one runs twice, straight on the simulated servos and through the packet code over the simulated cable.
- `tests/gamepad.test.mjs`: the arm's sizes against the MuJoCo model, the inverse kinematics, the edges, the stick directions in both modes, and short / long presses.
- `tests/recorder.test.mjs`: the video's format and file name, and the privacy box: it stays inside the picture, and no pixel outside it is used.
- `tests/feetech.test.mjs`: the bytes match what `scservo_sdk` sends, replies split across chunks, junk bytes, echoes from half-duplex adapters, bad checksums, timeouts and broadcast messages.

### Still to check on real hardware

- The whole page with the URT-2 and the 6 V supply, in Chrome on Linux and on Windows (issue #10).
- Whether 50 ms is the right time limit for a reply over USB in Chrome. It is in `PacketLink` (`js/feetech.js`).
- Gamepad: the speeds and edges on the real arm, rumble in Chrome on Linux, and how well the tip follows (the IK assumes the model's sizes).
- Teach (issue #25): how smoothly the real servos follow targets sent 20 times a second, and whether 2° is a fair "arrived" for the shoulder under load.
- Free move (issue #15): the real torque per mA (kt) and gearbox friction (`../console/measure_free_move.py`), and the real link masses. The current's direction is known (reversed, built in) for the shoulder and elbow. The base and gripper are assumed the same, since it is the servo's own convention.
