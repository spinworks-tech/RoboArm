# Push-then-grasp on the real RoboArm: test protocol

Status of this file: written 2026-12-31 from the simulator results. Nothing here has been run on the real arm yet.
Every number marked **(sim)** comes from the MuJoCo arm model and is a hope, not a promise.

## 1. What we want to show

The arm has no wrist. Its fingers close along the line through the base axis, so an object wider than the open gripper
(about 25 mm, a guess) can only be taken after it has been pushed until a narrow side faces the fingers.
A policy trained in the simulator chooses the pushes. The claim to test on the real arm:

> After at most 8 pushes, the policy brings a box that does not fit the gripper into a pose where it does fit, and the arm grasps it,
> clearly more often than two simple baselines (random pushes, and a hand rule).

Simulator reference **(sim)**: arm model, seed 77, 100 episodes, clearance rule on: policy `arm3_latest` 98 % grasp possible
(lost 2); random and hand-rule baselines were about 38 % and 32 % on an earlier arm-model test. The real gap is expected to be large,
because friction, camera error and the real pusher are different (section 9).

## 2. What exists and what does not

| Part | Status | Where |
|---|---|---|
| Push-outcome simulator, rewards, grasp rule | built, tested | `rl/push_env.py`, `rl/grasp_geometry.py` |
| Policy (SAC, numpy export) | built | `~/.config/roboarm/push_policy_arm3_latest.npz`, loaded by `rl/policy_np.py` |
| Arm model with the arm's own rules and a clearance rule | built | `simulation/mujoco/arm_world.py`, `push_arm_check.py` |
| Reach and joint rules (Python port of `arm-ik.js`) | built | `rl/arm_ik.py` |
| Reset interface (person: `AskHuman`; later SO-ARM102) | built (interface only) | `rl/resetter.py` |
| Learning loop | built | `rl/loop.py` |
| Slow learning of the push outcome (Dyna) | built for sim only | `rl/dyna.py`, `rl/push_model.py` |
| **Perception from the D415** (object pose and size) | **not built** | to write: `rl/perception.py` |
| **Real-arm world** (same interface as `ArmPushEnv`, moves the real arm) | **not built** | to write: `rl/real_env.py` |
| **Camera-to-table calibration measured to a few mm** | **not done** (only a line-up test, 2026-12-09) | Point tab accuracy test, discussion #26 |
| Real grasp (squeeze with touch detection) | built in the console, untested on a real object | `arm.py` `GRIP_*` |

Stages 0 to 3 below are the work to do before any learning on the real arm.

## 3. Rules that hold in every stage

These come from `CLAUDE.md` and the 2026-12-11 incident (shoulder driven into the base).

1. **STOP always works.** Space ends every script with all motors off. Test STOP before each session (stage 0).
2. **Scripts refuse to start, and stop, outside each joint's safe range minus a margin.** Every return to a start angle is checked.
3. **One person at the arm** with a hand near the power switch for stages 3 and later.
4. **Slow first.** Stages 1 to 4 at a quarter of the final speed (the simulator's push speed is 30 mm/s at the tip, the same slow speed).
5. **Never write anything to a servo's memory** (IDs, centre, EEPROM) from these scripts.
6. **A log for every push**, never overwritten: see section 8.
7. A stop or error ends the episode and the log line says why. A failed episode is data, not something to repeat silently.

## 4. Equipment

- RoboArm with the current printed parts, calibrated in the dock (`Joint.sign`, profile saved), 6 V supply, Waveshare bus adapter.
- Intel D415 on a stand looking straight down at the table, base visible or marker sheet (`web-console/js/marker-sheet.js`) in view.
- A flat, non-glossy table surface. Same surface for all stages. Measure and note its friction (stage 2).
- **Test objects.** Start with boxes only (the simulator's world): 3 sizes, such as 15 x 54, 30 x 45 and 40 x 40 mm, about 16 mm tall.
  Print them in PLA, matt, in at least two colours (one dark, one light). The depth image is used to find them, not their colour.
- Tape marks on the table: the arm's reach zone (radius 80 to 200 mm, 70 degrees either side of the front) drawn to scale.
- Ruler and callipers (object sizes, push length checks), a phone or webcam on the side for video, a notebook or the log file.

## 5. Stages

Each stage has a goal, steps, and a **pass** line. Do not move on until it is passed. If a pass line fails, write down why and stop.

### Stage 0. Safety and the gripper's real numbers (no object, no camera)

Goal: STOP works, the gripper's opening is known, the arm's limits are what the code thinks they are.

1. In the console, check every joint's range (`st.min_deg..st.max_deg`) against the profile. Check STOP from tab 3, from the Teach replay, and from the jog stream.
2. Measure the open gripper's inner gap with callipers at the calibrated open position. **Replace the 25 mm guess** (`GRIPPER_OPEN_MM` in `rl/grasp_geometry.py`, passed in, not edited by hand in two places). Check the J4 limit that fully opens it.
3. Measure the pusher: the closed fingers act as a blade (sim: half sizes 9.6 and 8.3 mm). Measure the real blade's width and length, and how far it hangs below the tip point (sim: 5 to 12 mm). Update the constants and re-run `kick_diag.py` / `drift_diag.py` if they differ by more than 2 mm.

Pass: STOP stops every motor within 0.5 s from three places; the opening and blade are measured and written down.

### Stage 1. Arm only: the push path on the table (no object, no camera)

Goal: the arm can follow the exact pushes the policy would ask for, safely and accurately.

1. Draw 12 pushes on the table with tape (start, end), spread over the zone, some near the far edge (150 to 176 mm), lengths 3 to 40 mm.
2. A script `real_env.py --dry-run` takes the push list, plans the tip path with `arm_ik` (hover 45 mm, push at 17 mm tip height), refuses anything that breaks a rule, and runs it at quarter speed.
3. Measure with a ruler where the tip really touches down and ends (blade centre, not the tip point). Record the error per push.
4. Repeat each push 3 times.

Pass: touch-down and end points within 3 mm of the plan for all 12 pushes, 3 repeats each; the tip never goes below 15 mm except in a push; no joint limit message. If the error is bigger, fix calibration before anything else.

### Stage 2. The table: how far does a box slide? (arm + objects, no camera, no policy)

Goal: measure what the simulator guessed (friction 0.3, pushes move the object about as far as the push) and see if the clearance problem exists on the real arm.

1. Put each test box on a tape mark at 100, 140 and 175 mm from the base. For each, do 5 pushes of 20 mm straight at its middle, from the base side (the only side the arm can reach).
2. Measure by ruler and by the side video: how far the box moved, how far it turned, whether it jumped or slid on afterwards.
3. Repeat with pushes aimed off-centre by 45 degrees (the policy uses +/- 45 degrees of the inward normal).
4. Note any contact of the forearm or head with the box. The simulator refuses pushes where an arm part other than the finger blades would press on the box (`CLEAR_MM = -1.5`, about 1 push in 3 at far distances). Watch whether the real arm does touch.

Pass: moved/length ratio (box moved distance divided by push length) between 0.3 and 1.0 for most pushes (sim: median 0.64, 90 % under 0.88); no throw (box moving faster than the tip). Write the real friction and ratios into `rl/shifts.py`-style numbers so the simulator can be tuned (the Dyna code can learn from them).

### Stage 3. Perception (camera, objects, no arm movement)

Goal: the camera gives the object's pose and size to the accuracy the policy needs.

1. Build `perception.py`: table plane from depth, pixels to table mm through the marker sheet or the camera line-up, object mask from height above the plane (colour independent), minimum-area rectangle for x, y, angle, width, length.
2. With the arm parked outside the picture, place each box at 12 known positions and angles (tape and ruler). Compare.
3. Measure accuracy at the near edge (100 mm) and the far edge (175 mm), with the lights on and with side light.

Pass: position error within 3 mm and angle within 5 degrees, size within 2 mm, for all objects, every colour. **A 5 mm error will hurt small objects**: do not go on until this passes (simulator noise: 1.5 mm and 0.04 rad). If it does not pass, stage 4 uses the camera only for the starting pose and a ruler check for the rest.

### Stage 4. One push, one look (camera + arm + object, a person decides)

Goal: the full chain works once: look, choose, push, look.

1. A person puts a box in the zone (the `AskHuman` reset: the arm rests, the person swaps the object, presses Enter).
2. The script looks, builds the 46 numbers the policy expects (same `PushEnv.observe` code; the reach flags and the clearance rule must come from the same functions as in training), asks the policy, shows the planned push (start, end, approach angle, push direction against the outward radial) on screen, and **waits for Enter** before moving.
3. The arm pushes at quarter speed. The camera looks again. The script prints the object's change (x, y, angle) and what the policy's learned model predicted for the same push (`rl/push_model.py`), so differences are visible.
4. 20 pushes on different boxes and placements, all confirmed one by one.

Pass: no unplanned contact, no refused plans that the policy would have been allowed to choose, and the push outcome's position error against the simulator prediction under about 10 mm for most pushes. Record the distribution. If it is much worse, go back to stage 2 and tune the simulator numbers first.

### Stage 5. Closed loop with grasping (the actual test)

Goal: episodes of up to 8 pushes ending in a grasp.

1. Per episode: person places a box (the three sizes, random pose in the zone, a mix of near and far starts as in the simulator: far 150 to 176 mm as about 1/3), arm rests, the script looks, **asks the policy for the whole sequence**, pushes (still with an Enter to confirm each push for the first 10 episodes, then automatic), looks after each push.
2. The episode ends when the grasp rule says the box fits the fingers (`can_grasp`: width along the closing axis at most the measured opening minus 1.5 mm, tip within the reach rules), or when the object is outside the zone (lost), or after 8 pushes.
3. On a "fits" decision the arm goes down and runs the console grab (squeeze with touch detection). Success means the grab says it holds something **and** the box is lifted a few millimetres. **Never run this step first on the 25 mm guess**: stage 0 must have measured the opening.
4. 40 episodes of the policy. Then 40 episodes each of the two baselines (random pushes from the same action space, and the hand rule) with the same boxes and start poses, **same order, alternating** (policy, random, rule, policy, ...) so that the table and lighting drift is shared.
5. Report success rate, pushes per success, lost rate, and seconds per episode, with start distance split near / far.

Pass: policy success clearly above both baselines (a difference of at least 20 points over 40 episodes each), no safety event. A low absolute number is still a result: write what went wrong from the approach-angle log (section 8).

### Stage 6. Short fine-tune on the real arm (optional, only after stage 5)

Goal: close part of the sim-to-real gap with a few hundred real pushes.

1. Use the Dyna code (`rl/dyna.py`): rounds of 100 real pushes, refresh the learned push model, then practise in the model.
2. 5 rounds, with a held-out box set and a frozen copy of the stage 5 policy as control (the simulator showed gains of about 0.1 to 0.2 in success under changed friction or turning, 3 seeds, flat world only).
3. Stop at once if success drops two rounds in a row; keep the best policy.

Pass: the fine-tuned policy beats the frozen one on the held-out boxes by at least 10 points over 40 episodes each.

## 6. Resetting between episodes

- Now: a person swaps the object (`AskHuman`), about 3 s in the simulator, more on the real table. Time it.
- Later: the SO-ARM102 follower arm on a Raspberry Pi with two USB adapters picks the object into a bin and places a new one from a tray at a random pose. Only one arm moves at a time, a model-ID check before any bus write (both buses use IDs 1 to n), STOP stops both. Not needed for stages 0 to 5.

## 7. Stop rules (write the decision before the session)

- Stop the session at the first safety event, any unexplained arm sound, any joint overload warning.
- Stop a stage after 3 failures of the same kind and write them down.
- Do not go on to the next stage with a fix that is not tested at the stage where it was found.

## 8. What to record (always)

One line per push, in a CSV beside the video of the session, never overwritten:

episode id, push number, object id and size, object pose before and after (x, y, angle), policy action (3 numbers), planned start and end on the table, **approach: push direction against the outward radial, start side along the radial (negative = base side), arm azimuth** (the same three numbers as `arm_world.approach`), length actually run, whether the plan was shortened or moved to another contact (snapped), the grasp rule's value (gap), end reason (grasp / lost / out of pushes / stopped), seconds, camera image (kept for the first 20 pushes of each session).

Also record the table and light conditions, the measured opening and blade numbers, and the software version (git commit).

## 9. What is likely to differ from the simulator

- **Friction and weight of the real boxes**: stage 2 measures them. The simulator trained over friction 0.05 to 0.5.
- **Camera error**: a shifted camera cost the frozen policy about 13 points in the drift test (0.74 against 0.87); a noisy one about 3 points.
- **Far objects**: in the simulator the policy loses 2 to 3 of 100 episodes, always starts at 160 to 175 mm that drift past the 215 mm limit; the arm can only approach from the base side and inward pushes barely move an object (about 1 mm). Expect more of this on the real arm. The honest fix is a different pusher (a hook or wider rim) or a different approach, not a reward change (tried, did not help).
- **The pusher**: the simulator's blade is the closed fingers hanging 5 to 12 mm below the tip point; push height 17 mm on a 16 mm tall box. Raising the push height did not help in the simulator (the blade passes over the box above about 23 mm).
- **The grasp**: the simulator's "can grasp" is a geometry rule; a real grab needs the touch detection and the real rails (closing current about 170 to 300 mA).
- **Only boxes** so far. Cylinders, L and T shapes need a grasp rule for parts and are not part of this protocol.

## 10. Order of work, rough time

| Step | What | Effort |
|---|---|---|
| A | Stage 0 measurements, constants in one place | half a day |
| B | `real_env.py --dry-run` and stage 1 | 1 to 2 days |
| C | Stage 2 sliding test | half a day |
| D | `perception.py` and stage 3 | 2 to 4 days (camera accuracy is the risk) |
| E | Stage 4 and 5 | 2 days plus the 120 test episodes (about 6 hours of runs at 3 minutes each) |
| F | Stage 6 | 1 day, optional |

Training itself needs no real arm: the policy is already trained. The training costs so far are about $9 of AWS by my estimate (all cheap CPU, no GPU).

## 11. Where to find things

- Policy: `~/.config/roboarm/push_policy_arm3_latest.npz` (use this one); logs and per-push tables in `~/.config/roboarm/aws_arm3`, `aws_arm4`.
- Videos of the policy in the arm model: `~/roboarm_videos/arm3/` (with `.txt` notes).
- Sim checks: `simulation/mujoco/kick_diag.py` (throws), `drift_diag.py` (outward drift and approach angles), `reach_clear.py` (what the clearance rule refuses).
- Project notes: `~/.claude/projects/-home-robomotic-DevOps-RoboArm/memory/roboarm-push-grasp-rl.md`.
