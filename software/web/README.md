# RoboArm playground (web)

A browser app for playing with the RoboArm's kinematics. It loads the real MuJoCo model from
[`../simulation/mujoco`](../simulation/mujoco), runs it with MuJoCo's official WebAssembly
build ([`@mujoco/mujoco`](https://www.npmjs.com/package/@mujoco/mujoco)), and draws it with
three.js. Everything runs in the browser; it's published as a static Hugging Face Space.

## Features

- **Forward kinematics:** a slider per joint (J1 base, J2 shoulder, J3 elbow, J4 gripper)
  within the model's limits, with a live readout of the gripper tip position.
- **Inverse kinematics:** drag the red target (or type x/y/z) and the arm reaches for it.
  - *Closed form:* J1 turns the arm toward the target, then J2/J3 solve a two-link arm.
    Link lengths and offsets are read from the model.
  - *Numerical:* damped least squares on the tip Jacobian from `mj_jacSite`.
  - Elbow up / down choice, and a message when the target is out of reach or outside the
    joint limits. Solutions that would put the arm into the table, or make two parts collide,
    are rejected.
- **Collision check:** the arm's collision shapes (boxes drawn in Blender, see
  [`software/simulation/mujoco`](../simulation/mujoco)) are tested after every pose. A warning
  shows how far a pose goes into the table and which parts hit each other (for example the
  forearm and the base). *Show collision shapes* draws them.
- **Reachable area** of the tip in the arm's current plane, keeping only the poses without a
  collision. It is worked out again for each J1 angle, once J1 stops moving, because the
  square base isn't the same in every direction.
- **Servo positions:** each joint angle converted to an HD1910 position (0–4095),
  assuming 2048 is the model's zero. Calibrate offsets and directions on the real arm before
  sending these to the servos.
- **Preset poses** and a **shareable link** to the current pose (`#q=J1,J2,J3,J4` in degrees).

The joints are posed directly and MuJoCo only computes the kinematics (`mj_forward`), so
the arm doesn't fall under gravity. The fingers follow J4 through the rack-and-pinion ratio.

## Run locally

Python 3.12 or newer:

```
python build_space.py                 # copies the app and the model into dist/
python -m http.server -d dist 8000    # open http://localhost:8000
```

The page loads three.js and MuJoCo from the jsDelivr CDN, so it needs an internet
connection. To load the model from another folder or URL, add `?model=<base-url>/`.

## Publish to Hugging Face

The Space is a static Space; `dist/` is exactly what it needs, including its `README.md`
with the Space settings.

1. Create the Space once at <https://huggingface.co/new-space>: owner `robomotic`, name
   `roboarm-playground`, SDK **Static**.
2. Upload `dist/`:
   ```
   pip install huggingface_hub
   hf auth login
   hf upload robomotic/roboarm-playground dist . --repo-type space
   ```

Run `python build_space.py` again before each upload so the Space gets the latest model.

### Automatic deploys

The GitHub Action [`deploy-space.yml`](../../.github/workflows/deploy-space.yml) does the
build and upload on every push to `main` that touches `software/web/` or
`software/simulation/mujoco/`. You can also start it by hand from the repository's Actions
tab. It needs the repository secret `HF_TOKEN`, a Hugging Face token with write access to
the Space. Each deploy also removes files from the Space that the build no longer makes,
such as meshes dropped from the model.

## Files

| File | What it is |
|---|---|
| `index.html` | Page layout and controls |
| `app.js` | MuJoCo loading, rendering, forward/inverse kinematics |
| `style.css` | Styles |
| `build_space.py` | Builds `dist/` (app + model + Space README) |
