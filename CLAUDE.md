# RoboArm: notes for Claude

Open-source desktop arm: 3 joints + gripper, four Feetech HD1910M bus servos, 3D-printed PLA. Aimed at newcomers.

## Layout

| Folder | What |
|---|---|
| `hardware/` | BOM (`BOM.csv`), CAD, printable parts (`print/`), PCB |
| `software/console/` | Terminal console (Python, Textual): `hd1910.py` registers + bus, `arm.py` logic, `roboarm_console.py` screens |
| `software/web-console/` | The same console as a web page (plain JS modules, Web Serial, Pico CSS, no build step). Tab 6 · Camera (`camera-panel.js`, `sim-view.js`, `camera-pose.js`) overlays the MuJoCo arm on a webcam picture; it loads three.js, MuJoCo and js-aruco2 lazily (`js/vendor.js`) |
| `software/web/` | MuJoCo playground in the browser (three.js + MuJoCo WASM) |
| `software/simulation/mujoco/` | The MuJoCo model; file and variable names are partly in Italian (`braccio`, `confronta_collisioni`) |

## Rules that aren't obvious from the code

- **User-facing text is for beginners.** Plain words, no register names or jargon in the UI: "Hold / Relax", not "torque enable". Explain each setting in one sentence. Always confirm before writing anything that is saved in a servo (IDs, centre, EEPROM settings).
- **Two consoles, one logic.** `software/web-console/js/hd1910.js` and `js/arm.js` are ports of `software/console/hd1910.py` and `arm.py`. A change to one side needs the same change on the other, with tests on both sides.
- **Safety behaviour must not regress:** switching a motor on holds the joint where it is; changing mode switches the motor off first; targets are clamped to each joint's safe range (same as the MuJoCo model); speed/force modes stop before the end of the range; STOP (Space) works from everywhere. In the web console STOP jumps the bus queue, and a task started before a STOP must not switch a motor back on (`Arm.stops`).
- Servo protocol: Feetech HLS register layout, 1,000,000 baud, sign-magnitude numbers (not two's complement). The position offset's sign bit on the HD1910M is still unconfirmed; `centerHere` / `center_here` tries all four encodings.

## Tests

```
cd software/console && pytest tests                 # Python console (needs Python 3.9+, Textual)
cd software/web-console && npm test                 # web console logic + packets (Node 18+, no deps)
```

The web console's Camera tab is browser-only (no Python twin); its maths, `js/camera-pose.js`, is tested in Node on synthetic cameras. For an end-to-end check, render the marker sheet from a known camera, turn the picture into a `.y4m` with ffmpeg and give it to Chromium as a fake webcam (`--use-fake-device-for-media-stream --use-file-for-fake-video-capture=…`). World frame of the sheet: x = the arm's front (Shoulder below 0° leans to +x), y = left, z = up; page top = +x.

The web console tests run every arm case twice: on the simulated servos and through the packet code over a simulated cable. For the page itself, drive `?demo` in a browser (headless Chromium works); `window.roboarm` exposes the page state for that.

## Hugging Face Spaces

Both are static Spaces under the **`robomotic`** account and deploy from GitHub Actions on pushes to `main` (secret `HF_TOKEN`):

| Space | Built by | Workflow |
|---|---|---|
| [`robomotic/roboarm-playground`](https://huggingface.co/spaces/robomotic/roboarm-playground) | `software/web/build_space.py` | `deploy-space.yml` |
| [`robomotic/roboarm-console`](https://huggingface.co/spaces/robomotic/roboarm-console) | `software/web-console/build_space.py` | `deploy-console-space.yml` |

Each build writes `dist/` (git-ignored). The console's build also downloads three.js, MuJoCo and js-aruco2 into `dist/vendor/` and copies the MuJoCo model into `dist/model/`. To upload by hand: `hf upload robomotic/<space> dist . --repo-type space`.

## Hardware gotchas

- USB adapter: WCH CH343 chip, USB ID `1a86:55d3`, `/dev/ttyACM0` on Linux; the user needs the `dialout` group.
- Ubuntu's Chromium is a snap: Web Serial sees no boards until `sudo snap connect chromium:raw-usb` and a full restart.
- Servos powered only through USB answer at ~4 V (enough to read and set IDs), but need the 6 V supply to move.
