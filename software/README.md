# Software

Host-side software for the RoboArm (control, simulation, tools).

- [`console/`](console/): terminal console to set up, centre, drive and monitor the servos over USB
- [`web-console/`](web-console/): the same console as a web page in Chrome, over USB ([online](https://huggingface.co/spaces/robomotic/roboarm-console))
- [`simulation/`](simulation/): simulation models (MuJoCo)
- [`web/`](web/): the MuJoCo playground in the browser ([online](https://huggingface.co/spaces/robomotic/roboarm-playground))

## The consoles' tabs

Both consoles share the same logic and file formats (arm profile, taught sequences). The web console has three tabs more.

| What | Web console | Terminal console |
|---|---|---|
| Give each servo its ID | 1 · Servo IDs | 1 · Servo IDs |
| Calibrate: in the dock, or one joint at a time; the gripper's two ends | 2 · Centre | 2 · Centre |
| Drive the joints (angle, speed, force); limits for short cables | 3 · Move | 3 · Move |
| Live readings, current chart, recording to CSV | 4 · Readings | 4 · Readings |
| Servo settings; the arm profile | 5 · Settings | 5 · Settings |
| The MuJoCo arm over a webcam picture | 6 · Camera | — |
| Free move: the motors carry the arm's weight | 7 · Free move | — |
| Teach poses and play them back | 8 · Teach | 6 · Teach |
| Drive the arm with an Xbox gamepad | 9 · Gamepad | — |

How to use each tab, and what changed recently: [web console](web-console/README.md#the-tabs-one-by-one), [terminal console](console/README.md#the-tabs-one-by-one).
