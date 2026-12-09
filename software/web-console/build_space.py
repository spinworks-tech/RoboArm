"""Build the Hugging Face Space for the RoboArm web console.

Copies the page (index.html, css/, js/) into dist/ and adds the Space's README.
Nothing is downloaded: Pico CSS is already in css/, so the build works offline.

    python build_space.py                 # build dist/
    python -m http.server -d dist 8000    # try it at http://localhost:8000
"""

import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent
DIST = HERE / "dist"
FILES = ["index.html"]
FOLDERS = ["css", "js"]

SPACE_README = """---
title: RoboArm Console
emoji: 🦾
colorFrom: red
colorTo: gray
sdk: static
app_file: index.html
pinned: false
license: apache-2.0
short_description: Set up and drive the RoboArm's servos from Chrome over USB
---

# RoboArm console

Set up, centre, move and monitor the four HD1910M servos of the
[Spinworks RoboArm](https://github.com/spinworks-tech/RoboArm) straight from your browser,
with nothing to install.

- **With the arm:** open this Space in **Chrome or Edge on a laptop or desktop**, plug the
  servo USB board into the computer, switch on the 6 V supply and press
  *Connect to the arm (USB)*. The page talks to the board with Web Serial. Nothing goes
  through a server.
- **Without hardware:** press *Try the demo* to drive a simulated arm, in any browser.

Ubuntu's Chromium (a snap) needs `sudo snap connect chromium:raw-usb` once, then a restart.

Built from `software/web-console/` in the GitHub repository; please report issues there.
To play with the arm's kinematics in a simulator, see the
[RoboArm playground](https://huggingface.co/spaces/robomotic/roboarm-playground).
"""


def main() -> None:
    if DIST.exists():
        shutil.rmtree(DIST)
    DIST.mkdir()
    for name in FILES:
        shutil.copyfile(HERE / name, DIST / name)
    for name in FOLDERS:
        shutil.copytree(HERE / name, DIST / name)
    (DIST / "README.md").write_text(SPACE_README, encoding="utf-8")
    count = sum(1 for p in DIST.rglob("*") if p.is_file())
    print(f"Built {DIST} with {count} files")


if __name__ == "__main__":
    main()
