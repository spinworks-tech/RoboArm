"""Build the Hugging Face Space for the RoboArm playground.

Copies the web app and the MuJoCo model into dist/, ready to serve locally or
to upload as a static Hugging Face Space.

    python build_space.py                 # build dist/
    python -m http.server -d dist 8000    # try it at http://localhost:8000
"""

import os
import re
import shutil
import stat
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parent / "simulation" / "mujoco"
MODEL_XML = "braccio_hd1910_light.xml"
DIST = HERE / "dist"
APP_FILES = ["index.html", "app.js", "style.css"]

SPACE_README = """---
title: RoboArm Playground
emoji: 🦾
colorFrom: yellow
colorTo: gray
sdk: static
app_file: index.html
pinned: false
license: apache-2.0
short_description: Forward and inverse kinematics of a desktop arm in MuJoCo
---

# RoboArm playground

Play with the [Spinworks RoboArm](https://github.com/spinworks-tech/RoboArm) in your
browser: move the joints (forward kinematics) or drag a target and watch the arm reach
it (inverse kinematics). The arm is the real MuJoCo model of the robot, simulated with
MuJoCo's official WebAssembly build, so nothing runs on a server.

Built from `software/web/` in the GitHub repository; please report issues there.
"""


def _make_writable(func, path, _exc):
    os.chmod(path, stat.S_IWRITE)
    func(path)


def main() -> None:
    if DIST.exists():
        shutil.rmtree(DIST, onexc=_make_writable)
    (DIST / "model").mkdir(parents=True)

    for name in APP_FILES:
        shutil.copyfile(HERE / name, DIST / name)

    xml_path = MODEL_DIR / MODEL_XML
    xml = xml_path.read_text(encoding="utf-8")
    shutil.copyfile(xml_path, DIST / "model" / MODEL_XML)

    meshdir = re.search(r'meshdir="([^"]*)"', xml)
    meshdir = meshdir.group(1) if meshdir else ""
    # each STL once: the collision outlines load the same files as the visible parts
    meshes = sorted(set(re.findall(r'<mesh\b[^>]*\bfile="([^"]+)"', xml)))
    (DIST / "model" / meshdir).mkdir(parents=True, exist_ok=True)
    for f in meshes:
        shutil.copyfile(MODEL_DIR / meshdir / f, DIST / "model" / meshdir / f)

    (DIST / "README.md").write_text(SPACE_README, encoding="utf-8")
    print(f"Built {DIST} with {len(meshes)} meshes")


if __name__ == "__main__":
    main()
