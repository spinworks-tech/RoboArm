"""Build the Hugging Face Space for the RoboArm playground.

Copies the web app and the MuJoCo model into dist/, ready to serve locally or
to upload as a static Hugging Face Space.

    python build_space.py                 # build dist/
    python -m http.server -d dist 8000    # try it at http://localhost:8000

three.js and MuJoCo are downloaded into dist/vendor/ and the built pages point there,
so the Space does not depend on cdn.jsdelivr.net being reachable from the visitor's
browser (ad blockers and some networks block it). The source files keep the CDN links.
"""

import os
import re
import shutil
import stat
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parent / "simulation" / "mujoco"
MODEL_XML = "braccio_hd1910_light.xml"
DIST = HERE / "dist"
APP_FILES = ["index.html", "app.js", "style.css"]
CDN = "https://cdn.jsdelivr.net/npm/"
# Files the app loads from the CDN, relative to each package (see index.html and app.js).
THREE_FILES = [
    "build/three.module.js",
    "examples/jsm/controls/OrbitControls.js",
    "examples/jsm/controls/TransformControls.js",
]
MUJOCO_FILES = ["mujoco.js", "mujoco.wasm"]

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


def _download(url: str, dest: Path) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(url, timeout=60) as r:
        dest.write_bytes(r.read())


def vendor_libraries() -> None:
    """Copy three.js and MuJoCo into dist/vendor/ and point the built pages at them."""
    html = (DIST / "index.html").read_text(encoding="utf-8")
    app = (DIST / "app.js").read_text(encoding="utf-8")
    three_ver = re.search(r"npm/three@([\w.\-]+)/", html).group(1)
    mujoco_ver = re.search(r"MUJOCO_VERSION = '([\w.\-]+)'", app).group(1)

    three = f"three@{three_ver}"
    mujoco = f"@mujoco/mujoco@{mujoco_ver}"
    for f in THREE_FILES:
        _download(f"{CDN}{three}/{f}", DIST / "vendor" / three / f)
    for f in MUJOCO_FILES:
        _download(f"{CDN}{mujoco}/{f}", DIST / "vendor" / mujoco / f)

    html = html.replace(CDN, "./vendor/")
    app = app.replace(CDN, "./vendor/")
    if "cdn.jsdelivr" in html + app:
        raise SystemExit("A CDN link is left in the built app; add its file to build_space.py")
    (DIST / "index.html").write_text(html, encoding="utf-8")
    (DIST / "app.js").write_text(app, encoding="utf-8")


def main() -> None:
    if DIST.exists():
        shutil.rmtree(DIST, onexc=_make_writable)
    (DIST / "model").mkdir(parents=True)

    for name in APP_FILES:
        shutil.copyfile(HERE / name, DIST / name)

    vendor_libraries()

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
