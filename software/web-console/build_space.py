"""Build the Hugging Face Space for the RoboArm web console.

Copies the page (index.html, css/, js/) into dist/, adds the MuJoCo model for the Camera tab
(dist/model/) and the Space's README.

The Camera tab's libraries (three.js, MuJoCo, js-aruco2) are downloaded into dist/vendor/ and
the built page points there, so the Space does not depend on cdn.jsdelivr.net being reachable
from the visitor's browser (ad blockers and some networks block it). The source files keep the
CDN links: js/vendor.js and the import map in index.html.

    python build_space.py                 # build dist/
    python -m http.server -d dist 8000    # try it at http://localhost:8000
"""

import re
import shutil
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
DIST = HERE / "dist"
FILES = ["index.html"]
FOLDERS = ["css", "js"]
MODEL_DIR = HERE.parent / "simulation" / "mujoco"
MODEL_XML = "braccio_hd1910_light.xml"
CDN = "https://cdn.jsdelivr.net/npm/"
# Files the Camera tab loads from the CDN, relative to each package (see index.html and js/vendor.js).
THREE_FILES = ["build/three.module.js", "examples/jsm/controls/OrbitControls.js"]
MUJOCO_FILES = ["mujoco.js", "mujoco.wasm"]
ARUCO_FILES = ["src/cv.js", "src/aruco.js"]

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
- **With a webcam:** tab *6 · Camera* shows the camera picture next to, or under, the MuJoCo
  model of the arm, which copies the real arm's angles. A printed marker sheet lines the
  3D view up with the camera automatically.

Ubuntu's Chromium (a snap) needs `sudo snap connect chromium:raw-usb` once, then a restart.

Built from `software/web-console/` in the GitHub repository; please report issues there.
To play with the arm's kinematics in a simulator, see the
[RoboArm playground](https://huggingface.co/spaces/robomotic/roboarm-playground).
"""


def _download(url: str, dest: Path) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(url, timeout=60) as r:
        dest.write_bytes(r.read())


def vendor_libraries() -> None:
    """Copy the Camera tab's libraries into dist/vendor/ and point the built page at them."""
    html_path, vendor_path = DIST / "index.html", DIST / "js" / "vendor.js"
    html, vendor = html_path.read_text(encoding="utf-8"), vendor_path.read_text(encoding="utf-8")
    three = "three@" + re.search(r"npm/three@([\w.\-]+)/", html).group(1)
    mujoco = "@mujoco/mujoco@" + re.search(r"MUJOCO_VERSION = '([\w.\-]+)'", vendor).group(1)
    aruco = "js-aruco2@" + re.search(r"js-aruco2@([\w.\-]+)/", vendor).group(1)
    for package, files in ((three, THREE_FILES), (mujoco, MUJOCO_FILES), (aruco, ARUCO_FILES)):
        for f in files:
            _download(f"{CDN}{package}/{f}", DIST / "vendor" / package / f)
    # vendor.js lives in js/, the page at the top: both paths must reach dist/vendor/
    html_path.write_text(html.replace(CDN, "./vendor/"), encoding="utf-8")
    vendor_path.write_text(vendor.replace("export const CDN = '" + CDN + "'", "export const CDN = new URL('../vendor/', import.meta.url).href"), encoding="utf-8")
    left = [p for p in DIST.rglob("*.*") if p.suffix in (".html", ".js") and "vendor" not in p.parts
            and "cdn.jsdelivr" in p.read_text(encoding="utf-8")]
    if left:
        raise SystemExit(f"A CDN link is left in {left}; add its file to build_space.py")


def copy_model() -> int:
    """The MuJoCo model and its meshes, for the Camera tab's 3D arm."""
    xml = (MODEL_DIR / MODEL_XML).read_text(encoding="utf-8")
    (DIST / "model").mkdir()
    shutil.copyfile(MODEL_DIR / MODEL_XML, DIST / "model" / MODEL_XML)
    meshdir = re.search(r'meshdir="([^"]*)"', xml)
    meshdir = meshdir.group(1) if meshdir else ""
    # each STL once: the collision outlines load the same files as the visible parts
    meshes = sorted(set(re.findall(r'<mesh\b[^>]*\bfile="([^"]+)"', xml)))
    (DIST / "model" / meshdir).mkdir(parents=True, exist_ok=True)
    for f in meshes:
        shutil.copyfile(MODEL_DIR / meshdir / f, DIST / "model" / meshdir / f)
    return len(meshes)


def main() -> None:
    if DIST.exists():
        shutil.rmtree(DIST)
    DIST.mkdir()
    for name in FILES:
        shutil.copyfile(HERE / name, DIST / name)
    for name in FOLDERS:
        shutil.copytree(HERE / name, DIST / name)
    vendor_libraries()
    copy_model()
    (DIST / "README.md").write_text(SPACE_README, encoding="utf-8")
    count = sum(1 for p in DIST.rglob("*") if p.is_file())
    print(f"Built {DIST} with {count} files")


if __name__ == "__main__":
    main()
