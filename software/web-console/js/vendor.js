// Libraries the Camera tab loads, only when it is first opened. The page itself needs none of them.
// build_space.py downloads these files into dist/vendor/ and rewrites CDN below to './vendor/',
// so the Space does not depend on the CDN (ad blockers and some networks block it).
// three.js is in the import map in index.html, with the same CDN prefix.
export const CDN = 'https://cdn.jsdelivr.net/npm/';
export const MUJOCO_VERSION = '4.1.0';
export const MUJOCO_BASE = `${CDN}@mujoco/mujoco@${MUJOCO_VERSION}/`;
export const ARUCO_BASE = `${CDN}js-aruco2@2.0.0/src/`;

// The MuJoCo model: dist/model/ in the Space (copied by build_space.py), or straight from the
// repository when this folder's parent (software/) is served.
export const MODEL_FILE = 'braccio_hd1910_light.xml';
export const MODEL_BASES = ['model/', '../simulation/mujoco/'];
