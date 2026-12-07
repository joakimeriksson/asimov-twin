"""The demo's render scene: Menlo's model plus things to look at, a head camera and a gantry.

Only for pictures. The physics of a run (bridge/sim.py) never sees any of this: the props, the
camera and the gantry frame are added here, through MjSpec, to a separate copy of the model that
only replays a trace.

The head camera is an assumption. Menlo's model has no camera, and the published files say only
"2MP monocular camera" in the head (external/asimov-1/README.md). It is put on `neck_pitch_link`
(so it turns with neck yaw and pitch) at the front of the head mesh, 5 cm above the link's
origin, looking straight ahead along the link's +x, level at neck pitch 0, with a 55 degree
vertical field of view (about 85 degrees horizontal at 16:9, a typical wide 2 MP module).
"""
from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from bridge.sim import MODEL_XML  # noqa: E402

HEAD_CAMERA = {"body": "neck_pitch_link", "pos": [0.10, 0.0, 0.05], "fovy": 55.0,
               "note": "assumed: front of the head mesh, 5 cm above the neck pitch axis, level, 55° vertical FOV"}

ORANGE, BLUE, TEAL, RED, SAND, WALL = ([0.949, 0.647, 0.255, 1], [0.290, 0.565, 0.851, 1], [0.235, 0.690, 0.627, 1],
                                       [0.878, 0.376, 0.353, 1], [0.835, 0.780, 0.690, 1], [0.86, 0.85, 0.82, 1])
GANTRY_X = -0.32   # the frame stands behind the robot


def props() -> list[dict]:
    """Boxes in the robot's field of view (it faces +x), a wall with a checkerboard, the gantry."""
    p = [
        {"name": "box_orange", "pos": [2.6, -0.75, 0.25], "size": [0.25, 0.25, 0.25], "rgba": ORANGE},
        {"name": "box_blue", "pos": [3.3, 0.95, 0.4], "size": [0.3, 0.3, 0.4], "rgba": BLUE},
        {"name": "pillar_teal", "pos": [4.6, -1.25, 0.7], "size": [0.12, 0.12, 0.7], "rgba": TEAL},
        {"name": "box_red", "pos": [2.4, 0.35, 0.12], "size": [0.12, 0.12, 0.12], "rgba": RED},
        {"name": "crate_sand", "pos": [3.9, -1.6, 0.3], "size": [0.4, 0.3, 0.3], "rgba": SAND},
        {"name": "wall", "pos": [6.5, 0.0, 1.1], "size": [0.05, 3.5, 1.1], "rgba": WALL},
    ]
    # a 6 x 4 checkerboard on the wall at eye height (a calibration target, 15 cm squares)
    for i in range(6):
        for j in range(4):
            if (i + j) % 2 == 0:
                p.append({"name": f"check_{i}_{j}", "pos": [6.44, -0.375 + 0.15 * i, 0.95 + 0.15 * j],
                          "size": [0.006, 0.075, 0.075], "rgba": [0.08, 0.09, 0.11, 1]})
    # the gantry: two posts and a beam behind the robot; the strap (shown while pinned) hangs to the torso
    p += [
        {"name": "gantry_post_l", "pos": [GANTRY_X, 0.55, 0.85], "size": [0.025, 0.025, 0.85], "rgba": [0.25, 0.27, 0.3, 1], "gantry": True},
        {"name": "gantry_post_r", "pos": [GANTRY_X, -0.55, 0.85], "size": [0.025, 0.025, 0.85], "rgba": [0.25, 0.27, 0.3, 1], "gantry": True},
        {"name": "gantry_beam", "pos": [GANTRY_X, 0.0, 1.7], "size": [0.03, 0.58, 0.03], "rgba": [0.25, 0.27, 0.3, 1], "gantry": True},
        {"name": "gantry_arm", "pos": [GANTRY_X / 2 - 0.05, 0.0, 1.7], "size": [abs(GANTRY_X) / 2 - 0.02, 0.02, 0.02], "rgba": [0.25, 0.27, 0.3, 1], "gantry": True},
        {"name": "gantry_strap", "pos": [-0.11, 0.0, 1.38], "size": [0.012, 0.03, 0.31], "rgba": [0.95, 0.75, 0.2, 1], "strap": True},
    ]
    return p


def _quat_from_axes(x, y) -> list[float]:
    x, y = np.asarray(x, float), np.asarray(y, float)
    z = np.cross(x, y)
    m = np.column_stack([x, y, z]).reshape(9)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, m)
    return q.tolist()


def build_model(xml: Path = MODEL_XML, offscreen=(1920, 1080)) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(xml))
    for t in spec.textures:   # a neutral grey checker floor, 0.5 m squares (texrepeat in the material)
        if t.name == "groundplane":
            t.rgb1, t.rgb2, t.mark, t.markrgb = [0.42, 0.44, 0.47], [0.34, 0.36, 0.39], mujoco.mjtMark.mjMARK_NONE, [0, 0, 0]
    for m in spec.materials:
        if m.name == "groundplane":
            m.texrepeat = [2, 2]
            m.reflectance = 0.08
    for m in spec.materials:
        if m.name == "visual_grey":
            m.rgba = [0.82, 0.83, 0.85, 1]
    wb = spec.worldbody
    for p in props():
        g = wb.add_geom()
        g.name, g.type, g.pos, g.size, g.rgba = p["name"], mujoco.mjtGeom.mjGEOM_BOX, p["pos"], p["size"], p["rgba"]
        g.contype = g.conaffinity = 0
        g.group = 1
    head = spec.body(HEAD_CAMERA["body"])
    c = head.add_camera()
    c.name = "head_camera"
    c.pos = HEAD_CAMERA["pos"]
    c.quat = _quat_from_axes([0, -1, 0], [0, 0, 1])   # looks along the link's +x, image up = +z
    c.fovy = HEAD_CAMERA["fovy"]
    spec.visual.global_.offwidth, spec.visual.global_.offheight = offscreen
    spec.visual.quality.shadowsize = 4096
    return spec.compile()
