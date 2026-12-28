"""The demo's render scene: Menlo's model in a furnished room, a head camera and a gantry.

Only for pictures. The physics of a run (bridge/sim.py) never sees any of this: the room, its
furniture, the camera and the gantry frame are added here, through MjSpec, to a separate copy of
the model that only replays a trace. The robot walks on MuJoCo's flat floor, and the furniture
stands clear of the paths of the recorded runs (the walk-around run's path goes from the gantry at
the origin to (3.6, -1.0), by way of (2.7, 0.7)).

The room is an open-plan living space, 10 m by 7.8 m and 2.7 m high, with the robot's stand in the
middle of it:
- the robot starts facing +x, towards garden doors in the +x wall;
- a living area along the +y wall (sofa, coffee table, rug, armchair, floor lamp, bookshelf);
- a dining table and six chairs, and a kitchen along the -y wall;
- a workbench, a door and a sideboard behind the robot, at the -x end.

Each prop is a dict: name, pos, size (half extents; for "cyl" [r, r, half height], for "sphere"
the three radii), rgba (sRGB), and optionally:
- shape: "box" (default), "cyl" (along z; "taper" is the top radius over the bottom one) or "sphere";
- yaw: rotation about z, radians;
- mat: "matte" (default), "wood", "fabric", "metal", "gloss", "leaf", "light" (glows: lamps),
  "glass" (the view out of a window: unlit) or "screen";
- cut: [nx, ny, nz, c]: drawn only while the camera is on the room's side, n . eye > c (walls,
  the ceiling and what hangs on them, so a camera outside the room sees in);
- noshadow: casts no shadow (window views);
- gantry / strap: the gantry frame; the strap shows only while the robot is pinned.

ROOM (data.json "room") holds the floor, the sun that comes in through the windows, the lamps and
the ambient-occlusion footprints that both renderers use.

The head camera is an assumption. Menlo's model has no camera, and the published files say only
"2MP monocular camera" in the head (external/asimov-1/README.md). It is put on `neck_pitch_link`
(so it turns with neck yaw and pitch) at the front of the head mesh, 5 cm above the link's
origin, looking straight ahead along the link's +x, level at neck pitch 0, with a 55 degree
vertical field of view (about 85 degrees horizontal at 16:9, a typical wide 2 MP module).

    uv run --project bridge python viz/demo/scene.py DEST

puts this scene into an existing build (DEST/data.json's props, room and head camera, and the
current index.html), without the forward kinematics of build.py.
"""
from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from bridge.sim import MODEL_XML  # noqa: E402

HEAD_CAMERA = {"body": "neck_pitch_link", "pos": [0.10, 0.0, 0.05], "fovy": 55.0,
               "note": "assumed: front of the head mesh, 5 cm above the neck pitch axis, level, 55° vertical FOV"}

X0, X1, Y0, Y1, H = -3.0, 7.0, -4.2, 3.6, 2.7       # the room's inner faces, the ceiling
WALL_T = 0.12
GANTRY_X = -0.32   # the frame stands behind the robot

CUT = {"+x": [-1, 0, 0, -X1], "-x": [1, 0, 0, X0], "+y": [0, -1, 0, -Y1], "-y": [0, 1, 0, Y0], "ceil": [0, 0, -1, -H]}

# colours, sRGB
PAINT, ACCENT, TRIM = [0.89, 0.87, 0.83, 1], [0.62, 0.67, 0.58, 1], [0.95, 0.94, 0.92, 1]
OAK, WALNUT, CHARCOAL, BLACK = [0.74, 0.57, 0.39, 1], [0.42, 0.28, 0.18, 1], [0.20, 0.20, 0.21, 1], [0.08, 0.08, 0.09, 1]
SOFA, SOFA_DARK, LEATHER = [0.34, 0.42, 0.50, 1], [0.27, 0.33, 0.40, 1], [0.58, 0.33, 0.18, 1]
MUSTARD, TERRA, CREAM = [0.86, 0.63, 0.25, 1], [0.77, 0.43, 0.31, 1], [0.93, 0.90, 0.84, 1]
STEEL, BRASS, STONE, CABINET = [0.70, 0.71, 0.72, 1], [0.78, 0.63, 0.36, 1], [0.86, 0.86, 0.84, 1], [0.55, 0.63, 0.60, 1]
GREENS = ([0.24, 0.42, 0.22, 1], [0.30, 0.50, 0.26, 1], [0.19, 0.36, 0.20, 1], [0.36, 0.55, 0.30, 1])
SKY, GARDEN, HEDGE = [0.80, 0.88, 0.97, 1], [0.50, 0.66, 0.42, 1], [0.32, 0.47, 0.28, 1]
GANTRY = [0.25, 0.27, 0.3, 1]

SUN = {"dir": None, "color": [1.0, 0.95, 0.86], "elevation_deg": 36.0, "azimuth_deg": -24.0}
_e, _a = math.radians(SUN["elevation_deg"]), math.radians(SUN["azimuth_deg"])
SUN["dir"] = [round(math.cos(_e) * math.cos(_a), 4), round(math.cos(_e) * math.sin(_a), 4), round(math.sin(_e), 4)]   # towards the sun

LAMPS = [   # warm point lights: position, colour, intensity (three.js candela; softrender scales it)
    {"name": "floor_lamp", "pos": [1.95, 3.18, 1.45], "color": [1.0, 0.78, 0.52], "intensity": 2.5},
    {"name": "pendant_l", "pos": [3.92, -2.4, 1.56], "color": [1.0, 0.80, 0.56], "intensity": 3.0},
    {"name": "pendant_r", "pos": [4.72, -2.4, 1.56], "color": [1.0, 0.80, 0.56], "intensity": 3.0},
    {"name": "desk_lamp", "pos": [-2.62, -1.75, 1.15], "color": [1.0, 0.85, 0.66], "intensity": 1.5},
]

DOWNLIGHTS = [(x, y) for x in (-1.6, 0.8, 3.2, 5.6) for y in (-2.6, 0.0, 2.4)]


class Props:
    """A list of props; `group(origin, yaw)` places a piece built in its own frame (front towards
    its -y, on the floor at z 0)."""

    def __init__(self):
        self.items: list[dict] = []

    def add(self, name, pos, size, rgba, **kw):
        p = {"name": name, "pos": [round(float(v), 4) for v in pos], "size": [round(float(v), 4) for v in size], "rgba": list(rgba)}
        for k, v in kw.items():
            if v is not None and v is not False and not (k == "yaw" and abs(v) < 1e-9):
                p[k] = round(v, 4) if isinstance(v, float) else v
        self.items.append(p)
        return p

    def box(self, name, c, h, rgba, **kw):
        return self.add(name, c, h, rgba, **kw)

    def cyl(self, name, c, r, hz, rgba, taper=None, **kw):
        return self.add(name, c, [r, r, hz], rgba, shape="cyl", taper=taper, **kw)

    def sphere(self, name, c, r, rgba, **kw):
        rr = r if isinstance(r, (list, tuple)) else [r, r, r]
        return self.add(name, c, rr, rgba, shape="sphere", **kw)

    def group(self, origin, yaw=0.0):
        return _Group(self, origin, yaw)


class _Group:
    def __init__(self, props, origin, yaw):
        self.props, self.o, self.yaw = props, origin, yaw
        self.c, self.s = math.cos(yaw), math.sin(yaw)

    def _place(self, pos):
        x, y, z = pos
        return [self.o[0] + self.c * x - self.s * y, self.o[1] + self.s * x + self.c * y, self.o[2] + z]

    def box(self, name, c, h, rgba, yaw=0.0, **kw):
        return self.props.box(name, self._place(c), h, rgba, yaw=self.yaw + yaw, **kw)

    def cyl(self, name, c, r, hz, rgba, yaw=0.0, **kw):
        return self.props.cyl(name, self._place(c), r, hz, rgba, yaw=self.yaw + yaw, **kw)

    def sphere(self, name, c, r, rgba, yaw=0.0, **kw):
        return self.props.sphere(name, self._place(c), r, rgba, yaw=self.yaw + yaw, **kw)


def _rng(name: str) -> np.random.Generator:
    return np.random.default_rng(sum(ord(ch) * 31 ** i for i, ch in enumerate(name)) % (2 ** 32))


# ------------------------------------------------------------------------------- the room's shell
def shell(P: Props):
    t, h2 = WALL_T, H / 2
    # +x wall, with garden doors (y -1.5..1.1, up to 2.25 m)
    dy0, dy1, dz = -1.5, 1.1, 2.25
    wx = X1 + t / 2
    P.box("wall_px_a", [wx, (Y0 - t + dy0) / 2, h2], [t / 2, (dy0 - Y0 + t) / 2, h2], PAINT, cut=CUT["+x"])
    P.box("wall_px_b", [wx, (dy1 + Y1 + t) / 2, h2], [t / 2, (Y1 + t - dy1) / 2, h2], PAINT, cut=CUT["+x"])
    P.box("wall_px_top", [wx, (dy0 + dy1) / 2, (dz + H) / 2], [t / 2, (dy1 - dy0) / 2, (H - dz) / 2], PAINT, cut=CUT["+x"])
    # -y wall, with a window over the kitchen sink (x 5.6..6.45, z 1.05..2.15)
    kx0, kx1, kz0, kz1 = 5.6, 6.45, 1.05, 2.15
    wy = Y0 - t / 2
    P.box("wall_my_a", [(X0 - t + kx0) / 2, wy, h2], [(kx0 - X0 + t) / 2, t / 2, h2], PAINT, cut=CUT["-y"])
    P.box("wall_my_b", [(kx1 + X1 + t) / 2, wy, h2], [(X1 + t - kx1) / 2, t / 2, h2], PAINT, cut=CUT["-y"])
    P.box("wall_my_low", [(kx0 + kx1) / 2, wy, kz0 / 2], [(kx1 - kx0) / 2, t / 2, kz0 / 2], PAINT, cut=CUT["-y"])
    P.box("wall_my_top", [(kx0 + kx1) / 2, wy, (kz1 + H) / 2], [(kx1 - kx0) / 2, t / 2, (H - kz1) / 2], PAINT, cut=CUT["-y"])
    # -x wall (a door in it, closed), +y wall (the sofa's, painted sage)
    P.box("wall_mx", [X0 - t / 2, (Y0 + Y1) / 2, h2], [t / 2, (Y1 - Y0) / 2 + t, h2], PAINT, cut=CUT["-x"])
    P.box("wall_py", [(X0 + X1) / 2, Y1 + t / 2, h2], [(X1 - X0) / 2 + t, t / 2, h2], ACCENT, cut=CUT["+y"])
    P.box("ceiling", [(X0 + X1) / 2, (Y0 + Y1) / 2, H + t / 2], [(X1 - X0) / 2 + t, (Y1 - Y0) / 2 + t, t / 2], [0.96, 0.96, 0.95, 1], cut=CUT["ceil"])
    for i, (x, y) in enumerate(DOWNLIGHTS):
        P.cyl(f"downlight_{i}", [x, y, H - 0.004], 0.055, 0.004, [1.0, 0.97, 0.90, 1], mat="light", cut=CUT["ceil"], noshadow=True)
    # skirting boards, 9 cm
    sk, st = 0.045, 0.008
    P.box("skirt_mx", [X0 + st, (Y0 + Y1) / 2, sk], [st, (Y1 - Y0) / 2, sk], TRIM, cut=CUT["-x"])
    P.box("skirt_py", [(X0 + X1) / 2, Y1 - st, sk], [(X1 - X0) / 2, st, sk], TRIM, cut=CUT["+y"])
    P.box("skirt_my", [(X0 + 3.7) / 2, Y0 + st, sk], [(3.7 - X0) / 2, st, sk], TRIM, cut=CUT["-y"])
    P.box("skirt_px_a", [X1 - st, (Y0 + dy0) / 2, sk], [st, (dy0 - Y0) / 2, sk], TRIM, cut=CUT["+x"])
    P.box("skirt_px_b", [X1 - st, (dy1 + Y1) / 2, sk], [st, (Y1 - dy1) / 2, sk], TRIM, cut=CUT["+x"])
    # the garden doors: a frame, two leaves, the garden behind the glass
    fr, fx = 0.03, X1 + 0.03
    for nm, y in (("l", dy0 + fr), ("m", (dy0 + dy1) / 2), ("r", dy1 - fr)):
        P.box(f"door_frame_{nm}", [fx, y, dz / 2], [0.035, fr, dz / 2], TRIM, cut=CUT["+x"])
    P.box("door_frame_top", [fx, (dy0 + dy1) / 2, dz - fr], [0.035, (dy1 - dy0) / 2, fr], TRIM, cut=CUT["+x"])
    P.box("door_frame_sill", [fx, (dy0 + dy1) / 2, 0.025], [0.04, (dy1 - dy0) / 2, 0.025], TRIM, cut=CUT["+x"])
    for nm, y in (("l", (3 * dy0 + dy1) / 4), ("r", (dy0 + 3 * dy1) / 4)):
        P.box(f"door_rail_{nm}", [fx, y, 0.95], [0.03, (dy1 - dy0) / 4 - fr, 0.02], TRIM, cut=CUT["+x"])
    gx = X1 + 0.5
    P.box("view_sky", [gx, (dy0 + dy1) / 2, (dz + 0.9) / 2], [0.01, (dy1 - dy0) / 2 + 0.1, (dz - 0.9) / 2 + 0.05], SKY, mat="glass", noshadow=True, cut=CUT["+x"])
    P.box("view_hedge", [gx - 0.02, (dy0 + dy1) / 2, 0.55], [0.01, (dy1 - dy0) / 2 + 0.1, 0.4], HEDGE, mat="glass", noshadow=True, cut=CUT["+x"])
    P.box("view_lawn", [gx - 0.04, (dy0 + dy1) / 2, 0.1], [0.01, (dy1 - dy0) / 2 + 0.1, 0.12], GARDEN, mat="glass", noshadow=True, cut=CUT["+x"])
    for nm, y in (("l", dy0 - 0.28), ("r", dy1 + 0.28)):            # curtains, drawn back
        P.box(f"curtain_{nm}", [X1 - 0.1, y, 1.2], [0.05, 0.24, 1.18], CREAM, mat="fabric")
    P.cyl("curtain_rod", [X1 - 0.1, (dy0 + dy1) / 2, 2.45], 0.012, 1.85, BRASS, mat="metal", yaw=0.0)
    P.items[-1]["axis"] = "y"
    # the kitchen window
    wf = Y0 - 0.03
    for nm, (x, hx, z, hz) in {"l": (kx0 + fr, fr, (kz0 + kz1) / 2, (kz1 - kz0) / 2), "r": (kx1 - fr, fr, (kz0 + kz1) / 2, (kz1 - kz0) / 2),
                               "t": ((kx0 + kx1) / 2, (kx1 - kx0) / 2, kz1 - fr, fr), "b": ((kx0 + kx1) / 2, (kx1 - kx0) / 2, kz0 + fr, fr),
                               "m": ((kx0 + kx1) / 2, 0.02, (kz0 + kz1) / 2, (kz1 - kz0) / 2)}.items():
        P.box(f"kwin_frame_{nm}", [x, wf, z], [hx, 0.035, hz], TRIM, cut=CUT["-y"])
    P.box("kwin_view", [(kx0 + kx1) / 2, Y0 - 0.5, (kz0 + kz1) / 2], [(kx1 - kx0) / 2 + 0.1, 0.01, (kz1 - kz0) / 2 + 0.1], [0.74, 0.84, 0.95, 1],
          mat="glass", noshadow=True, cut=CUT["-y"])
    P.box("kwin_sill", [(kx0 + kx1) / 2, Y0 + 0.04, kz0 - 0.015], [(kx1 - kx0) / 2 + 0.05, 0.05, 0.015], TRIM, cut=CUT["-y"])
    # the door in the -x wall, closed
    ddy, dw, dh = 2.15, 0.45, 2.08
    P.box("door", [X0 + 0.02, ddy, dh / 2], [0.02, dw, dh / 2], [0.93, 0.92, 0.89, 1], mat="gloss", cut=CUT["-x"])
    for i, z in enumerate((0.55, 1.45)):
        P.box(f"door_panel_{i}", [X0 + 0.043, ddy, z], [0.004, dw - 0.09, 0.36], [0.89, 0.88, 0.85, 1], mat="gloss", cut=CUT["-x"])
    for nm, y in (("l", ddy - dw - 0.035), ("r", ddy + dw + 0.035)):
        P.box(f"door_trim_{nm}", [X0 + 0.012, y, (dh + 0.04) / 2], [0.012, 0.035, (dh + 0.04) / 2], TRIM, cut=CUT["-x"])
    P.box("door_trim_t", [X0 + 0.012, ddy, dh + 0.04], [0.012, dw + 0.07, 0.035], TRIM, cut=CUT["-x"])
    P.box("door_handle", [X0 + 0.07, ddy - dw + 0.08, 1.02], [0.012, 0.06, 0.01], BRASS, mat="metal", cut=CUT["-x"])


# -------------------------------------------------------------------------------- the furniture
def sofa(P: Props, origin, yaw=0.0):
    g = P.group(origin, yaw)
    for i, (x, y) in enumerate(((-1.02, -0.38), (1.02, -0.38), (-1.02, 0.38), (1.02, 0.38))):
        g.box(f"sofa_leg_{i}", [x, y, 0.05], [0.025, 0.025, 0.05], WALNUT, mat="wood")
    g.box("sofa_base", [0, 0, 0.2], [1.1, 0.46, 0.1], SOFA_DARK, mat="fabric")
    for i in range(3):
        g.box(f"sofa_seat_{i}", [-0.627 + 0.627 * i, -0.13, 0.37], [0.31, 0.33, 0.07], SOFA, mat="fabric")
        g.box(f"sofa_back_cushion_{i}", [-0.627 + 0.627 * i, 0.17, 0.63], [0.30, 0.09, 0.19], SOFA, mat="fabric")
    g.box("sofa_back", [0, 0.34, 0.56], [0.95, 0.12, 0.26], SOFA_DARK, mat="fabric")
    for nm, x in (("l", -1.02), ("r", 1.02)):
        g.box(f"sofa_arm_{nm}", [x, 0, 0.37], [0.08, 0.46, 0.25], SOFA_DARK, mat="fabric")
    g.box("sofa_pillow_l", [-0.72, 0.02, 0.6], [0.2, 0.06, 0.18], MUSTARD, mat="fabric", yaw=0.22)
    g.box("sofa_pillow_r", [0.74, 0.02, 0.6], [0.19, 0.06, 0.17], TERRA, mat="fabric", yaw=-0.18)
    g.box("sofa_throw", [0.55, -0.12, 0.445], [0.32, 0.3, 0.008], CREAM, mat="fabric", yaw=0.12)


def coffee_table(P: Props, origin, yaw=0.0):
    g = P.group(origin, yaw)
    g.box("coffee_top", [0, 0, 0.405], [0.6, 0.32, 0.025], WALNUT, mat="wood")
    g.box("coffee_shelf", [0, 0, 0.12], [0.54, 0.27, 0.012], WALNUT, mat="wood")
    for i, (x, y) in enumerate(((-0.55, -0.27), (0.55, -0.27), (-0.55, 0.27), (0.55, 0.27))):
        g.box(f"coffee_leg_{i}", [x, y, 0.19], [0.022, 0.022, 0.19], WALNUT, mat="wood")
    g.box("coffee_book_a", [-0.3, 0.05, 0.445], [0.14, 0.1, 0.015], [0.73, 0.22, 0.2, 1], yaw=0.15)
    g.box("coffee_book_b", [-0.3, 0.05, 0.474], [0.12, 0.09, 0.014], CREAM, yaw=-0.1)
    g.cyl("coffee_vase", [0.3, -0.05, 0.51], 0.05, 0.08, [0.2, 0.32, 0.36, 1], taper=0.7, mat="gloss")
    for i in range(3):
        g.sphere(f"coffee_vase_leaf_{i}", [0.3 + 0.04 * (i - 1), -0.05 + 0.03 * (i % 2), 0.64 + 0.03 * i], [0.05, 0.04, 0.07], GREENS[i], mat="leaf")
    g.box("coffee_tray", [0.05, 0.12, 0.437], [0.13, 0.08, 0.007], BRASS, mat="metal")
    g.cyl("coffee_candle", [0.05, 0.12, 0.475], 0.035, 0.035, CREAM)


def rug(P: Props, origin, half, yaw=0.0):
    g = P.group(origin, yaw)
    g.box("rug", [0, 0, 0.006], [half[0], half[1], 0.006], [0.52, 0.36, 0.30, 1], mat="fabric")
    g.box("rug_field", [0, 0, 0.0125], [half[0] - 0.12, half[1] - 0.12, 0.0005], [0.85, 0.80, 0.70, 1], mat="fabric")
    g.box("rug_medallion", [0, 0, 0.0134], [half[0] * 0.45, half[1] * 0.4, 0.0004], [0.60, 0.42, 0.33, 1], mat="fabric")


def armchair(P: Props, origin, yaw=0.0):
    g = P.group(origin, yaw)
    for i, (x, y) in enumerate(((-0.34, -0.34), (0.34, -0.34), (-0.34, 0.34), (0.34, 0.34))):
        g.cyl(f"armchair_leg_{i}", [x, y, 0.075], 0.02, 0.075, WALNUT, taper=0.7, mat="wood")
    g.box("armchair_base", [0, 0, 0.235], [0.42, 0.42, 0.085], LEATHER, mat="gloss")
    g.box("armchair_seat", [0, -0.08, 0.37], [0.30, 0.32, 0.055], LEATHER, mat="gloss")
    g.box("armchair_back", [0, 0.33, 0.62], [0.42, 0.09, 0.31], LEATHER, mat="gloss")
    for nm, x in (("l", -0.36), ("r", 0.36)):
        g.box(f"armchair_arm_{nm}", [x, 0, 0.47], [0.06, 0.42, 0.15], LEATHER, mat="gloss")


def floor_lamp(P: Props, origin):
    g = P.group(origin)
    g.cyl("floorlamp_base", [0, 0, 0.012], 0.15, 0.012, BLACK, mat="metal")
    g.cyl("floorlamp_pole", [0, 0, 0.72], 0.012, 0.7, BLACK, mat="metal")
    g.cyl("floorlamp_shade", [0, 0, 1.53], 0.21, 0.15, [0.98, 0.90, 0.76, 1], taper=0.78, mat="light")


def plant(P: Props, name, origin, height=1.3, pot=0.17, pot_rgba=(0.92, 0.91, 0.88, 1)):
    g = P.group(origin)
    rng = _rng(name)
    g.cyl(f"{name}_pot", [0, 0, pot * 1.1], pot * 0.8, pot * 1.1, list(pot_rgba), taper=1.25, mat="gloss")
    g.cyl(f"{name}_soil", [0, 0, pot * 2.18], pot * 0.95, 0.01, [0.22, 0.16, 0.12, 1])
    for i in range(3):
        a = 2 * math.pi * i / 3
        g.cyl(f"{name}_stem_{i}", [0.03 * math.cos(a), 0.03 * math.sin(a), pot * 2.2 + (height - pot * 2.2) * 0.4], 0.01,
              (height - pot * 2.2) * 0.4, [0.30, 0.26, 0.18, 1])
    n = max(6, int(height * 7))
    for i in range(n):
        u = i / (n - 1)
        z = pot * 2.2 + 0.15 + u * (height - pot * 2.2 - 0.2)
        r = 0.07 + 0.12 * math.sin(math.pi * min(1.0, 0.25 + u * 0.9))
        a = rng.uniform(0, 2 * math.pi)
        rr = rng.uniform(0.04, 0.22) * (1 - 0.4 * u)
        g.sphere(f"{name}_leaf_{i}", [rr * math.cos(a), rr * math.sin(a), z], [r, r * rng.uniform(0.6, 0.9), r * 0.55], GREENS[i % 4],
                 mat="leaf", yaw=float(rng.uniform(0, math.pi)))


def bookshelf(P: Props, origin, yaw=0.0):
    g = P.group(origin, yaw)
    w, d, h = 0.8, 0.17, 2.0
    g.box("shelf_plinth", [0, 0, 0.03], [w - 0.01, d - 0.01, 0.03], WALNUT, mat="wood")
    for nm, x in (("l", -w + 0.01), ("r", w - 0.01)):
        g.box(f"shelf_side_{nm}", [x, 0, h / 2], [0.012, d, h / 2], OAK, mat="wood")
    g.box("shelf_backboard", [0, d - 0.005, h / 2], [w, 0.005, h / 2], [0.66, 0.50, 0.35, 1], mat="wood")
    levels = [0.06, 0.45, 0.85, 1.25, 1.62, 1.99]
    for i, z in enumerate(levels):
        g.box(f"shelf_board_{i}", [0, 0, z], [w - 0.02, d, 0.012], OAK, mat="wood")
    rng = _rng("bookshelf")
    spines = [[0.62, 0.18, 0.16, 1], [0.18, 0.30, 0.45, 1], [0.86, 0.80, 0.68, 1], [0.24, 0.40, 0.30, 1], [0.80, 0.58, 0.22, 1],
              [0.12, 0.12, 0.14, 1], [0.55, 0.45, 0.60, 1], [0.92, 0.92, 0.90, 1], [0.40, 0.22, 0.14, 1], [0.30, 0.55, 0.62, 1]]
    for s, (z0, z1) in enumerate(zip(levels[:-1], levels[1:])):
        x = -w + 0.04
        room = z1 - z0 - 0.03
        gap_at = rng.uniform(-0.3, 0.4)
        while x < w - 0.06:
            if abs(x - gap_at) < 0.12 and s % 2 == 0:     # an ornament instead of books
                if s == 0:
                    g.box(f"shelf_box_{s}_{len(P.items)}", [x + 0.09, -0.02, z0 + 0.012 + 0.08], [0.1, 0.12, 0.08], [0.72, 0.62, 0.48, 1], mat="fabric")
                else:
                    g.cyl(f"shelf_vase_{s}_{len(P.items)}", [x + 0.08, -0.02, z0 + 0.012 + 0.1], 0.05, 0.1, [0.85, 0.40, 0.25, 1] if s == 2 else CREAM, taper=0.6, mat="gloss")
                x += 0.22
                continue
            bw = rng.uniform(0.012, 0.028)
            bh = min(room, rng.uniform(0.17, 0.30))
            bd = rng.uniform(0.09, 0.13)
            g.box(f"book_{s}_{len(P.items)}", [x + bw, 0.15 - bd, z0 + 0.012 + bh / 2], [bw, bd, bh / 2],
                  spines[int(rng.integers(len(spines)))])
            x += 2 * bw + 0.003
            if rng.uniform() < 0.08:
                x += rng.uniform(0.03, 0.1)


def dining(P: Props, origin):
    g = P.group(origin)
    g.box("dining_top", [0, 0, 0.725], [0.9, 0.48, 0.025], OAK, mat="wood")
    for nm, (x, y, hx, hy) in {"apron_f": (0, -0.4, 0.78, 0.012), "apron_b": (0, 0.4, 0.78, 0.012),
                               "apron_l": (-0.8, 0, 0.012, 0.36), "apron_r": (0.8, 0, 0.012, 0.36)}.items():
        g.box(f"dining_{nm}", [x, y, 0.65], [hx, hy, 0.05], OAK, mat="wood")
    for i, (x, y) in enumerate(((-0.8, -0.4), (0.8, -0.4), (-0.8, 0.4), (0.8, 0.4))):
        g.box(f"dining_leg_{i}", [x, y, 0.35], [0.035, 0.035, 0.35], OAK, mat="wood")
    chairs = [(-0.4, -0.75, math.pi), (0.4, -0.75, math.pi), (-0.4, 0.75, 0.0), (0.4, 0.75, 0.0),
              (-1.12, 0.0, math.pi / 2), (1.12, 0.0, -math.pi / 2)]
    for i, (x, y, a) in enumerate(chairs):
        chair(P, f"chair_{i}", [origin[0] + x, origin[1] + y, 0], a + (0.06 if i % 2 else -0.05))
    # on the table: a runner, a fruit bowl with oranges, a carafe, two glasses
    g.box("dining_runner", [0, 0, 0.7515], [0.75, 0.16, 0.0015], [0.82, 0.78, 0.70, 1], mat="fabric")
    g.cyl("fruit_bowl", [0.1, 0.02, 0.79], 0.15, 0.04, [0.90, 0.89, 0.86, 1], taper=1.4, mat="gloss")
    rng = _rng("oranges")
    for i in range(6):
        a = 2 * math.pi * i / 5 + 0.3
        rr, z = (0.075, 0.83) if i < 5 else (0.0, 0.875)
        g.sphere(f"orange_{i}", [0.1 + rr * math.cos(a), 0.02 + rr * math.sin(a), z], 0.04 * rng.uniform(0.92, 1.05), [0.95, 0.55, 0.12, 1], mat="gloss")
    g.cyl("carafe", [-0.45, 0.05, 0.86], 0.05, 0.11, [0.80, 0.88, 0.90, 1], taper=0.55, mat="gloss")
    for i, x in enumerate((-0.3, -0.6)):
        g.cyl(f"glass_{i}", [x, -0.12 + 0.2 * i, 0.8], 0.032, 0.05, [0.85, 0.90, 0.92, 1], mat="gloss")


def chair(P: Props, name, origin, yaw):
    g = P.group(origin, yaw)
    g.box(f"{name}_seat", [0, 0, 0.455], [0.21, 0.2, 0.02], CHARCOAL, mat="wood")
    for i, (x, y) in enumerate(((-0.18, -0.17), (0.18, -0.17))):
        g.box(f"{name}_leg_f{i}", [x, y, 0.22], [0.015, 0.015, 0.22], CHARCOAL, mat="wood")
    for i, x in enumerate((-0.18, 0.18)):
        g.box(f"{name}_post_{i}", [x, 0.18, 0.44], [0.015, 0.015, 0.44], CHARCOAL, mat="wood")
    g.box(f"{name}_rail", [0, 0.18, 0.80], [0.19, 0.014, 0.07], CHARCOAL, mat="wood")
    g.box(f"{name}_rail_low", [0, 0.18, 0.62], [0.19, 0.01, 0.015], CHARCOAL, mat="wood")
    g.box(f"{name}_pad", [0, -0.01, 0.484], [0.18, 0.17, 0.01], [0.75, 0.68, 0.58, 1], mat="fabric")


def pendant(P: Props, name, x, y, z=1.62):
    P.cyl(f"{name}_cord", [x, y, (z + 0.2 + H) / 2], 0.004, (H - z - 0.2) / 2, BLACK, cut=CUT["ceil"])
    P.cyl(f"{name}_canopy", [x, y, H - 0.015], 0.05, 0.015, BLACK, mat="metal", cut=CUT["ceil"])
    P.cyl(f"{name}_shade", [x, y, z + 0.1], 0.2, 0.1, [0.12, 0.13, 0.14, 1], taper=0.25, mat="metal")
    P.cyl(f"{name}_shade_in", [x, y, z + 0.004], 0.19, 0.004, [1.0, 0.92, 0.76, 1], mat="light", noshadow=True)


def kitchen(P: Props):
    fy = Y0 + 0.6                       # the cabinets' fronts
    # the fridge, at the left end
    P.box("fridge", [4.085, Y0 + 0.35, 0.99], [0.36, 0.35, 0.99], STEEL, mat="metal")
    P.box("fridge_gap", [4.085, Y0 + 0.702, 1.22], [0.355, 0.002, 0.004], [0.3, 0.3, 0.32, 1])
    for i, (z, hz) in enumerate(((1.6, 0.3), (0.65, 0.4))):
        P.box(f"fridge_handle_{i}", [4.36, Y0 + 0.73, z], [0.01, 0.015, hz], [0.85, 0.86, 0.87, 1], mat="metal")
    # base cabinets x 4.47..6.95
    x0, x1 = 4.47, 6.95
    P.box("kitchen_plinth", [(x0 + x1) / 2, Y0 + 0.28, 0.05], [(x1 - x0) / 2, 0.28, 0.05], [0.18, 0.18, 0.18, 1])
    P.box("kitchen_carcass", [(x0 + x1) / 2, Y0 + 0.29, 0.48], [(x1 - x0) / 2, 0.29, 0.38], CABINET)
    P.box("kitchen_counter", [(x0 + x1) / 2, Y0 + 0.32, 0.88], [(x1 - x0) / 2, 0.32, 0.02], STONE, mat="gloss")
    P.box("kitchen_splash", [(x0 + 5.6) / 2, Y0 + 0.006, 1.2], [(5.6 - x0) / 2, 0.006, 0.3], [0.92, 0.92, 0.90, 1], mat="gloss", cut=CUT["-y"])
    P.box("kitchen_splash_r", [(6.45 + x1) / 2, Y0 + 0.006, 1.2], [(x1 - 6.45) / 2, 0.006, 0.3], [0.92, 0.92, 0.90, 1], mat="gloss", cut=CUT["-y"])
    units = np.linspace(x0, x1, 5)
    for i, (a, b) in enumerate(zip(units[:-1], units[1:])):
        c = (a + b) / 2
        if i == 0:      # the oven, under the hob
            P.box("oven_door", [c, fy + 0.012, 0.42], [(b - a) / 2 - 0.004, 0.012, 0.28], [0.10, 0.10, 0.11, 1], mat="screen")
            P.box("oven_window", [c, fy + 0.025, 0.40], [(b - a) / 2 - 0.08, 0.002, 0.15], [0.22, 0.20, 0.19, 1], mat="screen")
            P.box("oven_handle", [c, fy + 0.05, 0.66], [(b - a) / 2 - 0.06, 0.012, 0.01], STEEL, mat="metal")
            P.box("drawer_0", [c, fy + 0.01, 0.79], [(b - a) / 2 - 0.004, 0.01, 0.055], CABINET, mat="gloss")
        else:
            P.box(f"cab_door_{i}", [c, fy + 0.01, 0.43], [(b - a) / 2 - 0.004, 0.01, 0.32], CABINET, mat="gloss")
            P.box(f"drawer_{i}", [c, fy + 0.01, 0.82], [(b - a) / 2 - 0.004, 0.01, 0.035], CABINET, mat="gloss")
            P.box(f"cab_handle_{i}", [c, fy + 0.03, 0.72], [0.1, 0.01, 0.008], BRASS, mat="metal")
    hob_x = (units[0] + units[1]) / 2
    P.box("hob", [hob_x, Y0 + 0.32, 0.9025], [0.29, 0.25, 0.003], [0.06, 0.06, 0.07, 1], mat="screen")
    for i, (dx, dy) in enumerate(((-0.13, -0.1), (0.13, -0.1), (-0.13, 0.1), (0.13, 0.1))):
        P.cyl(f"hob_ring_{i}", [hob_x + dx, Y0 + 0.32 + dy, 0.906], 0.08 if i % 3 == 0 else 0.065, 0.0008, [0.22, 0.22, 0.23, 1])
    P.box("hood", [hob_x, Y0 + 0.25, 1.68], [0.3, 0.25, 0.06], STEEL, mat="metal")
    P.box("hood_chimney", [hob_x, Y0 + 0.14, 2.18], [0.13, 0.14, 0.44], STEEL, mat="metal")
    P.cyl("pot", [hob_x - 0.13, Y0 + 0.22, 0.97], 0.1, 0.065, [0.62, 0.64, 0.66, 1], mat="metal")
    # the sink, under the window
    sx = (5.6 + 6.45) / 2
    P.box("sink_rim", [sx, Y0 + 0.33, 0.902], [0.3, 0.21, 0.003], STEEL, mat="metal")
    P.box("sink_bowl", [sx, Y0 + 0.33, 0.905], [0.26, 0.17, 0.002], [0.36, 0.37, 0.38, 1], mat="metal")
    P.cyl("tap", [sx, Y0 + 0.09, 1.04], 0.012, 0.14, STEEL, mat="metal")
    P.box("tap_spout", [sx, Y0 + 0.16, 1.17], [0.012, 0.08, 0.012], STEEL, mat="metal")
    # open shelves between the hood and the window, an upper cabinet right of it
    for i, z in enumerate((1.55, 1.95)):
        P.box(f"kshelf_{i}", [5.33, Y0 + 0.13, z], [0.24, 0.13, 0.018], OAK, mat="wood", cut=CUT["-y"])
        for j in range(3):
            P.cyl(f"jar_{i}_{j}", [5.17 + 0.16 * j, Y0 + 0.12, z + 0.018 + 0.07], 0.05, 0.07 - 0.01 * j,
                  [[0.9, 0.9, 0.88, 1], [0.35, 0.45, 0.55, 1], [0.85, 0.62, 0.35, 1]][(i + j) % 3], mat="gloss", cut=CUT["-y"])
    P.box("upper_cab", [6.7, Y0 + 0.18, 1.82], [0.25, 0.18, 0.36], CABINET, mat="gloss", cut=CUT["-y"])
    # on the counter: a chopping board, a kettle, a bowl of lemons
    P.box("chop_board", [5.1, Y0 + 0.3, 0.912], [0.2, 0.13, 0.012], OAK, mat="wood", yaw=0.12)
    P.cyl("kettle", [6.75, Y0 + 0.25, 0.99], 0.08, 0.09, [0.85, 0.30, 0.22, 1], taper=0.8, mat="gloss")


def desk(P: Props):
    """A workbench against the -x wall, behind the robot: a laptop, a monitor, a lamp, a chair."""
    cx, cy = X0 + 0.36, -1.2
    P.box("desk_top", [cx, cy, 0.735], [0.36, 0.8, 0.02], OAK, mat="wood")
    for i, (dx, dy) in enumerate(((-0.3, -0.74), (0.3, -0.74), (-0.3, 0.74), (0.3, 0.74))):
        P.box(f"desk_leg_{i}", [cx + dx, cy + dy, 0.36], [0.02, 0.02, 0.36], BLACK, mat="metal")
    P.box("desk_drawers", [cx, cy + 0.55, 0.42], [0.3, 0.2, 0.28], [0.93, 0.93, 0.91, 1], mat="gloss")
    P.box("monitor", [X0 + 0.16, cy + 0.15, 1.08], [0.02, 0.34, 0.2], BLACK, mat="gloss")
    P.box("monitor_screen", [X0 + 0.183, cy + 0.15, 1.085], [0.002, 0.32, 0.18], [0.10, 0.16, 0.24, 1], mat="screen")
    for i in range(7):      # a terminal on the screen
        P.box(f"monitor_line_{i}", [X0 + 0.1855, cy + 0.15 - 0.27 + (0.12 + 0.05 * (i % 3)) / 2, 1.23 - 0.04 * i], [0.0005, (0.12 + 0.05 * (i % 3)) / 2, 0.006],
              [0.55, 0.85, 0.60, 1] if i % 4 else [0.95, 0.65, 0.25, 1], mat="glass", noshadow=True)
    P.box("monitor_stand", [X0 + 0.13, cy + 0.15, 0.82], [0.02, 0.03, 0.08], BLACK, mat="metal")
    P.box("monitor_foot", [X0 + 0.16, cy + 0.15, 0.76], [0.09, 0.12, 0.006], BLACK, mat="metal")
    P.box("keyboard", [cx + 0.08, cy + 0.15, 0.762], [0.07, 0.22, 0.008], [0.85, 0.85, 0.86, 1])
    P.box("laptop_base", [cx + 0.05, cy - 0.5, 0.762], [0.12, 0.16, 0.008], [0.62, 0.63, 0.65, 1], mat="metal", yaw=0.3)
    P.box("laptop_lid", [cx - 0.07, cy - 0.53, 0.88], [0.006, 0.16, 0.115], [0.62, 0.63, 0.65, 1], mat="metal", yaw=0.3)
    P.cyl("mug", [cx + 0.2, cy + 0.5, 0.8], 0.04, 0.05, [0.95, 0.55, 0.15, 1], mat="gloss")
    P.cyl("desklamp_base", [X0 + 0.16, cy - 0.55, 0.76], 0.07, 0.008, BLACK, mat="metal")
    P.cyl("desklamp_arm", [X0 + 0.16, cy - 0.55, 0.96], 0.008, 0.2, BLACK, mat="metal")
    P.cyl("desklamp_head", [X0 + 0.2, cy - 0.55, 1.18], 0.07, 0.05, BLACK, taper=0.4, mat="metal")
    # a blueprint on the wall above it
    P.box("blueprint", [X0 + 0.01, cy + 0.1, 1.72], [0.008, 0.45, 0.32], [0.16, 0.30, 0.52, 1], cut=CUT["-x"])
    for i, (dy, dz, hy, hz) in enumerate(((0, 0.18, 0.06, 0.003), (0, -0.05, 0.003, 0.22), (-0.07, 0.0, 0.003, 0.15), (0.07, 0.0, 0.003, 0.15),
                                          (-0.25, -0.1, 0.12, 0.003), (0.25, -0.1, 0.12, 0.003), (0, 0.24, 0.04, 0.04), (0.3, 0.2, 0.08, 0.003))):
        P.box(f"blueprint_line_{i}", [X0 + 0.0185, cy + 0.1 + dy, 1.72 + dz], [0.0005, hy, hz], [0.82, 0.88, 0.95, 1], cut=CUT["-x"])
    # the office chair, facing the desk
    ox, oy = X0 + 0.95, cy + 0.1
    for i in range(5):
        a = 2 * math.pi * i / 5
        P.box(f"ochair_foot_{i}", [ox + 0.15 * math.cos(a), oy + 0.15 * math.sin(a), 0.06], [0.15, 0.02, 0.015], BLACK, mat="metal", yaw=a)
        P.sphere(f"ochair_wheel_{i}", [ox + 0.29 * math.cos(a), oy + 0.29 * math.sin(a), 0.03], 0.028, BLACK)
    P.cyl("ochair_lift", [ox, oy, 0.27], 0.025, 0.2, [0.55, 0.56, 0.58, 1], mat="metal")
    P.box("ochair_seat", [ox, oy, 0.49], [0.25, 0.25, 0.04], [0.22, 0.24, 0.27, 1], mat="fabric")
    P.box("ochair_back", [ox + 0.26, oy, 0.82], [0.03, 0.22, 0.25], [0.22, 0.24, 0.27, 1], mat="fabric")
    P.box("ochair_spine", [ox + 0.25, oy, 0.58], [0.015, 0.03, 0.08], BLACK, mat="metal")


def sideboard(P: Props):
    """A low sideboard on the -y wall behind the robot's start, records and a turntable on it."""
    cx, cy = -1.7, Y0 + 0.23
    P.box("sideboard", [cx, cy, 0.4], [0.8, 0.22, 0.3], WALNUT, mat="wood")
    for i in range(4):
        P.box(f"sideboard_door_{i}", [cx - 0.6 + 0.4 * i, cy + 0.223, 0.4], [0.195, 0.003, 0.28], [0.47, 0.32, 0.21, 1], mat="wood")
    for i, x in enumerate((-0.7, 0.7)):
        P.box(f"sideboard_leg_{i}", [cx + x, cy, 0.05], [0.02, 0.18, 0.05], BLACK, mat="metal")
    P.box("turntable", [cx - 0.35, cy, 0.73], [0.22, 0.17, 0.03], [0.85, 0.83, 0.80, 1], mat="wood")
    P.cyl("record", [cx - 0.38, cy, 0.765], 0.15, 0.003, BLACK, mat="gloss")
    P.cyl("record_label", [cx - 0.38, cy, 0.769], 0.045, 0.001, [0.85, 0.35, 0.2, 1])
    for i, (x, hz, c) in enumerate(((0.25, 0.14, TERRA), (0.42, 0.1, CREAM))):
        P.cyl(f"sideboard_vase_{i}", [cx + x, cy, 0.7 + hz], 0.06, hz, c, taper=0.6, mat="gloss")
    P.box("art_frame", [cx, Y0 + 0.012, 1.55], [0.55, 0.012, 0.38], BLACK, cut=CUT["-y"])
    P.box("art_canvas", [cx, Y0 + 0.026, 1.55], [0.51, 0.003, 0.34], [0.95, 0.93, 0.88, 1], cut=CUT["-y"])
    P.cyl("art_sun", [cx + 0.15, Y0 + 0.03, 1.65], 0.12, 0.001, [0.93, 0.55, 0.20, 1], cut=CUT["-y"])
    P.items[-1]["axis"] = "y"
    P.box("art_hill", [cx - 0.1, Y0 + 0.031, 1.36], [0.38, 0.001, 0.1], [0.34, 0.45, 0.40, 1], cut=CUT["-y"])


def sofa_art(P: Props):
    """An abstract canvas over the sofa: colour blocks."""
    x, z = 3.6, 1.6
    P.box("sofa_art_frame", [x, Y1 - 0.015, z], [0.72, 0.015, 0.42], [0.85, 0.80, 0.72, 1], mat="wood", cut=CUT["+y"])
    P.box("sofa_art_canvas", [x, Y1 - 0.032, z], [0.68, 0.003, 0.38], [0.94, 0.92, 0.87, 1], cut=CUT["+y"])
    for i, (dx, dz, hx, hz, c) in enumerate(((-0.35, 0.1, 0.25, 0.2, [0.20, 0.30, 0.42, 1]), (0.15, -0.08, 0.3, 0.22, MUSTARD),
                                             (0.42, 0.18, 0.16, 0.12, TERRA), (-0.1, -0.24, 0.4, 0.06, [0.30, 0.45, 0.38, 1]))):
        P.box(f"sofa_art_block_{i}", [x + dx, Y1 - 0.036 - 0.0005 * i, z + dz], [hx, 0.001, hz], c, cut=CUT["+y"])


def gantry(P: Props):
    """Two posts and a beam behind the robot; the strap (shown while pinned) hangs to the torso."""
    P.box("gantry_post_l", [GANTRY_X, 0.55, 0.85], [0.025, 0.025, 0.85], GANTRY, mat="metal", gantry=True)
    P.box("gantry_post_r", [GANTRY_X, -0.55, 0.85], [0.025, 0.025, 0.85], GANTRY, mat="metal", gantry=True)
    for nm, y in (("l", 0.55), ("r", -0.55)):
        P.box(f"gantry_foot_{nm}", [GANTRY_X, y, 0.012], [0.25, 0.04, 0.012], GANTRY, mat="metal", gantry=True)
    P.box("gantry_beam", [GANTRY_X, 0.0, 1.7], [0.03, 0.58, 0.03], GANTRY, mat="metal", gantry=True)
    P.box("gantry_arm", [GANTRY_X / 2 - 0.05, 0.0, 1.7], [abs(GANTRY_X) / 2 - 0.02, 0.02, 0.02], GANTRY, mat="metal", gantry=True)
    P.box("gantry_strap", [-0.11, 0.0, 1.38], [0.012, 0.03, 0.31], [0.95, 0.75, 0.2, 1], strap=True)


def props() -> list[dict]:
    P = Props()
    shell(P)
    rug(P, [3.6, 2.2, 0], [1.6, 1.15])
    sofa(P, [3.6, 3.12, 0])
    coffee_table(P, [3.6, 1.88, 0])
    armchair(P, [5.75, 1.95, 0], -math.pi / 2 - 0.35)
    floor_lamp(P, [1.95, 3.18, 0])
    sofa_art(P)
    bookshelf(P, [0.35, Y1 - 0.18, 0])
    plant(P, "plant_sofa", [5.2, 3.22, 0], 1.35)
    plant(P, "plant_door", [6.55, -1.95, 0], 1.6, pot=0.19, pot_rgba=(0.70, 0.42, 0.30, 1))
    plant(P, "plant_corner", [X0 + 0.35, Y1 - 0.35, 0], 1.1, pot=0.16)
    dining(P, [4.32, -2.4, 0])
    for nm, x in (("pendant_l", 3.92), ("pendant_r", 4.72)):
        pendant(P, nm, x, -2.4)
    kitchen(P)
    desk(P)
    sideboard(P)
    gantry(P)
    return P.items


def ao_footprints(items: list[dict]) -> list[list[float]]:
    """Soft dark patches on the floor under the furniture (ambient occlusion, baked into the floor in
    both renderers): [cx, cy, hx, hy, strength], one per piece of furniture."""
    out = [
        [3.6, 3.12, 1.15, 0.5, 0.55],      # sofa
        [3.6, 1.88, 0.62, 0.34, 0.35],     # coffee table
        [5.75, 1.95, 0.45, 0.45, 0.45],    # armchair
        [0.35, Y1 - 0.18, 0.82, 0.2, 0.5],  # bookshelf
        [4.32, -2.4, 0.95, 0.52, 0.35],    # dining table
        [4.085, Y0 + 0.35, 0.38, 0.37, 0.55],   # fridge
        [5.71, Y0 + 0.3, 1.26, 0.32, 0.55],     # base cabinets
        [X0 + 0.36, -1.2, 0.38, 0.82, 0.3],     # desk
        [-1.7, Y0 + 0.23, 0.82, 0.24, 0.45],    # sideboard
        [1.95, 3.18, 0.16, 0.16, 0.3], [5.2, 3.22, 0.2, 0.2, 0.4], [6.55, -1.95, 0.2, 0.2, 0.4], [X0 + 0.35, Y1 - 0.35, 0.18, 0.18, 0.4],
        [X0 + 0.95, -1.1, 0.3, 0.3, 0.3],       # office chair
    ]
    for p in items:
        if p["name"].startswith("chair_") and p["name"].endswith("_seat"):
            out.append([p["pos"][0], p["pos"][1], 0.22, 0.22, 0.3])
    return [[round(v, 3) for v in r] for r in out]


def room(items: list[dict] | None = None) -> dict:
    items = items if items is not None else props()
    return {"x": [X0, X1], "y": [Y0, Y1], "h": H, "wall": WALL_T, "floor": "oak planks",
            "sun": SUN, "lamps": LAMPS, "ao": ao_footprints(items),
            "windows": [{"wall": "+x", "y": [-1.5, 1.1], "z": [0.05, 2.25]}, {"wall": "-y", "x": [5.6, 6.45], "z": [1.05, 2.15]}]}


def _quat_from_axes(x, y) -> list[float]:
    x, y = np.asarray(x, float), np.asarray(y, float)
    z = np.cross(x, y)
    m = np.column_stack([x, y, z]).reshape(9)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, m)
    return q.tolist()


def build_model(xml: Path = MODEL_XML, offscreen=(1920, 1080), duck: dict | None = None,
                paint: Path | None = None) -> mujoco.MjModel:
    """The render scene: Menlo's model in the furnished room; with `duck` ({"origin": [x, y, yaw],
    "duck_sim": DIR or None}), Pollen's Microduck where the run had it (bridge.duck). With `paint`
    (a directory with the page's robot.bin, data.json and livery.bin, made from this same model),
    Asimov wears the page's paint in MuJoCo's own pictures too (see `_paint`)."""
    spec = mujoco.MjSpec.from_file(str(xml))
    for t in spec.textures:   # a warm wood-toned floor, 0.5 m squares (texrepeat in the material)
        if t.name == "groundplane":
            t.rgb1, t.rgb2, t.mark, t.markrgb = [0.62, 0.48, 0.33], [0.56, 0.43, 0.30], mujoco.mjtMark.mjMARK_NONE, [0, 0, 0]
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
        shape = p.get("shape", "box")
        g.name, g.pos, g.rgba = p["name"], p["pos"], p["rgba"]
        if shape == "cyl":
            g.type = mujoco.mjtGeom.mjGEOM_CYLINDER
            r = p["size"][0] * (1 + p.get("taper", 1.0)) / 2
            g.size = [r, p["size"][2], 0]
        elif shape == "sphere":
            g.type, g.size = mujoco.mjtGeom.mjGEOM_ELLIPSOID, p["size"]
        else:
            g.type, g.size = mujoco.mjtGeom.mjGEOM_BOX, p["size"]
        q = [math.cos(p.get("yaw", 0) / 2), 0, 0, math.sin(p.get("yaw", 0) / 2)]
        if p.get("axis") == "y":        # a cylinder lying along y (or its local y)
            q2 = np.zeros(4)
            mujoco.mju_mulQuat(q2, np.array(q), np.array([math.cos(math.pi / 4), math.sin(math.pi / 4), 0, 0]))
            q = q2.tolist()
        g.quat = q
        g.contype = g.conaffinity = 0
        g.group = 1
    head = spec.body(HEAD_CAMERA["body"])
    c = head.add_camera()
    c.name = "head_camera"
    c.pos = HEAD_CAMERA["pos"]
    c.quat = _quat_from_axes([0, -1, 0], [0, 0, 1])   # looks along the link's +x, image up = +z
    c.fovy = HEAD_CAMERA["fovy"]
    if duck is not None:
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from bridge import duck as D
        D.attacher(tuple(duck["origin"]), duck.get("duck_sim"))(spec)
    spec.visual.global_.offwidth, spec.visual.global_.offheight = offscreen
    spec.visual.quality.shadowsize = 4096
    if paint is None:
        return spec.compile()
    return _paint(spec, Path(paint))


def _paint(spec, d: Path) -> mujoco.MjModel:
    """Asimov in the page's paint (livery.py: one colour per triangle of robot.bin, the page's
    simplified meshes in their geom frames): each of its visual meshes becomes one mesh per colour,
    a geom of that colour where the mesh was (group 1, so the page's mesh table, which is group 2,
    does not change), and the plain grey original goes to group 3, which MuJoCo does not draw."""
    plain = spec.compile()
    geoms = [g for g in range(plain.ngeom)
             if plain.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and plain.geom_group[g] == 2]
    table = json.loads((d / "data.json").read_text())["meshes"]
    if len(table) != len(geoms):
        raise ValueError(f"{d}: {len(table)} meshes in data.json, {len(geoms)} in the model")
    nv = sum(m["v"][1] for m in table)
    raw = np.fromfile(d / "robot.bin", dtype="<f4")
    verts = raw[:nv * 3].reshape(-1, 3)
    faces = raw[nv * 3:].view("<u4").reshape(-1, 3)
    colour = np.fromfile(d / "livery.bin", dtype=np.uint8).reshape(-1, 3)
    mats = {}
    for i, (g, m) in enumerate(zip(geoms, table)):
        if m["body"].startswith("duck/"):
            continue
        v = verts[m["v"][0]:m["v"][0] + m["v"][1]]
        f = faces[m["f"][0]:m["f"][0] + m["f"][1]]
        c = colour[m["f"][0]:m["f"][0] + m["f"][1]]
        body = spec.body(m["body"])
        for k, rgb in enumerate(np.unique(c, axis=0)):
            tri = f[(c == rgb).all(axis=1)]
            if len(tri) < 4:
                continue
            used, idx = np.unique(tri, return_inverse=True)
            mesh = spec.add_mesh()
            mesh.name = f"paint_{i}_{k}"
            mesh.uservert = v[used].astype(np.float64).ravel().tolist()
            mesh.userface = idx.reshape(-1, 3).astype(np.int32).ravel().tolist()
            mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
            key = tuple(int(x) for x in rgb)
            if key not in mats:
                mat = spec.add_material()
                mat.name = "paint_%02x%02x%02x" % key
                mat.rgba = [key[0] / 255, key[1] / 255, key[2] / 255, 1]
                mat.specular, mat.shininess = (0.6, 0.7) if sum(key) < 150 else (0.4, 0.5)   # a glossy black body
                mats[key] = mat.name
            pg = body.add_geom()
            pg.type, pg.meshname, pg.material = mujoco.mjtGeom.mjGEOM_MESH, mesh.name, mats[key]
            pg.pos, pg.quat = plain.geom_pos[g].tolist(), plain.geom_quat[g].tolist()
            pg.contype = pg.conaffinity = 0
            pg.group, pg.density = 1, 0
    model = spec.compile()
    for g in range(model.ngeom):
        b = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[g]) or ""
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_group[g] == 2 and not b.startswith("duck/"):
            model.geom_group[g] = 3
    return model


def rescene(dest: Path) -> None:
    """Put the current scene into an existing build: data.json's props, room and head camera, index.html."""
    d = json.loads((dest / "data.json").read_text())
    items = props()
    d["props"], d["room"], d["head_camera"] = items, room(items), HEAD_CAMERA
    (dest / "data.json").write_text(json.dumps(d, separators=(",", ":"), ensure_ascii=False))
    shutil.copy(Path(__file__).resolve().parent / "index.html", dest / "index.html")
    print(f"{dest}: {len(items)} props", file=sys.stderr)


if __name__ == "__main__":
    for a in sys.argv[1:]:
        rescene(Path(a))
