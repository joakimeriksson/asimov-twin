"""The robot's paint: one sRGB colour per triangle of robot.bin, written to livery.bin (uint8 RGB).

    uv run --project bridge python viz/demo/livery.py DEST

The look follows the orange Asimov 1 colourway in Asimov's public product renders: a glossy black
body; an orange chest plate with an arched lower edge, an orange head frame round a black face
and black ear pods, orange shoulder caps, an orange waist ring, orange bands above the elbows,
orange forearm side plates and small orange ankle links. The meshes have one body per link,
so the parts are picked by position and facing in the first pose of the trace (the robot stands
at the origin, facing +x, y to its left). The paint lines (CUTS) are cut into the mesh first, so
a colour edge runs along its curve and not along the triangles' edges: this rewrites robot.bin
and data.json's mesh table (running it again cuts nothing new). softrender.py and index.html use livery.bin when it is
there and fall back to plain grey without it. build.py runs this after writing robot.bin.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

ORANGE = (236, 92, 24)
BLACK = (24, 26, 30)
STEEL = (120, 124, 130)


def quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _ellipse(y, w, h):
    """A rounded bump of half-width w and height h over |y| < w (zero outside)."""
    return h * np.sqrt(np.clip(1 - (y / w) ** 2, 0, 1))


def arch(y):
    """The lower edge of the chest plate: a rounded U over the stomach (Asimov's renders)."""
    return 0.80 + _ellipse(y, 0.062, 0.085)


def neckline(y):
    return 1.065 - _ellipse(y, 0.066, 0.058)


# the paint lines, cut into the mesh so the colour edges follow them and not the triangles:
# per body, scalar functions of the rest-pose position whose zero set is a line
CUTS = {
    "waist_yaw_link": [lambda x, y, z: z - arch(y), lambda x, y, z: neckline(y) - z,
                       lambda x, y, z: x + 0.045, lambda x, y, z: z - 0.722],
    "neck_pitch_link": [lambda x, y, z: 0.036 - np.abs(y), lambda x, y, z: z - 1.115,
                        lambda x, y, z: 1.236 - z, lambda x, y, z: np.abs(y) - 0.057,
                        lambda x, y, z: z - 1.09],
    "left_shoulder_yaw_link": [lambda x, y, z: z - 0.716],
    "right_shoulder_yaw_link": [lambda x, y, z: z - 0.716],
}


def cut(v: np.ndarray, f: np.ndarray, w: np.ndarray, g) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Split the triangles that cross g's zero set (g of the rest-pose positions w) along it. A new
    vertex per crossed edge, shared by both triangles there; v (geom frame) and w get the same
    interpolation. Winding is kept. Returns v, f, w."""
    s = g(*w.T)
    sg = np.where(s > 2e-6, 1, np.where(s < -2e-6, -1, 0))      # 0: on the line (float32 rounding)
    st = sg[f]
    cross = np.nonzero((st < 0).any(1) & (st > 0).any(1))[0]
    if not len(cross):
        return v, f, w
    nv, nw, edge = [v], [w], {}
    n0 = len(v)
    def mid(a, b):
        k = (min(a, b), max(a, b))
        if k not in edge:
            # the crossing on the edge: g is curved (the arch), so refine the straight-line guess
            lo, hi, glo = 0.0, 1.0, s[a]
            t = s[a] / (s[a] - s[b])
            for _ in range(40):
                gt = g(*(w[a] + (w[b] - w[a]) * t))
                if abs(gt) < 1e-9:
                    break
                if (gt < 0) == (glo < 0):
                    lo = t
                else:
                    hi = t
                t = (lo + hi) / 2
            edge[k] = n0 + len(edge)
            nv.append((v[a] + (v[b] - v[a]) * t)[None]); nw.append((w[a] + (w[b] - w[a]) * t)[None])
        return edge[k]
    new = []
    for i in cross:
        a, b, c = f[i]
        sa, sb, sc = st[i]
        if 0 in (sa, sb, sc):
            # one corner on the line, the others either side: two triangles, cut on the far edge
            if sb == 0:
                a, b, c = b, c, a
            elif sc == 0:
                a, b, c = c, a, b
            x = mid(b, c)
            new += [(a, b, x), (a, x, c)]
            continue
        # rotate so the lone corner (alone on its side) comes first, keeping the winding
        if sb != sa and sb != sc:
            a, b, c = b, c, a
        elif sc != sa and sc != sb:
            a, b, c = c, a, b
        x, y = mid(a, b), mid(a, c)
        new += [(a, x, y), (x, b, c), (x, c, y)]
    keep = np.ones(len(f), bool); keep[cross] = False
    return np.concatenate(nv), np.concatenate([f[keep], np.array(new, f.dtype)]), np.concatenate(nw)


def paint(body: str, c: np.ndarray, n: np.ndarray) -> np.ndarray:
    """Colours (N, 3) for triangles with world centroids c and outward unit normals n (rest pose)."""
    x, y, z = c.T
    nx, ny, nz = n.T
    out = np.empty((len(c), 3), np.uint8)
    out[:] = BLACK
    side = np.sign(y.mean()) if abs(y.mean()) > 0.02 else 0.0
    outward = ny * side          # > 0: facing away from the body's centre line
    o = np.zeros(len(c), bool)
    if body == "waist_yaw_link":
        o = (nx > -0.3) & (x > -0.045) & (z > arch(y)) & (z < neckline(y))
        o |= z < 0.722                                               # the waist ring
    elif body == "neck_pitch_link":
        face = (nx > 0.35) & (np.abs(y) < 0.036) & (z > 1.115) & (z < 1.236)
        ears = np.abs(y) > 0.057
        under = z < 1.09                  # the neck mount under the chin
        o = ~(face | ears | under)
    elif "shoulder_pitch" in body:
        o = outward > 0.5
    elif "shoulder_yaw" in body:
        o = z < 0.716
    elif "elbow" in body:
        o = (np.abs(ny) > 0.65) & (x > -0.07)
    elif "ankle_pitch" in body:
        o[:] = True
    elif "hip_pitch" in body or "wrist" in body:
        out[outward > 0.6] = STEEL if "hip_pitch" in body else BLACK
    out[o] = ORANGE
    return out


def livery(dest: Path) -> np.ndarray:
    """Cut the paint lines into robot.bin (rewriting it and data.json's mesh table; cutting again
    changes nothing) and return the colour of every triangle."""
    data = json.load(open(dest / "data.json"))
    meshes = data["meshes"]
    raw = (dest / "robot.bin").read_bytes()
    nv = sum(m["v"][1] for m in meshes)
    verts = np.frombuffer(raw, "<f4", nv * 3).reshape(-1, 3).astype(np.float64)
    faces = np.frombuffer(raw, "<u4", offset=nv * 12).reshape(-1, 3)
    pose = np.fromfile(dest / "poses.bin", "<f4", (len(meshes) + 1) * 7).reshape(-1, 7)
    root = pose[[i for i, m in enumerate(meshes) if m["body"] == "pelvis_link"][0], :3]
    cols, vs, fs = [], [], []
    for i, m in enumerate(meshes):
        v0, nvv = m["v"]
        f0, nf = m["f"]
        v, f = verts[v0:v0 + nvv], faces[f0:f0 + nf].astype(np.int64)
        R, p = quat_mat(pose[i, 3:7]), pose[i, :3] - [root[0], root[1], 0]
        w = v @ R.T + p
        for g in CUTS.get(m["body"], []):
            v, f, w = cut(v, f, w, g)
        vs.append(v); fs.append(f)
        t = w[f]
        c = t.mean(1)
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        n *= np.where(np.einsum("ij,ij->i", n, c - w.mean(0)) < 0, -1, 1)[:, None]   # outward
        if "rgba" in m:   # the Microduck (bridge.duck): Pollen's own colours, as sRGB
            cols.append(np.tile(np.clip(np.array(m["rgba"][:3]) * 255 + 0.5, 0, 255).astype(np.uint8), (len(f), 1)))
            continue
        cols.append(paint(m["body"], c, n))
    voff = foff = 0
    for m, v, f in zip(meshes, vs, fs):
        m["v"], m["f"] = [voff, len(v)], [foff, len(f)]
        voff += len(v); foff += len(f)
    with open(dest / "robot.bin", "wb") as fh:
        for v in vs:
            fh.write(v.astype("<f4").tobytes())
        for f in fs:
            fh.write(f.astype("<u4").tobytes())
    (dest / "data.json").write_text(json.dumps(data, separators=(",", ":"), ensure_ascii=False))
    return np.concatenate(cols)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dest", type=Path)
    a = ap.parse_args()
    col = livery(a.dest)
    col.tofile(a.dest / "livery.bin")
    print(f"livery.bin: {len(col)} triangles, {np.mean(np.all(col == ORANGE, 1)) * 100:.0f}% orange")


if __name__ == "__main__":
    main()
