"""A small CPU rasterizer for the demo's pictures: the robot (the meshes and poses build.py wrote),
the room and its props (scene.py, through data.json). No GPU or window system (MuJoCo's offscreen
renderer needs a CoreGraphics connection on macOS, which sandboxes and SSH sessions lack).

    uv run --project bridge --with pillow python viz/demo/softrender.py DEST [--t 5.0] [--out frame.png]

renders the third-person view and the head camera at virtual time t into PNGs (a check of the
data the page draws). render.py uses it for the videos.

The z-buffer is filled per triangle size class: every triangle of at most k x k pixels tests its
k x k candidate pixels at once (numpy), k = 2, 4, 8, ...

Light, in a room (data.json "room"): the sun through the windows, with a shadow map (the room's
furniture once, the robot per frame); ambient light from above, darkened near the floor, walls and
ceiling and under the furniture; the lamps as warm point lights; glossy highlights from the sun and
the ceiling. Walls, the ceiling and what hangs on them are left out while the camera is outside
them, so a camera outside the room looks in. Without a room (an older build): one sun, a
checkered floor, fog.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

SKY_TOP, SKY_BOT = np.array([0.075, 0.086, 0.106]), np.array([0.16, 0.18, 0.21])
SUN = np.array([0.45, -0.55, 0.85]) / np.linalg.norm([0.45, -0.55, 0.85])
FOG = (9.0, 26.0)
NEAR = 0.05
MATS = {"matte": (0.05, False), "wood": (0.22, False), "fabric": (0.0, False), "metal": (0.6, False), "gloss": (0.7, False),
        "leaf": (0.12, False), "screen": (0.9, False), "light": (0.0, True), "glass": (0.0, True)}    # gloss, unlit
SHADOW_RES = 2048
CHUNK = 1 << 20


def _clip_near(v):
    """A triangle in camera space (3, xyz), cut to z > NEAR: zero, one or two triangles."""
    poly = []
    for a, b in ((v[0], v[1]), (v[1], v[2]), (v[2], v[0])):
        ia, ib = a[2] > NEAR, b[2] > NEAR
        if ia:
            poly.append(a)
        if ia != ib:
            u = (NEAR - a[2]) / (b[2] - a[2])
            poly.append(a + (b - a) * u)
    return [np.array([poly[0], poly[j], poly[j + 1]]) for j in range(1, len(poly) - 1)]


def mesh_color(body: str) -> tuple[float, float, float]:
    if any(k in body for k in ("ankle_roll", "wrist", "neck_yaw", "hip_roll", "shoulder_pitch")):
        return (0.24, 0.26, 0.29)
    if "neck_pitch" in body:
        return (0.90, 0.91, 0.92)
    return (0.80, 0.81, 0.83)


def corner_normals(v: np.ndarray, f: np.ndarray, crease_deg: float = 50.0) -> np.ndarray:
    """Smooth normals per triangle corner (nf, 3, 3): the area-weighted mean of the faces round each
    vertex, except across a crease (a corner whose mean leans more than crease_deg from its own face
    keeps the face normal), so curved shells look curved and real edges stay sharp."""
    t = v[f]
    fn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    vs = np.zeros_like(v)
    for k in range(3):
        np.add.at(vs, f[:, k], fn)
    vs /= np.linalg.norm(vs, axis=1, keepdims=True) + 1e-12
    fu = fn / (np.linalg.norm(fn, axis=1, keepdims=True) + 1e-12)
    cn = vs[f]
    flat = np.einsum("ijk,ik->ij", cn, fu) < np.cos(np.radians(crease_deg))
    cn[flat] = np.broadcast_to(fu[:, None], cn.shape)[flat]
    return cn


def quat_mat(q):
    """(x, y, z, w) -> 3x3."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ------------------------------------------------------------------------------------- the props
_BOX_QUADS = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
_AXIS_Y = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])      # a cylinder's axis (local z, top up) to +y


def prop_mesh(p: dict) -> tuple[np.ndarray, np.ndarray]:
    """A prop's triangles (n, 3, 3) and corner normals (n, 3, 3) in world coordinates; every
    triangle wound so that its face normal agrees with its corner normals."""
    shape, s = p.get("shape", "box"), np.array(p["size"], float)
    if shape == "cyl":
        r0, r1, hz = s[0], s[0] * p.get("taper", 1.0), s[2]
        n = 24 if max(r0, r1) > 0.03 else 12
        a = np.linspace(0, 2 * np.pi, n + 1)[:-1]
        ca, sa = np.cos(a), np.sin(a)
        bot, top = np.stack([r0 * ca, r0 * sa, -hz * np.ones(n)], 1), np.stack([r1 * ca, r1 * sa, hz * np.ones(n)], 1)
        sn = np.stack([ca, sa, np.full(n, (r0 - r1) / (2 * hz))], 1)
        sn /= np.linalg.norm(sn, axis=1, keepdims=True)
        j = (np.arange(n) + 1) % n
        i = np.arange(n)
        tri = [np.stack([bot[i], bot[j], top[j]], 1), np.stack([bot[i], top[j], top[i]], 1)]
        cn = [np.stack([sn[i], sn[j], sn[j]], 1), np.stack([sn[i], sn[j], sn[i]], 1)]
        cb, ct = np.array([0, 0, -hz]), np.array([0, 0, hz])
        tri.append(np.stack([np.broadcast_to(cb, (n, 3)), bot[j], bot[i]], 1))
        cn.append(np.broadcast_to([0, 0, -1.0], (n, 3, 3)))
        if r1 > 1e-6:
            tri.append(np.stack([np.broadcast_to(ct, (n, 3)), top[i], top[j]], 1))
            cn.append(np.broadcast_to([0, 0, 1.0], (n, 3, 3)))
        tri, cn = np.concatenate(tri), np.concatenate(cn)
    elif shape == "sphere":
        nl, nm = (8, 12) if s.max() < 0.05 else (10, 16)
        th = np.linspace(0, np.pi, nl + 1)
        ph = np.linspace(0, 2 * np.pi, nm + 1)
        T, PH = np.meshgrid(th, ph, indexing="ij")
        u = np.stack([np.sin(T) * np.cos(PH), np.sin(T) * np.sin(PH), np.cos(T)], -1)
        v = u * s
        nv = u / s
        nv /= np.linalg.norm(nv, axis=-1, keepdims=True)
        tri, cn = [], []
        for a in range(nl):
            for b in range(nm):
                q = [(a, b), (a + 1, b), (a + 1, b + 1), (a, b + 1)]
                for k0, k1, k2 in ((0, 1, 2), (0, 2, 3)):
                    tri.append([v[q[k0]], v[q[k1]], v[q[k2]]])
                    cn.append([nv[q[k0]], nv[q[k1]], nv[q[k2]]])
        tri, cn = np.array(tri), np.array(cn)
        area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        tri, cn = tri[area > 1e-12], cn[area > 1e-12]
    else:
        corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float) * s
        tri = np.array([[corners[q[0]], corners[q[k]], corners[q[k + 1]]] for q in _BOX_QUADS for k in (1, 2)])
        fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        fn /= np.linalg.norm(fn, axis=1, keepdims=True) + 1e-12
        fn *= np.sign(np.einsum("ij,ij->i", fn, tri.mean(1)))[:, None]       # outwards
        cn = np.repeat(fn[:, None], 3, 1)
    c, sn_ = math.cos(p.get("yaw", 0.0)), math.sin(p.get("yaw", 0.0))
    R = np.array([[c, -sn_, 0], [sn_, c, 0], [0, 0, 1.0]])
    if p.get("axis") == "y":
        R = R @ _AXIS_Y
    tri = tri @ R.T + np.array(p["pos"], float)
    cn = cn @ R.T
    fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    flip = np.einsum("ij,ij->i", fn, cn.sum(1)) < 0
    tri[flip] = tri[flip][:, [0, 2, 1]]
    cn[flip] = cn[flip][:, [0, 2, 1]]
    return tri, cn


def _hash(*k):
    h = np.zeros(np.broadcast(*k).shape)
    for i, x in enumerate(k):
        h = h + x * (127.1 + 184.7 * i)
    return np.modf(np.abs(np.sin(h) * 43758.5453))[0]


def floor_planks(x, y, dist):
    """The oak floor's colour at floor points (x, y), seen from `dist` (seams fade out far away)."""
    W, L = 0.19, 1.55
    row = np.floor(y / W)
    u = x + _hash(row) * L
    col = np.floor(u / L)
    h = _hash(row, col)
    base = np.array([0.70, 0.54, 0.37])
    c = base * (0.88 + 0.2 * h)[..., None] + (h - 0.5)[..., None] * np.array([0.03, 0.01, -0.02])
    grain = 1 + 0.035 * np.sin(u * 23 + h * 40 + 2.5 * np.sin(u * 3.1 + row * 1.7)) + 0.02 * np.sin(u * 71 + row * 5)
    c = c * grain[..., None]
    fu, fv = u - col * L, y - row * W
    seam = (np.minimum(fu, L - fu) < 0.0022) | (np.minimum(fv, W - fv) < 0.0016)
    fade = np.clip(1 - dist / 7.0, 0.15, 1)
    return c * (1 - 0.45 * (seam * fade))[..., None]


def _raster(sx, sy, z, w, h, zbuf, persp=True, want=True):
    """Z-buffer triangles (screen x, y and depth z per vertex, (N, 3) each) into zbuf (h * w, updated
    in place). Perspective: z is the camera depth and barycentrics are perspective-correct;
    otherwise depth is linear. Returns the winning triangle per pixel (-1: none) and its
    barycentrics (if want)."""
    x0, x1 = np.clip(np.floor(sx.min(1)), 0, w), np.clip(np.ceil(sx.max(1)), 0, w)
    y0, y1 = np.clip(np.floor(sy.min(1)), 0, h), np.clip(np.ceil(sy.max(1)), 0, h)
    ok = (x1 > x0) & (y1 > y0)
    size = np.maximum(x1 - x0, y1 - y0) + 1
    flat_t = np.full(h * w, -1, np.int64) if want else None
    flat_b = np.zeros((h * w, 3)) if want else None

    def blocks():
        """(triangle indices, X, Y): candidate pixel centres, at most ~3M per block."""
        lo = 0
        for k in (2, 4, 8, 16, 32, 64, 128, 256):
            sel = np.nonzero(ok & (size > lo) & (size <= k))[0]
            lo = k
            if not len(sel):
                continue
            step = max(1, 3_000_000 // (k * k))
            oy, ox = np.divmod(np.arange(k * k), k)
            for c0 in range(0, len(sel), step):
                s = sel[c0:c0 + step]
                yield s, x0[s, None] + ox + 0.5, y0[s, None] + oy + 0.5
        # big ones (up to the whole screen): one at a time, in bands of rows
        for i in np.nonzero(ok & (size > lo))[0]:
            bw = int(x1[i] - x0[i])
            band = max(1, 2_000_000 // bw)
            for ya in range(int(y0[i]), int(y1[i]), band):
                yb = min(int(y1[i]), ya + band)
                oy, ox = np.divmod(np.arange((yb - ya) * bw), bw)
                yield np.array([i]), (x0[i] + ox + 0.5)[None], (ya + oy + 0.5)[None]

    for s, X, Y in blocks():
        ax, ay, bx, by, qx, qy = sx[s, 0, None], sy[s, 0, None], sx[s, 1, None], sy[s, 1, None], sx[s, 2, None], sy[s, 2, None]
        area = (bx - ax) * (qy - ay) - (by - ay) * (qx - ax)
        good = np.abs(area) > 1e-9
        area = np.where(good, area, 1.0)
        w0 = ((bx - X) * (qy - Y) - (by - Y) * (qx - X)) / area
        w1 = ((qx - X) * (ay - Y) - (qy - Y) * (ax - X)) / area
        w2 = 1 - w0 - w1
        inside = (w0 >= 0) & (w1 >= 0) & (w2 >= 0) & good & (X >= 0) & (X < w) & (Y >= 0) & (Y < h)
        ti, pi = np.nonzero(inside)
        if not len(ti):
            continue
        st = s[ti]
        a0, a1, a2 = w0[ti, pi], w1[ti, pi], w2[ti, pi]
        if persp:
            depth = 1 / (a0 / z[st, 0] + a1 / z[st, 1] + a2 / z[st, 2])
        else:
            depth = a0 * z[st, 0] + a1 * z[st, 1] + a2 * z[st, 2]
        idx = (Y[ti, pi].astype(np.int64)) * w + X[ti, pi].astype(np.int64)
        order = np.lexsort((depth, idx))
        idx, depth = idx[order], depth[order]
        first = np.ones(len(idx), bool)
        first[1:] = idx[1:] != idx[:-1]
        sel = order[first]
        idx, depth = idx[first], depth[first]
        win = depth < zbuf[idx]
        zbuf[idx[win]] = depth[win]
        if want:
            sel = sel[win]
            bc = np.stack([a0[sel], a1[sel], a2[sel]], -1)
            if persp:   # perspective-correct barycentrics, for the normal and the position
                bc = bc / z[st[sel]] * depth[win][:, None]
            flat_t[idx[win]] = st[sel]
            flat_b[idx[win]] = bc
    return flat_t, flat_b


class Scene:
    def __init__(self, dest: Path):
        self.data = json.load(open(dest / "data.json"))
        raw = (dest / "robot.bin").read_bytes()
        nv = sum(m["v"][1] for m in self.data["meshes"])
        self.verts = np.frombuffer(raw, "<f4", nv * 3).reshape(-1, 3).astype(np.float64)
        self.faces = np.frombuffer(raw, "<u4", offset=nv * 12).reshape(-1, 3)
        self.poses = np.fromfile(dest / "poses.bin", "<f4").reshape(self.data["trace"]["n"], len(self.data["meshes"]) + 1, 7)
        self.colors = [mesh_color(m["body"]) for m in self.data["meshes"]]
        self.cnorm = np.concatenate([corner_normals(self.verts[m["v"][0]:m["v"][0] + m["v"][1]],
                                                    self.faces[m["f"][0]:m["f"][0] + m["f"][1]]) for m in self.data["meshes"]])
        lv = dest / "livery.bin"           # per-triangle paint (livery.py), else plain grey per link
        self.livery = np.fromfile(lv, np.uint8).reshape(-1, 3) / 255.0 if lv.exists() else None
        self.pelvis = next((k for k, m in enumerate(self.data["meshes"]) if m["body"] == "pelvis_link"), 0)
        # the props, as one triangle list with per-triangle colour, gloss, unlit, cut plane and flags
        tri, cn, col, gl, em, cut, strap, nosh = [], [], [], [], [], [], [], []
        cuts: list[tuple] = []
        for p in self.data["props"]:
            t, c = prop_mesh(p)
            n = len(t)
            g, e = MATS.get(p.get("mat", "matte"), MATS["matte"])
            k = -1
            if "cut" in p:
                key = tuple(p["cut"])
                if key not in cuts:
                    cuts.append(key)
                k = cuts.index(key)
            tri.append(t); cn.append(c); col.append(np.broadcast_to(np.array(p["rgba"][:3], float), (n, 3)))
            gl.append(np.full(n, g)); em.append(np.full(n, e)); cut.append(np.full(n, k))
            strap.append(np.full(n, bool(p.get("strap")))); nosh.append(np.full(n, bool(p.get("noshadow") or p.get("strap"))))
        self.ptri, self.pcn, self.pcol = np.concatenate(tri), np.concatenate(cn), np.concatenate(col)
        self.pgloss, self.pemit, self.pcut = np.concatenate(gl), np.concatenate(em), np.concatenate(cut)
        self.pstrap, self.pnoshadow = np.concatenate(strap), np.concatenate(nosh)
        self.cut_planes = np.array(cuts, float).reshape(-1, 4)
        self.room = self.data.get("room")
        if self.room:
            self._setup_room()

    # --- the room: the floor's ambient occlusion, the sun's shadow map of the furniture
    def _setup_room(self):
        r = self.room
        (self.x0, self.x1), (self.y0, self.y1), self.h = r["x"], r["y"], r["h"]
        self.sun = np.array(r["sun"]["dir"], float)
        self.sun /= np.linalg.norm(self.sun)
        self.sun_col = np.array(r["sun"].get("color", [1, 1, 1]), float)
        self.lamps = [(np.array(l["pos"], float), np.array(l["color"], float) * l["intensity"]) for l in r.get("lamps", [])]
        # floor AO, 2 cm texels: under the furniture, along the walls
        self.ao_cell = 0.02
        gx = np.arange(self.x0, self.x1 + 1e-9, self.ao_cell)
        gy = np.arange(self.y0, self.y1 + 1e-9, self.ao_cell)
        X, Y = np.meshgrid(gx, gy)
        ao = np.ones_like(X)
        for cx, cy, hx, hy, s in r.get("ao", []):
            d = np.hypot(np.maximum(np.abs(X - cx) - hx, 0), np.maximum(np.abs(Y - cy) - hy, 0))
            ao *= 1 - s * np.exp(-(d / 0.14) ** 2)
        for d in (X - self.x0, self.x1 - X, Y - self.y0, self.y1 - Y):
            ao *= 1 - 0.28 * np.exp(-d / 0.16)
        self.floor_ao = ao
        # the sun's shadow map: orthographic, over the whole room
        f = -self.sun
        right = np.cross(f, [0, 0, 1.0]); right /= np.linalg.norm(right)
        up = np.cross(right, f)
        t = r.get("wall", 0.12)
        corners = np.array([[x, y, z] for x in (self.x0 - t, self.x1 + t) for y in (self.y0 - t, self.y1 + t) for z in (0, self.h + t)])
        pu, pv = corners @ right, corners @ up
        self.sm_u0, self.sm_v1 = pu.min() - 0.05, pv.max() + 0.05
        du, dv = pu.max() + 0.05 - self.sm_u0, self.sm_v1 - (pv.min() - 0.05)
        self.sm_res = SHADOW_RES / max(du, dv)
        self.sm_w, self.sm_h = int(math.ceil(du * self.sm_res)), int(math.ceil(dv * self.sm_res))
        self.sm_axes = (right, up, f)
        self.sm_static = np.full(self.sm_w * self.sm_h, np.inf)
        cast = ~self.pnoshadow
        self._shadow_raster(self.ptri[cast], self.sm_static)

    def _shadow_raster(self, tri, zbuf):
        right, up, f = self.sm_axes
        sx = (tri @ right - self.sm_u0) * self.sm_res
        sy = (self.sm_v1 - tri @ up) * self.sm_res
        _raster(sx, sy, tri @ f, self.sm_w, self.sm_h, zbuf, persp=False, want=False)

    def shadow_map(self, robot_tri, strap_tri):
        zm = self.sm_static.copy()
        tri = np.concatenate([robot_tri, strap_tri]) if len(strap_tri) else robot_tri
        self._shadow_raster(tri, zm)
        return zm

    def sun_visibility(self, zm, P, n):
        """The fraction of the sun each point sees (0..1): bilinear-filtered shadow-map tests."""
        right, up, f = self.sm_axes
        Q = P + n * 0.012
        u = (Q @ right - self.sm_u0) * self.sm_res - 0.5
        v = (self.sm_v1 - Q @ up) * self.sm_res - 0.5
        d = Q @ f - 0.006
        i0, j0 = np.floor(u).astype(np.int64), np.floor(v).astype(np.int64)
        fu, fv = u - i0, v - j0
        lit = np.zeros(len(P))
        for di, dj, wt in ((0, 0, (1 - fu) * (1 - fv)), (1, 0, fu * (1 - fv)), (0, 1, (1 - fu) * fv), (1, 1, fu * fv)):
            ii, jj = np.clip(i0 + di, 0, self.sm_w - 1), np.clip(j0 + dj, 0, self.sm_h - 1)
            lit += wt * (d <= zm[jj * self.sm_w + ii])
        return lit

    def room_ao(self, P, n):
        """Ambient occlusion near the floor, the walls and the ceiling (not from a surface's own plane)."""
        ao = np.ones(len(P))
        for d, axis, sgn, s, r in ((P[:, 2], 2, 1, 0.32, 0.14), (self.h - P[:, 2], 2, -1, 0.22, 0.2),
                                   (P[:, 0] - self.x0, 0, 1, 0.2, 0.18), (self.x1 - P[:, 0], 0, -1, 0.2, 0.18),
                                   (P[:, 1] - self.y0, 1, 1, 0.2, 0.18), (self.y1 - P[:, 1], 1, -1, 0.2, 0.18)):
            wgt = 1 - np.abs(n[:, axis])
            ao *= 1 - s * wgt * np.exp(-np.maximum(d, 0) / r)
        return ao

    def floor_ao_at(self, x, y):
        gx, gy = (x - self.x0) / self.ao_cell, (y - self.y0) / self.ao_cell
        i0 = np.clip(np.floor(gx).astype(np.int64), 0, self.floor_ao.shape[1] - 2)
        j0 = np.clip(np.floor(gy).astype(np.int64), 0, self.floor_ao.shape[0] - 2)
        fx, fy = np.clip(gx - i0, 0, 1), np.clip(gy - j0, 0, 1)
        a = self.floor_ao
        return (a[j0, i0] * (1 - fx) * (1 - fy) + a[j0, i0 + 1] * fx * (1 - fy) + a[j0 + 1, i0] * (1 - fx) * fy + a[j0 + 1, i0 + 1] * fx * fy)

    # --- the trace
    def frame(self, t: float) -> int:
        tr = self.data["trace"]
        return int(np.clip(round((t - tr["t0"]) / tr["dt"]), 0, tr["n"] - 1))

    def pinned(self, t: float) -> bool:
        pu = self.data["trace"]["pinned_until"]
        return pu is None or t < pu

    def triangles(self, t: float, eye=None):
        """All triangles in world coordinates (N, 3, 3), their colours (N, 3), gloss (N,), unlit (N,)
        and corner normals (N, 3, 3; the robot's smooth); the robot's come first (nrobot of them).
        Props cut away for a camera at `eye` are left out."""
        f = self.frame(t)
        tri, col, cns = [], [], []
        for i, m in enumerate(self.data["meshes"]):
            p = self.poses[f, i]
            R = quat_mat(p[3:7])
            v0, nvv = m["v"]
            f0, nf = m["f"]
            v = self.verts[v0:v0 + nvv] @ R.T + p[:3]
            tri.append(v[self.faces[f0:f0 + nf]])
            cns.append(self.cnorm[f0:f0 + nf] @ R.T)
            col.append(self.livery[f0:f0 + nf] if self.livery is not None else np.broadcast_to(self.colors[i], (nf, 3)))
        nrobot = sum(len(x) for x in tri)
        keep = np.ones(len(self.ptri), bool)
        if not self.pinned(t):
            keep &= ~self.pstrap
        if eye is not None and len(self.cut_planes):
            vis = self.cut_planes[:, :3] @ np.asarray(eye, float) > self.cut_planes[:, 3]
            keep &= (self.pcut < 0) | vis[np.maximum(self.pcut, 0)]
        tri.append(self.ptri[keep]); col.append(self.pcol[keep]); cns.append(self.pcn[keep])
        tri, col, cns = np.concatenate(tri), np.concatenate(col), np.concatenate(cns)
        gloss = np.zeros(len(tri))
        if self.livery is not None:
            gloss[:nrobot] = 1.0               # the painted shells are glossy
        gloss[nrobot:] = self.pgloss[keep]
        emit = np.zeros(len(tri), bool)
        emit[nrobot:] = self.pemit[keep]
        return tri, col, gloss, emit, cns, nrobot

    def head_camera(self, t: float):
        p = self.poses[self.frame(t), -1]
        return p[:3].astype(np.float64), quat_mat(p[3:7]), self.data["head_camera"]["fovy"]

    def pelvis_xy(self, t: float):
        return self.poses[self.frame(t), self.pelvis, :2].astype(np.float64)

    def pelvis_yaw(self, t: float) -> float:
        x, y, z, w = self.poses[self.frame(t), self.pelvis, 3:7].astype(np.float64)
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def look_at(eye, target, up=(0, 0, 1)):
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    z = eye - target; z /= np.linalg.norm(z)
    x = np.cross(up, z); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return eye, np.column_stack([x, y, z])


def _shade(scene: Scene, P, n, v, albedo, gloss, ao, zm):
    """Indoor light at points P (normals n, towards-eye v): ambient from above, darkened by ao; the
    sun where the shadow map lets it in; the lamps; the sun's and the ceiling's glossy highlights."""
    nz = n[:, 2]
    light = ((0.40 + 0.12 * nz) * ao)[:, None] * np.array([1.0, 0.98, 0.95])
    ndl = n @ scene.sun
    vis = np.zeros(len(P))
    lit = ndl > 0
    if lit.any():
        vis[lit] = scene.sun_visibility(zm, P[lit], n[lit])
    light += (0.95 * np.clip(ndl, 0, 1) * vis)[:, None] * scene.sun_col
    for q, c in scene.lamps:
        d = q - P
        d2 = np.einsum("ij,ij->i", d, d)
        lam = np.clip(np.einsum("ij,ij->i", n, d) / np.sqrt(d2 + 1e-9), 0, 1) / (d2 + 0.35)
        light += (0.045 * lam)[:, None] * c
    light += (0.08 * np.clip(np.einsum("ij,ij->i", n, v), 0, 1))[:, None]
    out = albedo * light
    hv = scene.sun + v
    hv /= np.linalg.norm(hv, axis=1, keepdims=True) + 1e-12
    hu = np.array([0, 0, 1.0]) + v
    hu /= np.linalg.norm(hu, axis=1, keepdims=True) + 1e-12
    spec = (0.6 * np.clip(np.einsum("ij,ij->i", n, hv), 0, 1) ** 48 * vis
            + 0.16 * np.clip(np.einsum("ij,ij->i", n, hu), 0, 1) ** 20 * ao + 0.05 * np.clip(nz, 0, 1))
    return out + (gloss * spec)[:, None] * np.array([1.0, 0.97, 0.92])


def render(scene: Scene, t: float, eye, R, fovy: float, W: int, H: int, ss: int = 2) -> np.ndarray:
    """RGB uint8 (H, W, 3). R's columns: camera x (right), y (up), z (back) in world."""
    w, h = W * ss, H * ss
    th = np.tan(np.radians(fovy) / 2); asp = w / h
    eye = np.asarray(eye, float)
    room = scene.room is not None
    # floor and sky, per pixel
    px = (np.arange(w) + 0.5) / w * 2 - 1
    py = 1 - (np.arange(h) + 0.5) / h * 2
    dx, dy = np.meshgrid(px * th * asp, py * th)
    dirs = (dx[..., None] * R[:, 0] + dy[..., None] * R[:, 1] - R[:, 2]).reshape(-1, 3)
    sky = SKY_BOT + (SKY_TOP - SKY_BOT) * np.clip(dirs[:, 2] / np.linalg.norm(dirs, axis=-1) * 3, 0, 1)[:, None]
    down = dirs[:, 2] < -1e-6
    tt = np.where(down, -eye[2] / np.where(down, dirs[:, 2], -1), np.inf)
    flat_z = tt.copy()       # tt is the depth along -z (dirs have unit z component)

    tri, col, gloss, emit, cn, nrobot = scene.triangles(t, eye if room else None)
    zm = None
    if room:
        strap = scene.ptri[scene.pstrap] if scene.pinned(t) else np.zeros((0, 3, 3))
        zm = scene.shadow_map(tri[:nrobot], strap)
    # corner normals face the viewer (two-sided); shading happens per pixel after the z-buffer
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    sgn = np.sign(np.einsum("ij,ij->i", n, eye - tri.mean(1)))
    cn = cn / (np.linalg.norm(cn, axis=2, keepdims=True) + 1e-12) * sgn[:, None, None]
    n *= sgn[:, None]
    # to camera space; a triangle partly behind the near plane is clipped to it (one or two pieces,
    # shaded with the face normal)
    rel = tri - eye
    cam = np.stack([rel @ R[:, 0], rel @ R[:, 1], -(rel @ R[:, 2])], -1)       # (N, 3 vertices, xyz)
    front = cam[..., 2] > NEAR
    part = np.nonzero(front.any(1) & ~front.all(1))[0]
    keep = front.all(1)
    extra, src = [], []
    for i in part:
        for piece in _clip_near(cam[i]):
            extra.append(piece); src.append(i)
    src = np.concatenate([np.nonzero(keep)[0], np.array(src, int)])
    cn = np.concatenate([cn[keep], np.repeat(n[src[keep.sum():], None], 3, 1)])
    cam = np.concatenate([cam[keep], np.array(extra).reshape(-1, 3, 3)])
    col, gloss, emit = col[src], gloss[src], emit[src]
    world = eye + cam[..., 0, None] * R[:, 0] + cam[..., 1, None] * R[:, 1] - cam[..., 2, None] * R[:, 2]
    cx, cy, cz = cam[..., 0], cam[..., 1], cam[..., 2]
    sx = (cx / (cz * th * asp) + 1) / 2 * w
    sy = (1 - cy / (cz * th)) / 2 * h
    flat_t, flat_b = _raster(sx, sy, cz, w, h, flat_z)

    img = np.empty((h * w, 3))
    # the floor where no triangle is nearer
    fl = np.nonzero(down & (flat_t < 0))[0]
    sky_px = np.nonzero(~down & (flat_t < 0))[0]
    img[sky_px] = sky[sky_px]
    pxy, yaw = scene.pelvis_xy(t), scene.pelvis_yaw(t)
    cyw, syw = math.cos(yaw), math.sin(yaw)
    for c0 in range(0, len(fl), CHUNK):
        ix = fl[c0:c0 + CHUNK]
        hit = eye + tt[ix, None] * dirs[ix]
        lx = cyw * (hit[:, 0] - pxy[0]) + syw * (hit[:, 1] - pxy[1])
        ly = -syw * (hit[:, 0] - pxy[0]) + cyw * (hit[:, 1] - pxy[1])
        blob = 1 - 0.5 * np.exp(-((lx - 0.03) ** 2 + (ly / 1.4) ** 2) / 0.035)     # the robot's soft contact shadow
        if room:
            inside = (hit[:, 0] > scene.x0) & (hit[:, 0] < scene.x1) & (hit[:, 1] > scene.y0) & (hit[:, 1] < scene.y1)
            alb = np.where(inside[:, None], floor_planks(hit[:, 0], hit[:, 1], tt[ix] * np.linalg.norm(dirs[ix], axis=1)), [0.13, 0.13, 0.14])
            ao = np.where(inside, scene.floor_ao_at(hit[:, 0], hit[:, 1]), 1.0) * blob
            nn = np.broadcast_to([0, 0, 1.0], hit.shape)
            vv = eye - hit
            vv /= np.linalg.norm(vv, axis=1, keepdims=True)
            img[ix] = _shade(scene, hit, nn, vv, alb, np.where(inside, 0.12, 0.0), ao, zm)
        else:
            with np.errstate(invalid="ignore"):
                chk = ((np.floor(hit[:, 0] / 0.5) + np.floor(hit[:, 1] / 0.5)) % 2 == 0)
            img[ix] = np.where(chk[:, None], [0.40, 0.42, 0.45], [0.33, 0.35, 0.38]) * blob[:, None]
    # the triangles: two-sided Lambert, normals and positions from perspective-correct barycentrics
    px_all = np.nonzero(flat_t >= 0)[0]
    for c0 in range(0, len(px_all), CHUNK):
        px_ = px_all[c0:c0 + CHUNK]
        tt_, bb = flat_t[px_], flat_b[px_]
        nn = np.einsum("pk,pkj->pj", bb, cn[tt_])
        nn /= np.linalg.norm(nn, axis=1, keepdims=True) + 1e-12
        P = np.einsum("pk,pkj->pj", bb, world[tt_])
        vv = eye - P
        vv /= np.linalg.norm(vv, axis=1, keepdims=True) + 1e-12
        if room:
            ao = scene.room_ao(P, nn)
            out = _shade(scene, P, nn, vv, col[tt_], gloss[tt_], ao, zm)
            e = emit[tt_]
            out[e] = col[tt_][e]
        else:
            shade = col[tt_] * (0.28 + 0.58 * np.clip(nn @ SUN, 0, 1) + 0.18 * np.clip(np.einsum("ij,ij->i", nn, vv), 0, 1))[:, None]
            hv = SUN + vv
            hv /= np.linalg.norm(hv, axis=1, keepdims=True) + 1e-12
            spec = 0.55 * np.clip(np.einsum("ij,ij->i", nn, hv), 0, 1) ** 40 + 0.07 * np.clip(nn[:, 2], 0, 1)
            out = shade + (gloss[tt_] * spec)[:, None] * np.array([1.0, 0.97, 0.92])
            out[emit[tt_]] = col[tt_][emit[tt_]]
        img[px_] = out
    img = np.maximum(img, 0)
    if not room:
        img = np.minimum(img, 1)
        fog = np.clip((flat_z - FOG[0]) / (FOG[1] - FOG[0]), 0, 1)[:, None]
        img = img * (1 - fog) + SKY_BOT * fog
    else:
        k = 0.75                                            # a soft shoulder for the sunlit patches
        img = np.where(img < k, img, k + (1 - k) * (1 - np.exp(-(img - k) / (1 - k))))
    img = np.clip(img, 0, 1) ** (1 / 1.15)
    out = (img.reshape(h, w, 3) * 255).astype(np.uint8)
    if ss > 1:
        out = out.reshape(H, ss, W, ss, 3).mean((1, 3)).astype(np.uint8)
    return out


def third_person(scene: Scene, t: float, az=-118.0, el=12.0, dist=3.5, target=(0.9, 0.0, 0.8)):
    """An orbit camera around `target`: azimuth from +x (degrees, the robot faces +x), elevation."""
    a, e = np.radians(az), np.radians(el)
    tgt = np.array(target, float)
    tgt[:2] += scene.pelvis_xy(t)
    eye = tgt + dist * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    return look_at(eye, tgt)


def main() -> None:
    from PIL import Image
    ap = argparse.ArgumentParser()
    ap.add_argument("dest", type=Path)
    ap.add_argument("--t", type=float, default=5.0)
    ap.add_argument("--out", type=Path, default=None, help="PNG prefix (default DEST/frame)")
    a = ap.parse_args()
    sc = Scene(a.dest)
    pre = a.out or a.dest / "frame"
    eye, R = third_person(sc, a.t)
    Image.fromarray(render(sc, a.t, eye, R, 40, 1280, 720)).save(f"{pre}-third.png")
    eye, R, fovy = sc.head_camera(a.t)
    Image.fromarray(render(sc, a.t, eye, R, fovy, 640, 360)).save(f"{pre}-head.png")
    print(f"{pre}-third.png {pre}-head.png")


if __name__ == "__main__":
    main()
