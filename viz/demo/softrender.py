"""A small CPU rasterizer for the demo's pictures: the robot (the meshes and poses build.py wrote),
the props, the checker floor. No GPU or window system (MuJoCo's offscreen renderer needs a
CoreGraphics connection on macOS, which sandboxes and SSH sessions lack).

    uv run --project bridge --with pillow python viz/demo/softrender.py DEST [--t 5.0] [--out frame.png]

renders the third-person view and the head camera at virtual time t into PNGs (a check of the
data the page draws). render.py uses it for the videos.

The z-buffer is filled per triangle size class: every triangle of at most k x k pixels tests its
k x k candidate pixels at once (numpy), k = 2, 4, 8, ...; flat shading, one sun, ambient, fog.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

SKY_TOP, SKY_BOT = np.array([0.075, 0.086, 0.106]), np.array([0.16, 0.18, 0.21])
SUN = np.array([0.45, -0.55, 0.85]) / np.linalg.norm([0.45, -0.55, 0.85])
FOG = (9.0, 26.0)
NEAR = 0.05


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
        self.box_tris = {}
        for p in self.data["props"]:
            c = np.array(p["pos"]); s = np.array(p["size"])
            corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * s + c
            quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
            tris = np.array([[corners[a], corners[b], corners[c2]] for q in quads for a, b, c2 in ((q[0], q[1], q[2]), (q[0], q[2], q[3]))])
            self.box_tris[p["name"]] = (tris, np.array(p["rgba"][:3]), p.get("strap", False))

    def frame(self, t: float) -> int:
        tr = self.data["trace"]
        return int(np.clip(round((t - tr["t0"]) / tr["dt"]), 0, tr["n"] - 1))

    def pinned(self, t: float) -> bool:
        pu = self.data["trace"]["pinned_until"]
        return pu is None or t < pu

    def triangles(self, t: float):
        """All triangles in world coordinates (N, 3, 3), their colours (N, 3), gloss (N,) and corner
        normals (N, 3, 3; the robot's smooth, the props' flat)."""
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
        pinned = self.pinned(t)
        nrobot = sum(len(x) for x in tri)
        for tris, c, strap in self.box_tris.values():
            if strap and not pinned:
                continue
            tri.append(tris)
            col.append(np.broadcast_to(c, (len(tris), 3)))
            fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
            cns.append(np.repeat(fn[:, None], 3, 1))
        tri, col, cns = np.concatenate(tri), np.concatenate(col), np.concatenate(cns)
        gloss = np.zeros(len(tri))
        if self.livery is not None:
            gloss[:nrobot] = 1.0               # the painted shells are glossy
        return tri, col, gloss, cns

    def head_camera(self, t: float):
        p = self.poses[self.frame(t), -1]
        return p[:3].astype(np.float64), quat_mat(p[3:7]), self.data["head_camera"]["fovy"]

    def pelvis_xy(self, t: float):
        i = next((k for k, m in enumerate(self.data["meshes"]) if m["body"] == "pelvis_link"), 0)
        return self.poses[self.frame(t), i, :2].astype(np.float64)


def look_at(eye, target, up=(0, 0, 1)):
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    z = eye - target; z /= np.linalg.norm(z)
    x = np.cross(up, z); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return eye, np.column_stack([x, y, z])


def render(scene: Scene, t: float, eye, R, fovy: float, W: int, H: int, ss: int = 2) -> np.ndarray:
    """RGB uint8 (H, W, 3). R's columns: camera x (right), y (up), z (back) in world."""
    w, h = W * ss, H * ss
    th = np.tan(np.radians(fovy) / 2); asp = w / h
    # floor and sky, per pixel
    px = (np.arange(w) + 0.5) / w * 2 - 1
    py = 1 - (np.arange(h) + 0.5) / h * 2
    dx, dy = np.meshgrid(px * th * asp, py * th)
    dirs = dx[..., None] * R[:, 0] + dy[..., None] * R[:, 1] - R[:, 2]
    zbuf = np.full((h, w), np.inf)
    sky = SKY_BOT + (SKY_TOP - SKY_BOT) * np.clip(dirs[..., 2] / np.linalg.norm(dirs, axis=-1) * 3, 0, 1)[..., None]
    img = sky.copy()
    down = dirs[..., 2] < -1e-6
    tt = np.where(down, -eye[2] / np.where(down, dirs[..., 2], -1), np.inf)
    hit = eye + tt[..., None] * dirs
    with np.errstate(invalid="ignore"):
        chk = ((np.floor(hit[..., 0] / 0.5) + np.floor(hit[..., 1] / 0.5)) % 2 == 0)
    fl = np.where(chk[..., None], [0.40, 0.42, 0.45], [0.33, 0.35, 0.38])
    pxy = scene.pelvis_xy(t)
    r2 = (hit[..., 0] - pxy[0] - 0.03) ** 2 + ((hit[..., 1] - pxy[1]) / 1.4) ** 2
    fl = fl * (1 - 0.55 * np.exp(-r2 / 0.035))[..., None]          # a soft contact shadow
    img = np.where(down[..., None], fl, img)
    zbuf = np.where(down, tt, np.inf)       # tt is the depth along -z (dirs have unit z component)

    tri, col, gloss, cn = scene.triangles(t)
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
    col, gloss = col[src], gloss[src]
    world = eye + cam[..., 0, None] * R[:, 0] + cam[..., 1, None] * R[:, 1] - cam[..., 2, None] * R[:, 2]
    cx, cy, cz = cam[..., 0], cam[..., 1], cam[..., 2]
    sx = (cx / (cz * th * asp) + 1) / 2 * w
    sy = (1 - cy / (cz * th)) / 2 * h
    # the bounding box, clamped to the screen (a big triangle near the camera reaches far off it)
    x0, x1 = np.clip(np.floor(sx.min(1)), 0, w), np.clip(np.ceil(sx.max(1)), 0, w)
    y0, y1 = np.clip(np.floor(sy.min(1)), 0, h), np.clip(np.ceil(sy.max(1)), 0, h)
    ok = (x1 > x0) & (y1 > y0)
    size = np.maximum(x1 - x0, y1 - y0) + 1
    flat_z = zbuf.reshape(-1); flat_img = img.reshape(-1, 3)
    flat_t = np.full(h * w, -1, np.int64); flat_b = np.zeros((h * w, 3))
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
        iz = w0 / cz[s, 0, None] + w1 / cz[s, 1, None] + w2 / cz[s, 2, None]
        ti, pi = np.nonzero(inside)
        if not len(ti):
            continue
        depth = 1 / iz[ti, pi]
        idx = (Y[ti, pi].astype(np.int64)) * w + X[ti, pi].astype(np.int64)
        # perspective-correct barycentrics, for the normal and the position
        bc = np.stack([w0[ti, pi] / cz[s[ti], 0], w1[ti, pi] / cz[s[ti], 1], w2[ti, pi] / cz[s[ti], 2]], -1) * depth[:, None]
        order = np.lexsort((depth, idx))
        idx, depth, tri_i, bc = idx[order], depth[order], s[ti[order]], bc[order]
        first = np.ones(len(idx), bool); first[1:] = idx[1:] != idx[:-1]
        idx, depth, tri_i, bc = idx[first], depth[first], tri_i[first], bc[first]
        win = depth < flat_z[idx]
        flat_z[idx[win]] = depth[win]
        flat_t[idx[win]] = tri_i[win]
        flat_b[idx[win]] = bc[win]
    # shading per pixel: two-sided Lambert, one sun, ambient; glossy paint adds a Blinn-Phong sun
    # highlight and a soft sky reflection from above
    px_ = np.nonzero(flat_t >= 0)[0]
    tt_, bb = flat_t[px_], flat_b[px_]
    nn = np.einsum("pk,pkj->pj", bb, cn[tt_])
    nn /= np.linalg.norm(nn, axis=1, keepdims=True) + 1e-12
    vv = eye - np.einsum("pk,pkj->pj", bb, world[tt_])
    vv /= np.linalg.norm(vv, axis=1, keepdims=True) + 1e-12
    shade = col[tt_] * (0.28 + 0.58 * np.clip(nn @ SUN, 0, 1) + 0.18 * np.clip(np.einsum("ij,ij->i", nn, vv), 0, 1))[:, None]
    hv = SUN + vv
    hv /= np.linalg.norm(hv, axis=1, keepdims=True) + 1e-12
    spec = 0.55 * np.clip(np.einsum("ij,ij->i", nn, hv), 0, 1) ** 40 + 0.07 * np.clip(nn[:, 2], 0, 1)
    flat_img[px_] = np.clip(shade + (gloss[tt_] * spec)[:, None] * np.array([1.0, 0.97, 0.92]), 0, 1)
    img = flat_img.reshape(h, w, 3)
    zb = flat_z.reshape(h, w)
    fog = np.clip((zb - FOG[0]) / (FOG[1] - FOG[0]), 0, 1)[..., None]
    img = img * (1 - fog) + SKY_BOT * fog
    img = np.clip(img, 0, 1) ** (1 / 1.15)
    out = (img * 255).astype(np.uint8)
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
