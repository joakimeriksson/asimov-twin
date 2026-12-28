"""Build the systems-view demo's data from a recorded run (the page: viz/demo/index.html).

    uv run --project bridge python viz/demo/build.py RUN_OUT DEST [--moments FILE.json] [--title TEXT]

RUN_OUT is a run's output directory: RUN_OUT/run/ is the lock-step kernel's run directory
(events.ndjson, result.json), and RUN_OUT holds the world's trace.csv and summary.json (as
scripts/run-both-lockstep.sh writes them). DEST gets everything the page needs:

- index.html (a copy of viz/demo/index.html);
- data.json: run facts, both consoles with the virtual time of every line, traffic per wire per
  100 ms, the motor command state per 100 ms, key moments, pelvis height, the props, the room
  (floor, sun, lamps) and the head camera of the render scene (viz/demo/scene.py), the mesh table;
- robot.bin: the model's visual meshes, simplified (float32 vertices, then uint32 triangles);
- livery.bin: one sRGB colour per robot.bin triangle, the orange Asimov 1 look (livery.py);
- poses.bin: per trace row (100 Hz), every visual mesh's world pose and the head camera's
  (float32 x, y, z, qx, qy, qz, qw), forward kinematics of the trace on the render model.

Key moments come from console lines (the patterns below), the first Ethernet frame, the first
motor command and the gantry release (summary.json). --moments adds patterns from a JSON list of
{"regex", "label", "node" (optional), "mode" (optional: the robot mode this line switches to),
"all" (optional: every match, not only the first), "key" (optional: highlight it)}; "{1}", "{2}" in label or mode are the
regex's groups, "{node}" the node's name.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import shutil
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE))
from bridge.robot import MOTORS  # noqa: E402
from scene import HEAD_CAMERA, build_model, props, room  # noqa: E402

BIN_NS = 100_000_000          # traffic and mode bins: 100 ms
LINE_MAX = 180                # console lines are cut here (a pasted script can be kilobytes)
ANSI = re.compile(r"\x1b[P\]_^][^\x07\x1b]*(?:\x07|\x1b\\)?|\x1b\[[0-9;?]*[ -/]*[@-~]|\x1b[()][A-Za-z0-9]|\x1b[=>78]|[\x00-\x08\x0b-\x1f\x7f]")

# console patterns for key moments (generic: Linux, and the markers of this repository's scripts)
MOMENTS = [
    {"regex": r"Booting Linux on physical CPU", "label": "{node}: Linux boots"},
    {"regex": r"\bLink is Up\b", "label": "{node}: Ethernet link up"},
    {"regex": r"^(\S+)# ", "label": "{node}: shell prompt"},
    {"regex": r"\blogin: ?$", "label": "{node}: login prompt"},
    {"regex": r"^NET_UP", "label": "{node}: eth0 up"},
    {"regex": r"^BUSES_(\d+)", "label": "{node}: {1} CAN buses up"},
    {"regex": r"^PING_RC_0", "label": "{node}: ping CM5 OK"},
    {"regex": r"^TCP_REPLY_(\S+?)_rc0", "label": "{node}: TCP reply {1}"},
    {"regex": r"^PING2_RC_0", "label": "{node}: ping again, standing"},
    {"regex": r"^STANDSTILL_DONE", "label": "{node}: controller done"},
    {"regex": r"reboot: Power down", "label": "{node}: powers off"},
    # the Microduck (scripts/duck-console.txt, Pollen's robotctl endurance)
    {"regex": r"^Welcome to microduck OS", "label": "{node}: Pollen's OS starts"},
    {"regex": r"^DUCK_READY", "label": "{node}: robotd healthy"},
    {"regex": r"\] enable: \{\"accepted\":true", "label": "{node}: stands up"},
    {"regex": r"\] activity: walk", "label": "{node}: walks"},
]


def decimate(v: np.ndarray, f: np.ndarray, cell: float) -> tuple[np.ndarray, np.ndarray]:
    """Vertex clustering: merge the vertices in each `cell`-sized cube, drop collapsed triangles."""
    key = np.floor(v / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    n = inv.max() + 1
    nv = np.zeros((n, 3))
    np.add.at(nv, inv, v)
    nv /= np.bincount(inv)[:, None]
    nf = inv[f]
    nf = nf[(nf[:, 0] != nf[:, 1]) & (nf[:, 1] != nf[:, 2]) & (nf[:, 0] != nf[:, 2])]
    _, keep = np.unique(np.sort(nf, axis=1), axis=0, return_index=True)
    return nv.astype(np.float32), nf[np.sort(keep)].astype(np.uint32)


DUCK = "duck/"   # bridge.duck's prefix: the Microduck's bodies, joints and camera in the model


def rgba_of(model: mujoco.MjModel, g: int) -> list[float]:
    """A geom's colour: its material's, else its own."""
    mat = model.geom_matid[g]
    return [round(float(x), 4) for x in (model.mat_rgba[mat] if mat >= 0 else model.geom_rgba[g])]


def meshes(model: mujoco.MjModel, cell: float):
    """The visual mesh geoms (group 2): their ids, names and simplified meshes in the geom frame."""
    out = []
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or model.geom_group[g] != 2:
            continue
        mi = model.geom_dataid[g]
        va, vn = model.mesh_vertadr[mi], model.mesh_vertnum[mi]
        fa, fn = model.mesh_faceadr[mi], model.mesh_facenum[mi]
        v, f = decimate(model.mesh_vert[va:va + vn].astype(np.float64), model.mesh_face[fa:fa + fn], cell)
        body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[g])
        out.append((g, body, v, f))
    return out


def trace_rows(path: Path):
    with open(path) as fh:
        r = csv.DictReader(fh)
        for row in r:
            yield row


def duck_rows(path: Path | None):
    """bridge.duck's trace (duck-trace.csv) by t_ns: its columns are the duck's joints, the trunk's
    free joint as seven (trunk_base_freejoint.0 .. .6)."""
    if path is None or not path.exists():
        return {}
    return {int(r["t_ns"]): r for r in trace_rows(path)}


def poses(model: mujoco.MjModel, trace: Path, geoms: list[int], duck_trace: Path | None = None):
    """FK of every trace row: per row the geoms' and the head camera's world pose, and the facts.
    With the duck in the model, its joints come from `duck_trace`'s row of the same t_ns (the last
    one before it, when the two traces do not line up)."""
    data = mujoco.MjData(model)
    cols = []
    free = None
    ducks = duck_rows(duck_trace)
    duck_times = sorted(ducks)
    duck_cols = []
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
        if name.startswith(DUCK):
            n = 7 if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE else 4 if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_BALL else 1
            short = name.removeprefix(DUCK)
            duck_cols += [(model.jnt_qposadr[j] + k, short if n == 1 else f"{short}.{k}") for k in range(n)]
            continue
        if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
            free = model.jnt_qposadr[j]
        else:
            cols.append((model.jnt_qposadr[j], f"{name.removesuffix('_joint')}.q"))
    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
    base = ["base_x", "base_y", "base_z", "base_qw", "base_qx", "base_qy", "base_qz"]
    out, t, z, pinned = [], [], [], []
    q4 = np.zeros(4)
    for r in trace_rows(trace):
        q = model.qpos0.copy()
        q[free:free + 7] = [float(r[c]) for c in base]
        for adr, c in cols:
            if c in r:
                q[adr] = float(r[c])
        if duck_times:
            import bisect
            k = bisect.bisect_right(duck_times, int(r["t_ns"])) - 1
            dr = ducks[duck_times[max(k, 0)]]
            for adr, c in duck_cols:
                if c in dr:
                    q[adr] = float(dr[c])
        data.qpos[:] = q
        mujoco.mj_kinematics(model, data)
        mujoco.mj_camlight(model, data)
        row = np.zeros((len(geoms) + 1, 7), np.float32)
        for i, g in enumerate(geoms):
            mujoco.mju_mat2Quat(q4, data.geom_xmat[g])
            row[i] = [*data.geom_xpos[g], q4[1], q4[2], q4[3], q4[0]]
        mujoco.mju_mat2Quat(q4, data.cam_xmat[cam])
        row[-1] = [*data.cam_xpos[cam], q4[1], q4[2], q4[3], q4[0]]
        out.append(row)
        t.append(int(r["t_ns"]))
        z.append(float(r["base_z"]))
        pinned.append(r.get("pinned") in ("1", "True", "true"))
    return np.stack(out), t, z, pinned


class Console:
    """A node's console from its serial bytes: lines with the virtual time of their first byte,
    and the times at which a line that arrived in pieces (a prompt, then the command typed) grew."""

    def __init__(self):
        self.lines: list[list] = []    # [t_s, text, [[t_s, visible_len], ...]]
        self.cur, self.t0, self.tl, self.cuts = "", None, 0, []

    def feed(self, t_ns: int, text: str):
        for part in re.split(r"(\n)", text.replace("\r", "")):
            if part == "\n":
                self.end()
            elif part:
                if self.t0 is None:
                    self.t0 = t_ns
                elif t_ns - self.tl > 20_000_000:
                    self.cuts.append([t_ns, len(ANSI.sub("", self.cur))])
                self.cur += part
                self.tl = t_ns

    def end(self):
        if self.t0 is None:
            return
        s = ANSI.sub("", self.cur)
        if len(s) > LINE_MAX:
            s = s[:LINE_MAX - 1] + "…"
        cuts = [[round(t / 1e9, 4), min(n, len(s))] for t, n in self.cuts]
        self.lines.append([round(self.t0 / 1e9, 4), s] + ([cuts] if cuts else []))
        self.cur, self.t0, self.tl, self.cuts = "", None, 0, []


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run_out", type=Path)
    ap.add_argument("dest", type=Path)
    ap.add_argument("--moments", type=Path, help="extra key-moment patterns (JSON list)")
    ap.add_argument("--title", default="ASIMOV 1 · two emulated computers + MuJoCo, one virtual clock")
    ap.add_argument("--three", type=Path, help="a local three.js package (its build/, examples/jsm/controls/ and examples/jsm/environments/) to copy next to the page; else the page loads it from cdn.jsdelivr.net")
    ap.add_argument("--duck-sim", help="the duck-sim checkout, for a run with the Microduck (default $DUCK_SIM, else ../duck-sim)")
    ap.add_argument("--cell", type=float, default=0.0008, help="mesh simplification cell, m (default 0.8 mm: fine enough for smooth shading)")
    a = ap.parse_args()
    run_dir = a.run_out / "run"
    summary = json.load(open(a.run_out / "summary.json"))
    result = json.load(open(run_dir / "result.json"))
    a.dest.mkdir(parents=True, exist_ok=True)
    patterns = MOMENTS + (json.load(open(a.moments)) if a.moments else [])
    for p in patterns:
        p["re"] = re.compile(p["regex"])

    # --- the events: consoles, traffic, motor commands
    names: dict = {}
    consoles: dict[str, Console] = {}
    logs: dict[str, list] = {}
    counts: dict[str, dict[str, dict[int, int]]] = {}      # port -> sender -> bin -> frames
    eth_bytes: dict[str, dict[int, int]] = {}
    sig: dict[str, dict[int, int]] = {}
    gains: dict[int, int] = {}                              # bin -> 0 zero torque, 1 damping, 2 hold
    leg_ids = {m.can_id for m in MOTORS}
    first = {}
    t_last = 0
    with open(run_dir / "events.ndjson") as fh:
        for line in fh:
            e = json.loads(line)
            ty, t = e.get("type"), e.get("t", 0)
            if ty == "mote_added":
                names[e["node"]] = e["name"]
                continue
            node = names.get(e.get("node"), str(e.get("node")))
            b = t // BIN_NS
            if ty == "serial" and e.get("port", "console") != "console":   # a bus (the duck's servos)
                c = counts.setdefault(e["port"], {}).setdefault(node, {})
                c[b] = c.get(b, 0) + 1
            elif ty == "serial":
                consoles.setdefault(node, Console()).feed(t, bytes.fromhex(e["data"]).decode("utf-8", "replace"))
                t_last = max(t_last, t)
            elif ty == "log":
                logs.setdefault(node, []).append([t, e.get("line", "")])
                t_last = max(t_last, t)
            elif ty == "frame":
                port = e.get("port", "?")
                c = counts.setdefault(port, {}).setdefault(node, {})
                c[b] = c.get(b, 0) + 1
                if e.get("kind") == "eth":
                    first.setdefault("eth", t)
                    eb = eth_bytes.setdefault(node, {})
                    eb[b] = eb.get(b, 0) + len(e.get("data", "")) // 2
                elif e.get("kind") == "can" and node != "world" and e.get("can_id") in leg_ids:
                    d = bytes.fromhex(e.get("data", ""))
                    if len(d) == 8 and d[0] >> 5 == 0:          # an ENCOS MIT command
                        w = int.from_bytes(d, "big")
                        kp, kd = (w >> 49) & 0xFFF, (w >> 40) & 0x1FF
                        s = 2 if kp else 1 if kd else 0
                        gains[b] = max(gains.get(b, -1), s)
                        if s:
                            first.setdefault("cmd", t)
            elif ty == "signal":
                c = sig.setdefault(e.get("name", "?"), {})
                c[b] = c.get(b, 0) + 1
    for c in consoles.values():
        c.end()
    con = {n: c.lines for n, c in consoles.items()}
    for n, ls in logs.items():          # a node with log lines but no serial bytes
        if n not in con:
            con[n] = [[round(t / 1e9, 4), ANSI.sub("", s)[:LINE_MAX]] for t, s in ls]

    # --- the trace: poses (FK on the render model), pelvis height, gantry
    duck = summary.get("duck")
    model = build_model(duck=duck and {"origin": duck["origin"], "duck_sim": a.duck_sim})
    ms = meshes(model, a.cell)
    pose, tt, z, pinned = poses(model, a.run_out / "trace.csv", [g for g, *_ in ms],
                                a.run_out / "duck-trace.csv" if duck else None)
    pose.astype("<f4").tofile(a.dest / "poses.bin")
    voff = foff = 0
    table = []
    with open(a.dest / "robot.bin", "wb") as fh:
        for g, body, v, f in ms:
            fh.write(v.astype("<f4").tobytes())
            table.append({"body": body, "v": [voff, len(v)]})
            if body.startswith(DUCK):   # the duck's colours are Pollen's materials (livery.py keeps them)
                table[-1]["rgba"] = rgba_of(model, g)
            voff += len(v)
        for (_, body, v, f), t in zip(ms, table):
            fh.write(f.astype("<u4").tobytes())
            t["f"] = [foff, len(f)]
            foff += len(f)
    print(f"meshes: {len(ms)}, {voff} vertices, {foff} triangles (cell {a.cell * 1000:.1f} mm); "
          f"poses: {len(tt)} rows x {len(ms) + 1}", file=sys.stderr)

    # --- the time span, the bins
    t_end = max(tt[-1] if tt else 0, t_last) + 300_000_000
    t_end = min(t_end, result.get("simulation_time_ns", t_end))
    nb = int(t_end // BIN_NS) + 1
    def series(d: dict[int, int]) -> list[int]:
        return [d.get(i, 0) for i in range(nb)]
    wires = {port: {n: series(c) for n, c in s.items()} for port, s in counts.items()}
    modes = [gains.get(i, -1) for i in range(nb)]

    # --- key moments
    moments, mode_marks = [], []
    seen = set()
    for node, lines in con.items():
        for ln in lines:
            for i, p in enumerate(patterns):
                if p.get("node") and p["node"] != node:
                    continue
                m = p["re"].search(ln[1])
                if not m or ((i, node) in seen and not p.get("all")):
                    continue
                seen.add((i, node))
                g = {str(k): v for k, v in enumerate(m.groups(), 1)}
                fmt = lambda s: re.sub(r"\{(\w+)\}", lambda x: node if x[1] == "node" else g.get(x[1], x[0]), s)  # noqa: E731
                moments.append({"t": ln[0], "label": fmt(p["label"]), "node": node, **({"key": True} if p.get("key") else {})})
                if p.get("mode"):
                    mode_marks.append([ln[0], fmt(p["mode"])])
    if "eth" in first:
        moments.append({"t": round(first["eth"] / 1e9, 4), "label": "first Ethernet frame", "node": "wire"})
    if "cmd" in first:
        moments.append({"t": round(first["cmd"] / 1e9, 4), "label": "first motor command with gain", "node": "mcb"})
    rel = summary.get("released_ns")
    if rel:
        moments.append({"t": round(rel / 1e9, 4), "label": "gantry releases the robot", "node": "world", "key": True})
    moments.sort(key=lambda m: m["t"])
    mode_marks.sort()

    m = result.get("metrics", {})
    sim_s = result.get("simulation_time_ns", 0) / 1e9
    wall_s = result.get("wall_ms", 0) / 1000
    data = {
        "title": a.title,
        "run": {"name": a.run_out.resolve().name, "verdict": result.get("verdict"), "sim_s": sim_s, "wall_s": wall_s,
                "slowdown": round(wall_s / sim_s, 1) if sim_s else None, "rounds": m.get("steps", {}).get("value"),
                "slice_us": None, "nodes": list(names.values()), "t_end": round(t_end / 1e9, 3),
                "released": round(rel / 1e9, 3) if rel else None, "fell": summary.get("fell"),
                "pelvis_min": summary.get("pelvis_z_min_after_release"), "pelvis_max": summary.get("pelvis_z_max"),
                "commands": summary.get("mit_commands"), "replies": summary.get("frames_to_emu"),
                "physics_steps": summary.get("physics_steps")},
        "consoles": con,
        "bin_s": BIN_NS / 1e9,
        "wires": wires,
        "eth_bytes": {n: series(c) for n, c in eth_bytes.items()},
        "signals": {n: series(c) for n, c in sig.items()},
        "cmd_state": modes,       # per bin: -1 no command, 0 zero torque, 1 damping (kp 0), 2 position hold (kp > 0)
        "modes": mode_marks,
        "moments": moments,
        "trace": {"t0": tt[0] / 1e9 if tt else 0, "dt": (tt[1] - tt[0]) / 1e9 if len(tt) > 1 else 0.01, "n": len(tt),
                  "z": [round(x, 4) for x in z], "pinned_until": next((tt[i] / 1e9 for i, p in enumerate(pinned) if not p), None)},
        "meshes": table,
        "props": props(),
        "room": room(),
        "head_camera": HEAD_CAMERA,
    }
    try:
        cfg = (run_dir / "config.effective.yaml").read_text()
        s = re.search(r"^slice_us: (\d+)", cfg, re.M)
        data["run"]["slice_us"] = int(s[1]) if s else None
    except OSError:
        pass
    (a.dest / "data.json").write_text(json.dumps(data, separators=(",", ":"), ensure_ascii=False))
    from livery import livery
    livery(a.dest).tofile(a.dest / "livery.bin")
    shutil.copy(HERE / "index.html", a.dest / "index.html")
    if a.three:
        dst = a.dest / "three"
        shutil.rmtree(dst, ignore_errors=True)
        (dst / "build").mkdir(parents=True)
        for f in (a.three / "build").glob("three*.js"):
            if not f.name.endswith(".min.js") and "webgpu" not in f.name and "tsl" not in f.name:
                shutil.copy(f, dst / "build" / f.name)
        for sub in ("controls", "environments"):
            shutil.copytree(a.three / "examples/jsm" / sub, dst / "examples/jsm" / sub)
    print(f"{a.dest}: {t_end / 1e9:.1f} s, {sum(len(v) for v in con.values())} console lines, {len(moments)} moments", file=sys.stderr)


if __name__ == "__main__":
    main()
