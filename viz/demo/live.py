"""The systems view, live: viz/demo/index.html served by the world node while a run goes on
(`python -m bridge.v1node --live HOST:PORT`; `LIVE=HOST:PORT sh scripts/run-duck-lockstep.sh`).

The page is the replay's (index.html) in live mode: its data.json says `"live": true`, and the page
then grows its data as the run goes, and drives Pollen's Microduck as a gamepad would.

- The robots: every visual mesh's pose, forward kinematics of the world's state on the render
  model (scene.py, as build.py does for a recorded trace), sampled every 10 ms of virtual time.
- The consoles, the wires' traffic, the signals, the motor commands and the key moments: the
  kernel's events.ndjson as it is written, counted as build.py counts a recorded one.
- The duck's controls: lines on the duck's console, which the world sends on its `duck_console`
  port (wired to the board's console). scripts/duck-live.txt leaves a loop on that console that
  turns each line into Pollen's UDP pad packets to netpadd, on the board, as a gamepad on the
  network would send them (scripts/duck-pad.sh).
- Pushes: a short force on the duck's trunk or on Asimov's pelvis, from the side the page says.
- Both robots' eyes: the pose carries Asimov's head camera and the duck's (Pollen's `head_camera`),
  and the page shows either. With `duck_camera` (`--live-duck-camera HOST:PORT`) the duck's
  emulated camera sensor sees the same: `DuckEyes` renders the render model, room and Asimov
  included, from the duck's camera and sends it as sbc-emu's camera feed (`DKCF`, the board with
  `--camera-feed tcp:HOST:PORT --lockstep-live`), so Pollen's mediad streams it.
- The robots' own pages, linked from the page: the duck's console (Pollen's, through its gateway on
  its Wi-Fi, as duck-sim serves it: `ducksim.duck_console`, with `duck_identity`), and Asimov's
  `asimov-manager` (Menlo's web app on its head) at `asimov_url`: the head's Wi-Fi (sbc-emu's Pi 5
  `--wifi ... --wifi-fwd`) forwards a host port to its port 80. (bridge/ethgw.py, a gateway on the
  head's Ethernet through the world, is the unfinished first try at this.)

- Two runs, one world (bridge.peer): the duck's world serves the page and shows Asimov as the other
  run sets it. The page counts both runs' events.ndjson (`also`: Asimov's run directory), and a
  push on Asimov goes over the link to Asimov's world, which applies it.

A live run does not repeat: the page's inputs land at whatever virtual time the world had when
they arrived. Its events.ndjson still has every one, at the time it went in.

Only the page's own requests drive the robots. A line typed on the duck's console runs in its
root shell, so the server takes a POST only as JSON (another site's page cannot send that without
a CORS preflight, which this server never allows), from no other origin, and, as for every
request, under a Host that is an IP address or localhost (no DNS rebinding of another site's name
onto this port). Another site's subresource (an `<img>`, a no-cors fetch: `Sec-Fetch-Site` cross-site
or same-site, not a navigation) gets nothing either: an `<img>` of /duck-console/ would start
duckctl's tunnel. And the duck console's signalling relay takes only this page's WebSocket: the
console is given this server's port.
"""
from __future__ import annotations

import ipaddress
import json
import math
import re
import shutil
import socket
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse, urlsplit

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from build import ANSI, BIN_NS, DUCK, LINE_MAX, MOMENTS, Console, meshes, rgba_of  # noqa: E402
from scene import HEAD_CAMERA, build_model, props, room  # noqa: E402

PORT = "duck_console"          # the world's port wired to the duck board's console
SNAP_NS = 10_000_000           # the robots' pose and Asimov's pelvis height, every 10 ms
#: Pollen's pad buttons (ducksim.board.NetPad): what `pad-map` makes of them is the board's
BUTTONS = {n: 1 << i for i, n in enumerate(["A", "B", "X", "Y", "LB", "RB", "START", "SELECT", "UP", "DOWN", "LEFT", "RIGHT", "HOME"])}
STICK = 32767
#: the duck stands up: Start (robotd stands it), Start again 2.5 s later (the policy holds it up),
#: then D-pad right (head + move: the left stick walks, the right one looks), as duck-sim's page does
STAND = [(0, "T 64"), (2_500_000_000, "T 64"), (3_200_000_000, "T 2048")]
PUSH = {"duck": (2.5, 100_000_000), "asimov": (80.0, 80_000_000)}   # newtons, ns
#: button presses reach the duck at least this far apart in its own time, as a person presses them on
#: the real one: a page at a tenth of real time otherwise lands presses seconds apart at the keyboard
#: a few tenths of a second apart for the duck, and Start (which toggles the motors) then undoes a
#: stand-up halfway (STAND's own presses are 0.7 s apart and keep their times)
TAP_GAP_NS = 700_000_000
CELL = 0.0008


@dataclass
class LivePush:
    """A push on Asimov's pelvis in any direction (bridge.sim.Push's shape: Sim._inputs adds it)."""
    t_ns: int
    vec: tuple[float, float, float]
    duration_ns: int
    force_n: float = 0.0
    dir: str = "live"

    def force(self) -> np.ndarray:
        return np.array(self.vec)


def _yaw(q) -> float:
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


@dataclass
class Agg:
    """build.py's counting of events.ndjson, one event at a time."""
    patterns: list
    names: dict = field(default_factory=dict)
    consoles: dict = field(default_factory=dict)
    counts: dict = field(default_factory=dict)      # port -> node -> {bin: frames}
    eth_bytes: dict = field(default_factory=dict)
    sig: dict = field(default_factory=dict)
    gains: dict = field(default_factory=dict)
    first: dict = field(default_factory=dict)
    moments: list = field(default_factory=list)
    modes: list = field(default_factory=list)
    seen: set = field(default_factory=set)
    scanned: dict = field(default_factory=dict)     # node -> console lines already matched
    t_last: int = 0
    events: int = 0
    pad_ready: bool = False                         # the duck's pad loop said PAD_READY

    def feed(self, e: dict, leg_ids: set) -> None:
        ty, t = e.get("type"), e.get("t", 0)
        self.events += 1
        if ty == "mote_added":
            self.names[e["node"]] = e["name"]
            return
        node = self.names.get(e.get("node"), str(e.get("node")))
        b = t // BIN_NS
        self.t_last = max(self.t_last, t)
        if ty == "serial" and e.get("port", "console") != "console":
            c = self.counts.setdefault(e["port"], {}).setdefault(node, {})
            c[b] = c.get(b, 0) + 1
        elif ty == "serial":
            self.consoles.setdefault(node, Console()).feed(t, bytes.fromhex(e["data"]).decode("utf-8", "replace"))
        elif ty == "frame":
            port = e.get("port", "?")
            c = self.counts.setdefault(port, {}).setdefault(node, {})
            c[b] = c.get(b, 0) + 1
            if e.get("kind") == "eth":
                if "eth" not in self.first:
                    self.first["eth"] = t
                    self.moments.append({"t": round(t / 1e9, 4), "label": "first Ethernet frame", "node": "wire"})
                eb = self.eth_bytes.setdefault(node, {})
                eb[b] = eb.get(b, 0) + len(e.get("data", "")) // 2
            elif e.get("kind") == "can" and node != "world" and e.get("can_id") in leg_ids:
                d = bytes.fromhex(e.get("data", ""))
                if len(d) == 8 and d[0] >> 5 == 0:          # an ENCOS MIT command
                    w = int.from_bytes(d, "big")
                    kp, kd = (w >> 49) & 0xFFF, (w >> 40) & 0x1FF
                    s = 2 if kp else 1 if kd else 0
                    self.gains[b] = max(self.gains.get(b, -1), s)
                    if s and "cmd" not in self.first:
                        self.first["cmd"] = t
                        self.moments.append({"t": round(t / 1e9, 4), "label": "first motor command with gain", "node": "mcb"})
        elif ty == "signal":
            c = self.sig.setdefault(e.get("name", "?"), {})
            c[b] = c.get(b, 0) + 1

    def scan(self) -> None:
        """Key moments in the console lines that ended since the last scan."""
        for node, con in self.consoles.items():
            k = self.scanned.get(node, 0)
            for ln in con.lines[k:]:
                if node == "duck" and ln[1].startswith("PAD_READY"):
                    self.pad_ready = True
                for i, p in enumerate(self.patterns):
                    if p.get("node") and p["node"] != node:
                        continue
                    m = p["re"].search(ln[1])
                    if not m or ((i, node) in self.seen and not p.get("all")):
                        continue
                    self.seen.add((i, node))
                    g = {str(j): v for j, v in enumerate(m.groups(), 1)}
                    fmt = lambda s: re.sub(r"\{(\w+)\}", lambda x: node if x[1] == "node" else g.get(x[1], x[0]), s)  # noqa: E731
                    self.moments.append({"t": ln[0], "label": fmt(p["label"]), "node": node, **({"key": True} if p.get("key") else {})})
                    if p.get("mode"):
                        self.modes.append([ln[0], fmt(p["mode"])])
            self.scanned[node] = len(con.lines)


#: the live run's own moments: the pad loop on the duck's console, and the page's pushes
LIVE_MOMENTS = [
    {"regex": r"^PAD_READY", "label": "{node}: your gamepad is on", "key": True},
]


class DuckEyes:
    """What the duck's camera sensor sees: the render model (the room, Asimov, the duck itself) from
    the duck's head camera, as sbc-emu's camera feed (rk3588/src/camera_feed.rs: a 16-byte header,
    b"DKCF", width, height, sequence, length, then RGB24 rows, top first). The board connects
    (`--camera-feed tcp:HOST:PORT`, reconnecting); a picture goes every FRAME_NS of virtual time,
    from the snapshot the world offers, rendered on a thread of its own with its own model data.
    What the board sends back (the face LEDs, b"DKLS") is read and let go."""

    W, H = 640, 360
    FRAME_NS = 33_333_333            # 30 a second of virtual time, the sensor's rate
    NEAR_M, FAR_M = 0.03, 30.0       # the clip planes: nearer than 3 cm is the inside of the duck's own head

    def __init__(self, live: "Live", addr: str):
        host, _, port = addr.rpartition(":")
        self.live = live
        self.server = socket.create_server((host or "127.0.0.1", int(port)))
        self.cv = threading.Condition()
        self.want: tuple[int, np.ndarray] | None = None
        self.next_t = 0
        self.sent = 0
        self.conn = None
        threading.Thread(target=self._accept, daemon=True, name="duck-eyes-accept").start()
        threading.Thread(target=self._run, daemon=True, name="duck-eyes").start()

    def offer(self, t: int, q: np.ndarray) -> None:
        """The world's state at `t` (a 10 ms snapshot): a picture when one is due and the board is there."""
        if self.conn is None or t < self.next_t:
            return
        self.next_t = t + self.FRAME_NS
        with self.cv:
            self.want = (t, q)
            self.cv.notify()

    def _accept(self) -> None:
        while True:
            conn, _ = self.server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.conn = conn
            print("live: the duck's camera sensor is connected", file=self.live.log, flush=True)
            threading.Thread(target=self._drain, args=(conn,), daemon=True).start()

    @staticmethod
    def _drain(conn) -> None:
        try:
            while conn.recv(4096):
                pass
        except OSError:
            pass

    def _run(self) -> None:
        self.live.ready.wait()
        model, _, _, _, dcam, qmap = self.live.render
        if dcam < 0:
            return
        # a model of its own with Asimov in the page's paint (scene._paint), as the page draws it;
        # the page's own model keeps the plain meshes, which its mesh table is made of
        try:
            painted = build_model(duck={"origin": list(self.live.duck_origin), "duck_sim": self.live.duck_sim},
                                  paint=self.live.static_dir)
            model, dcam, qmap = painted, self.live._duck_camera(painted, self.live.duck_sim), self.live._qmap(painted)
        except Exception as e:      # the plain grey Asimov, then
            print(f"live: the duck's camera sees Asimov unpainted: {e}", file=self.live.log, flush=True)
        data = mujoco.MjData(model)
        with self.live.fk_lock:            # the offscreen buffer: once, before the renderer
            model.vis.global_.offwidth = max(model.vis.global_.offwidth, self.W)
            model.vis.global_.offheight = max(model.vis.global_.offheight, self.H)
            # MuJoCo's clip planes are fractions of the model's extent, which the room makes 18 m: a
            # near plane of 18 cm, through which a seated duck would not see the floor at its feet
            # (duck-sim's smaller world gives a few cm, which also leaves out the head's own shell)
            model.vis.map.znear = self.NEAR_M / model.stat.extent
            model.vis.map.zfar = self.FAR_M / model.stat.extent
        renderer = mujoco.Renderer(model, self.H, self.W)       # its GL context belongs to this thread
        while True:
            with self.cv:
                while self.want is None:
                    self.cv.wait()
                t, q = self.want
                self.want = None
            self.live._fk(q, model, data, qmap)
            renderer.update_scene(data, camera=dcam)
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False   # no mirror of the room in the floor
            rgb = renderer.render()
            self.sent += 1
            msg = struct.pack("<4sHHII", b"DKCF", self.W, self.H, self.sent & 0xFFFFFFFF, rgb.nbytes) + rgb.tobytes()
            conn = self.conn
            if conn is None:
                continue
            try:
                conn.sendall(msg)
            except OSError:
                if self.conn is conn:
                    self.conn = None


class Live:
    """The page's server, a thread of the world node. The world calls `tick` after every step (the
    snapshot, the page's inputs as console lines and pushes) and `wake` for its next wake."""

    def __init__(self, addr: str, sim, duck, run_dir: Path, static_dir: Path, duck_origin, duck_sim=None,
                 title: str = "ASIMOV 1 + MICRODUCK · live · four emulated computers + MuJoCo, one virtual clock", log=sys.stderr,
                 moments: Path | None = None, duck_camera: str | None = None, duck_identity: Path | None = None,
                 asimov_url: str | None = None, also: list[Path] | None = None, peer=None, record: Path | None = None):
        host, _, port = addr.rpartition(":")
        self.addr = (host or "127.0.0.1", int(port))
        self.sim, self.duck, self.run_dir, self.static_dir, self.log, self.title = sim, duck, run_dir, static_dir, log, title
        self.run_dirs = [run_dir, *(also or [])]
        self.duck_origin, self.duck_sim = list(duck_origin), duck_sim
        self.peer = peer                        # bridge.peer: Asimov is the other run's, pushes go there
        self.t_file: dict[int, int] = {}        # how far each run's events.ndjson has got
        self.lock = threading.Lock()
        self.inbox: deque = deque()             # from the page: ("line", text, delay_ns) | ("push", robot, side)
        self.scheduled: list[tuple[int, str]] = []
        self.sticks = [0, 0, 0, 0]
        self.sent_sticks = [0, 0, 0, 0]
        self.sticks_wall = 0.0
        self.snap_t = -1
        self.snap_q: np.ndarray | None = None
        self.next_snap = 0
        self.z: list[float] = []
        self.rate: deque = deque(maxlen=64)     # (wall, virtual s): how fast virtual time goes
        self.pushes: list[dict] = []
        self.typed = 0
        self.stood = False                       # the stand-up went once: later "stand" is A (sit / stand)
        self.last_tap = -TAP_GAP_NS              # when the last button press goes to the duck
        self.t_now = 0                           # the world's time at its last step
        # --live-record FILE: every snapshot's pose in the render model, appended (to film afterwards):
        # an int64 time in ns, then the render model's qpos as float32; FILE.json says how to read it
        self.record_path = Path(record) if record else None
        self.record = None
        self.recorded = 0
        from bridge.robot import MOTORS
        self.leg_ids = {m.can_id for m in MOTORS}
        # build.py's patterns, this file's, and the run's own (as build.py --moments: a JSON list)
        pats = [dict(p) for p in MOMENTS + LIVE_MOMENTS + (json.loads(Path(moments).read_text()) if moments else [])]
        for p in pats:
            p["re"] = re.compile(p["regex"])
        self.agg = Agg(pats)
        self.ready = threading.Event()
        self.static: dict | None = None
        self.q0 = sim.data.qpos.copy()
        self.render = None
        self.slice_ns: int | None = None         # the kernel's hello says
        self.fk_lock = threading.Lock()          # the render model's data: one pose at a time
        self.asimov_url = asimov_url
        self.eyes = DuckEyes(self, duck_camera) if duck_camera else None
        self.console = None                      # Pollen's console page and its signalling relay
        threading.Thread(target=self._prepare, args=(duck_origin, duck_sim), daemon=True, name="live-static").start()
        for k, d in enumerate(self.run_dirs):
            threading.Thread(target=self._tail, args=(k, d), daemon=True, name=f"live-events-{k}").start()
        self.server = ThreadingHTTPServer(self.addr, self._handler())
        self.server.daemon_threads = True
        if duck_identity:
            try:
                sys.path.insert(0, str(Path(duck_sim)))
                from ducksim.duck_console import DuckConsole
                # its relay takes only the WebSocket of the page this server serves, at this port
                self.console = DuckConsole(Path(duck_identity), page_port=self.server.server_address[1])
            except Exception as e:      # the run goes on without it
                print(f"live: no duck console: {e}", file=self.log, flush=True)
        threading.Thread(target=self.server.serve_forever, daemon=True, name="live-http").start()
        print(f"live: the page at http://{self.addr[0]}:{self.addr[1]}/", file=self.log, flush=True)

    # ------------------------------------------------------------------ the static part
    def _prepare(self, duck_origin, duck_sim) -> None:
        """The render model, its meshes (robot.bin), the paint (livery.bin) and the mesh table, made
        once per duck seat and kept in `static_dir`."""
        try:
            t0 = time.monotonic()
            model = build_model(duck={"origin": list(duck_origin), "duck_sim": duck_sim})
            data = mujoco.MjData(model)
            ms = meshes(model, CELL)
            geoms = [g for g, *_ in ms]
            cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
            dcam = self._duck_camera(model, duck_sim)
            self.render = (model, data, geoms, cam, dcam, self._qmap(model))
            key = {"origin": [round(float(x), 6) for x in duck_origin], "cell": CELL, "meshes": len(ms),
                   "src": [int((HERE / f).stat().st_mtime) for f in ("scene.py", "livery.py", "build.py")]}
            d = self.static_dir
            kf = d / "key.json"
            if not (kf.exists() and json.loads(kf.read_text()) == key and (d / "livery.bin").exists()):
                d.mkdir(parents=True, exist_ok=True)
                table, voff, foff = [], 0, 0
                with open(d / "robot.bin", "wb") as fh:
                    for g, body, v, f in ms:
                        fh.write(v.astype("<f4").tobytes())
                        table.append({"body": body, "v": [voff, len(v)]})
                        if body.startswith(DUCK):
                            table[-1]["rgba"] = rgba_of(model, g)
                        voff += len(v)
                    for (_, body, v, f), t in zip(ms, table):
                        fh.write(f.astype("<u4").tobytes())
                        t["f"] = [foff, len(f)]
                        foff += len(f)
                (d / "data.json").write_text(json.dumps({"meshes": table}))
                self._pose(self.q0).astype("<f4").tofile(d / "poses.bin")   # livery's root: the start
                from livery import livery
                livery(d).tofile(d / "livery.bin")
                kf.write_text(json.dumps(key))
            table = json.loads((d / "data.json").read_text())["meshes"]
            self.static = {"meshes": table, "props": props(), "room": room(), "head_camera": HEAD_CAMERA,
                           "links": self._links()}
            if dcam >= 0:
                self.static["duck_camera"] = {"fovy": float(model.cam_fovy[dcam]),
                                              "note": "Pollen's head camera: the GC2093 in the duck's face"}
            print(f"live: the page's model is ready ({len(table)} meshes, {time.monotonic() - t0:.1f} s)", file=self.log, flush=True)
            self.ready.set()
        except Exception as e:      # the run goes on without its page
            import traceback
            traceback.print_exc(file=self.log)
            print(f"live: no page: {e}", file=self.log, flush=True)

    def _qmap(self, model) -> list[tuple[int, int, int]]:
        """(render qpos address, world qpos address, size) for every joint of both models: by name,
        an unnamed free joint to the other model's first unnamed one (Asimov's floating base)."""
        sm = self.sim.model
        size = {mujoco.mjtJoint.mjJNT_FREE: 7, mujoco.mjtJoint.mjJNT_BALL: 4}

        def joints(m):
            out = {}
            for j in range(m.njnt):
                n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) or ""
                if not n and m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                    n = "<free>"
                if n and n not in out:
                    out[n] = (int(m.jnt_qposadr[j]), size.get(mujoco.mjtJoint(m.jnt_type[j]), 1))
            return out
        rj, sj = joints(model), joints(sm)
        return [(ra, sj[n][0], k) for n, (ra, k) in rj.items() if n in sj and sj[n][1] == k]

    @staticmethod
    def _duck_camera(model, duck_sim) -> int:
        """The duck's head camera in the render model, faced and opened as duck-sim does it."""
        name = DUCK + "head_camera"
        c = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, name)
        if c >= 0 and duck_sim:
            sys.path.insert(0, str(Path(duck_sim)))
            from ducksim.world import face_head_camera_forward
            face_head_camera_forward(model, DUCK)
        return c

    def _links(self) -> dict:
        out = {}
        if self.console is not None:
            out["duck"] = {"url": "/duck-console/", "label": "duck's console",
                           "title": "Pollen's console on the duck, through its gateway on its Wi-Fi: camera, posture, skills, sounds"}
        if self.asimov_url:
            out["asimov"] = {"url": self.asimov_url, "label": "Asimov's web app",
                             "title": "Menlo's asimov-manager on Asimov's head computer, through the world's gateway on its Ethernet"}
        return out

    def _fk(self, q: np.ndarray, model, data, qmap) -> None:
        data.qpos[:] = model.qpos0
        for ra, sa, k in qmap:
            data.qpos[ra:ra + k] = q[sa:sa + k]
        mujoco.mj_kinematics(model, data)
        mujoco.mj_camlight(model, data)

    def _pose(self, q: np.ndarray) -> np.ndarray:
        """Every mesh's pose, then Asimov's head camera's, then the duck's (when it has one)."""
        model, data, geoms, cam, dcam, qmap = self.render
        self._fk(q, model, data, qmap)
        cams = [cam] + ([dcam] if dcam >= 0 else [])
        row = np.zeros((len(geoms) + len(cams), 7), np.float32)
        q4 = np.zeros(4)
        for i, g in enumerate(geoms):
            mujoco.mju_mat2Quat(q4, data.geom_xmat[g])
            row[i] = [*data.geom_xpos[g], q4[1], q4[2], q4[3], q4[0]]
        for i, c in enumerate(cams):
            mujoco.mju_mat2Quat(q4, data.cam_xmat[c])
            row[len(geoms) + i] = [*data.cam_xpos[c], q4[1], q4[2], q4[3], q4[0]]
        return row

    # ------------------------------------------------------------------ events.ndjson, as it grows
    def _tail(self, k: int = 0, run_dir: Path | None = None) -> None:
        """One run's events.ndjson, into the shared counts. Node ids are a kernel's own, so a run's
        are turned into its node names first (two runs both number theirs from 1)."""
        path = (run_dir or self.run_dir) / "events.ndjson"
        while not path.exists():
            time.sleep(0.2)
        names: dict = {}
        buf = b""
        with open(path, "rb") as fh:
            while True:
                chunk = fh.read(1 << 20)
                if not chunk:
                    time.sleep(0.05)
                    continue
                buf += chunk
                lines = buf.split(b"\n")
                buf = lines.pop()
                with self.lock:
                    for ln in lines:
                        if not ln:
                            continue
                        try:
                            e = json.loads(ln)
                        except ValueError:
                            continue
                        if e.get("type") == "mote_added":
                            names[e["node"]] = e["name"]
                            self.agg.names[f"{k}:{e['node']}"] = e["name"]
                            continue
                        if "node" in e:
                            e["node"] = names.get(e["node"], e["node"])
                        self.agg.feed(e, self.leg_ids)
                        if "t" in e:
                            self.t_file[k] = max(self.t_file.get(k, 0), e["t"])
                    self.agg.scan()

    def _events_t(self) -> int:
        """How far every run's events have got (the bins end there)."""
        if len(self.t_file) < len(self.run_dirs):
            return 0
        return min(self.t_file.values())

    # ------------------------------------------------------------------ the world's side
    def tick(self, t_prev: int, t: int) -> list[dict]:
        """After a world step: the snapshot when due, and what the page asked for since the last
        step (console lines for the duck, pushes). Returns the step's serial outputs."""
        sim = self.sim
        if t >= self.next_snap:
            self.next_snap = t + SNAP_NS
            q = sim.data.qpos.copy()
            with self.lock:
                self.snap_q, self.snap_t = q, t
                self.z.append(round(float(q[2]), 4))
            self.rate.append((time.monotonic(), t / 1e9))
            if self.eyes is not None:
                self.eyes.offer(t, q)
            if self.record_path is not None and self.render is not None:
                self._record(t, q)
        out = []
        self.t_now = t
        while self.inbox:
            item = self.inbox.popleft()
            if item[0] == "line":
                at = t + item[2]
                if item[1].startswith("T "):     # a button press: not sooner than TAP_GAP_NS after the last
                    at = max(at, self.last_tap + TAP_GAP_NS)
                    self.last_tap = max(self.last_tap, at)
                self.scheduled.append((at, item[1]))
            elif item[0] == "push":
                self._push(item[1], item[2], t)
        # the sticks: a change goes at once; a page gone quiet with a stick held lets it go
        with self.lock:
            if any(self.sticks) and time.monotonic() - self.sticks_wall > 1.5:
                self.sticks = [0, 0, 0, 0]
            st = list(self.sticks)
        if st != self.sent_sticks:
            self.sent_sticks = st
            self.scheduled.append((t, "P " + " ".join(str(v) for v in st)))
        if self.scheduled:
            due = sorted(s for s in self.scheduled if s[0] <= t)
            self.scheduled = [s for s in self.scheduled if s[0] > t]
            for _, line in due:
                out.append({"type": "serial", "t": t, "port": PORT, "data": (line + "\n").encode().hex()})
        return out

    def _record(self, t: int, q: np.ndarray) -> None:
        model, _, _, _, _, qmap = self.render
        if self.record is None:
            self.record = open(self.record_path, "ab")
            meta = {"nq": int(model.nq), "row_bytes": 8 + 4 * int(model.nq), "every_ns": SNAP_NS,
                    "duck_origin": [float(x) for x in self.duck_origin], "duck_sim": self.duck_sim,
                    "what": "viz/demo/live.py --live-record: int64 t_ns, then the render model's qpos (float32)"}
            Path(str(self.record_path) + ".json").write_text(json.dumps(meta, indent=1) + "\n")
        rq = model.qpos0.copy()
        for ra, sa, k in qmap:
            rq[ra:ra + k] = q[sa:sa + k]
        self.record.write(struct.pack("<q", t) + rq.astype("<f4").tobytes())
        self.recorded += 1
        if self.recorded % 100 == 0:
            self.record.flush()

    def pressing(self) -> bool:
        """A button press is still to reach the duck (the page's last, or a stand-up's)."""
        return any(i[0] == "line" and i[1].startswith("T ") for i in list(self.inbox)) or self.last_tap > self.t_now

    def wake(self, t: int) -> int | None:
        return min((s[0] for s in self.scheduled), default=None)

    def _push(self, robot: str, side: str, t: int) -> None:
        """A shove from `side` of the robot (its own heading): front pushes it back."""
        sim = self.sim
        if robot == "duck" and self.duck is not None:
            tq = self.duck.world.trunk_q
            yaw = _yaw(sim.data.qpos[tq + 3:tq + 7])
        else:
            robot = "asimov"
            yaw = _yaw(sim.data.qpos[3:7])
        ang = {"front": math.pi, "back": 0.0, "left": -math.pi / 2, "right": math.pi / 2}.get(side, math.pi)
        f, dur = PUSH[robot]
        vec = (f * math.cos(yaw + ang), f * math.sin(yaw + ang), 0.0)
        if robot == "duck":
            self.duck.push(vec, t, dur)
        elif self.peer is not None and self.peer.ghost == "asimov":
            self.peer.push(vec, dur, f)         # Asimov is the other run's: its world applies it
        else:
            sim.pushes.append(LivePush(t_ns=t, vec=vec, duration_ns=dur, force_n=f))
        with self.lock:
            self.pushes.append({"t": round(t / 1e9, 4), "robot": robot, "side": side, "n": f})
            self.agg.moments.append({"t": round(t / 1e9, 4), "label": f"you push {'the duck' if robot == 'duck' else 'Asimov'} from the {side}", "node": "world", "key": True})

    # ------------------------------------------------------------------ the page's side
    def _rate(self) -> float | None:
        if len(self.rate) < 2:
            return None
        (w0, s0), (w1, s1) = self.rate[0], self.rate[-1]
        return (s1 - s0) / (w1 - w0) if w1 > w0 else None

    def _series(self, d: dict, b0: int, nb: int) -> list[int]:
        return [d.get(i, 0) for i in range(b0, nb)]

    def state(self, b0: int, cons: dict, z0: int) -> dict:
        a = self.agg
        with self.lock:
            t = max(self.snap_t, 0)
            # the bins end where the events file has got to: a kernel that buffers it (cosim-rs, 256 KB)
            # is a few bins behind the world, and a bin sent before its events are in would stay empty
            nb = min(t, self._events_t()) // BIN_NS + 1
            b0 = max(0, min(b0, nb))
            out = {
                "t": round(t / 1e9, 4), "rate": self._rate(), "nb": nb, "b0": b0,
                "wires": {p: {n: self._series(c, b0, nb) for n, c in s.items()} for p, s in a.counts.items()},
                "eth_bytes": {n: self._series(c, b0, nb) for n, c in a.eth_bytes.items()},
                "signals": {n: self._series(c, b0, nb) for n, c in a.sig.items()},
                "cmd_state": [a.gains.get(i, -1) for i in range(b0, nb)],
                "consoles": {n: c.lines[cons.get(n, 0):] for n, c in a.consoles.items()},
                "partial": {n: ([round(c.t0 / 1e9, 4), ANSI.sub("", c.cur)[:LINE_MAX]] if c.t0 is not None else None)
                            for n, c in a.consoles.items()},
                "moments": sorted(a.moments, key=lambda m: m["t"]),
                "modes": sorted(a.modes),
                "z0": z0, "z": self.z[z0:],
                "pinned_until": round(self.sim.released_ns / 1e9, 4) if self.sim.released_ns else None,
                "physics_steps": self.sim.steps,
                "slice_us": self.slice_us(),
                "nodes": list(dict.fromkeys(a.names.values())),
                "events": a.events,
                "sticks": self.sticks,
                "pad": a.pad_ready,
                "stood": self.stood,
                "pressing": self.pressing(),
            }
        return out

    def slice_us(self) -> int | None:
        """The kernel's slice (its hello to the world, which sets `slice_ns`)."""
        return int(self.slice_ns // 1000) if self.slice_ns else None

    def data_json(self) -> dict:
        d = {"live": True, "title": self.title, "bin_s": BIN_NS / 1e9,
             "run": {"name": self.run_dir.parent.name, "verdict": "live", "sim_s": 0, "wall_s": 0, "slowdown": None,
                     "rounds": None, "slice_us": None, "nodes": [], "t_end": 0, "physics_steps": 0},
             "consoles": {"duck": []}, "wires": {"duck_bus": {}}, "eth_bytes": {}, "signals": {}, "cmd_state": [],
             "modes": [], "moments": [], "trace": {"t0": 0, "dt": SNAP_NS / 1e9, "n": 0, "z": [], "pinned_until": None},
             **(self.static or {})}
        d["run"]["slice_us"] = self.slice_us()
        return d

    def pose(self) -> bytes:
        with self.lock:
            q, t = self.snap_q, self.snap_t
        if q is None or self.render is None:
            return b""
        with self.fk_lock:
            row = self._pose(q)
        return np.concatenate([np.array([t / 1e9], np.float32), row.reshape(-1)]).astype("<f4").tobytes()

    def act(self, path: str, req: dict) -> dict:
        """The page's controls."""
        if path == "/live/pad":
            f = lambda k: max(-STICK, min(STICK, int(round(float(req.get(k, 0)) * STICK))))  # noqa: E731
            with self.lock:
                self.sticks = [f("lx"), f("ly"), f("rx"), f("ry")]
                self.sticks_wall = time.monotonic()
        elif path == "/live/tap":
            b = BUTTONS.get(str(req.get("button", "")).upper())
            if b is None:
                return {"ok": False, "error": "no such button"}
            self.inbox.append(("line", f"T {b}", 0))
        elif path == "/live/stand":
            # once per run, whatever the page remembers (a reload forgets): Start toggles the motors,
            # so a second stand-up sequence would undo the first
            with self.lock:
                again, self.stood = self.stood, True
            if again and self.pressing():
                return {"ok": True, "busy": True}   # a stand-up (or a press) still on its way: no second one
            if again:
                self.inbox.append(("line", f"T {BUTTONS['A']}", 0))
            else:
                for delay, line in STAND:
                    self.inbox.append(("line", line, delay))
        elif path == "/live/quack":
            self.inbox.append(("line", "Q", 0))
        elif path == "/live/type":
            text = str(req.get("text", "")).replace("\r", " ").replace("\n", " ").strip()
            if not text:
                return {"ok": False, "error": "nothing to type"}
            self.inbox.append(("line", "C " + text[:400], 0))
            self.typed += 1
        elif path == "/live/push":
            self.inbox.append(("push", str(req.get("robot", "duck")), str(req.get("side", "front"))))
        else:
            return {"ok": False, "error": "no such control"}
        return {"ok": True}

    def _handler(self):
        live = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code: int, body: bytes, ctype: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if not host_ok(self.headers.get("Host")):
                    return self._send(403, b"this page answers only at an IP address or localhost", "text/plain")
                if foreign_subresource(self.headers):
                    return self._send(403, b"not as another site's subresource", "text/plain")
                u = urlparse(self.path)
                q = {k: v[0] for k, v in parse_qs(u.query).items()}
                try:
                    if u.path in ("/", "/index.html"):
                        return self._send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
                    if u.path == "/data.json":
                        live.ready.wait(120)
                        return self._send(200, json.dumps(live.data_json(), separators=(",", ":")).encode(), "application/json")
                    if u.path in ("/robot.bin", "/livery.bin"):
                        live.ready.wait(120)
                        return self._send(200, (live.static_dir / u.path[1:]).read_bytes(), "application/octet-stream")
                    if u.path == "/live/state":
                        cons = {}
                        for part in q.get("c", "").split(","):
                            n, _, k = part.partition(":")
                            if n and k.isdigit():
                                cons[n] = int(k)
                        body = live.state(int(q.get("b", 0)), cons, int(q.get("z", 0)))
                        return self._send(200, json.dumps(body, separators=(",", ":")).encode(), "application/json")
                    if u.path == "/live/pose":
                        return self._send(200, live.pose(), "application/octet-stream")
                    if u.path in ("/duck-console", "/duck-console/"):
                        c = live.console
                        if c is None:
                            return self._send(404, b"no duck console in this run (--live-duck-identity)", "text/plain")
                        if not c.ensure_tunnel():
                            body = (f"<!DOCTYPE html><meta charset=utf-8><title>duck console</title><pre>The duck's console is not "
                                    f"reachable yet: {c.status}.\nIt comes up once the duck has booted and joined its Wi-Fi "
                                    f"(the duck's console shows WIFI_UP); reload in a moment.</pre>").encode()
                        else:
                            body = c.page()
                        return self._send(200, body, "text/html; charset=utf-8")
                    if u.path.startswith("/three/"):
                        f = (live.static_dir / u.path[1:]).resolve()
                        if live.static_dir.resolve() in f.parents and f.is_file():
                            return self._send(200, f.read_bytes(), "text/javascript")
                    self._send(404, b"not found", "text/plain")
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_POST(self):
                if not post_ok(self.headers):   # another site's page: it could type into the duck's root shell
                    return self._send(403, json.dumps({"ok": False, "error": "only the page's own JSON"}).encode(),
                                      "application/json")
                n = int(self.headers.get("Content-Length") or 0)
                try:
                    req = json.loads(self.rfile.read(n) or b"{}")
                except ValueError:
                    req = {}
                body = live.act(urlparse(self.path).path, req if isinstance(req, dict) else {})
                self._send(200 if body.get("ok") else 400, json.dumps(body).encode(), "application/json")

        return H


def host_ok(host: str | None) -> bool:
    """A Host header no other site's page can carry here: an IP address or localhost. (A rebound
    DNS name pointing at 127.0.0.1 would make another site's page same-origin with this server.)"""
    name = urlsplit("//" + (host or "")).hostname or ""
    if name == "localhost" or name.endswith(".localhost"):
        return True
    try:
        ipaddress.ip_address(name)
    except ValueError:
        return False
    return True


def foreign_subresource(headers) -> bool:
    """Another site's request for something to embed (Sec-Fetch-Site cross-site or same-site, not a
    navigation). Following a link to the page, or typing its address, is a navigation."""
    site = (headers.get("Sec-Fetch-Site") or "").lower()
    mode = (headers.get("Sec-Fetch-Mode") or "").lower()
    return site in ("cross-site", "same-site") and mode != "navigate"


def post_ok(headers) -> bool:
    """A POST from the page itself: JSON (anything else from another origin would need no preflight),
    under a Host as `host_ok` takes it, and with no Origin but its own."""
    ctype = (headers.get("Content-Type") or "").split(";")[0].strip().lower()
    origin = headers.get("Origin")
    return (ctype == "application/json" and host_ok(headers.get("Host")) and not foreign_subresource(headers)
            and (origin is None or urlsplit(origin).netloc == headers.get("Host")))


def copy_three(src: Path, dest: Path) -> None:
    """A local three.js package next to the page (as build.py --three)."""
    dst = dest / "three"
    shutil.rmtree(dst, ignore_errors=True)
    (dst / "build").mkdir(parents=True)
    for f in (src / "build").glob("three*.js"):
        if not f.name.endswith(".min.js") and "webgpu" not in f.name and "tsl" not in f.name:
            shutil.copy(f, dst / "build" / f.name)
    for sub in ("controls", "environments"):
        shutil.copytree(src / "examples/jsm" / sub, dst / "examples/jsm" / sub)
