"""Two lock-step runs, one world: Asimov's run (its two boards and a world) and the duck's (its
board and a world), each with its own kernel and clock, meeting only in the physics.

Both worlds build the same MuJoCo model (Asimov, the room, Pollen's duck attached by
`bridge.duck.attacher`). Each simulates its own robot; the other robot is a `Ghost`: before and
after every physics step its joints are set to the other world's latest state, position and
velocity, so it moves where the other run says and does not give way (a contact pushes this
world's robot, never the ghost; the other world sees the same contact from its side).

`Peer` is the link between the two worlds, a TCP connection on the host (one listens, the other
connects). Each world sends its own robot's joint state after every physics step that moved it
(1 kHz of its virtual time), and neither runs more than `window_ns` of virtual time (10 ms) ahead
of the other: a world about to step past the other's last state + the window waits for it. That
keeps one time for both robots, to within the window, without the 100 µs round of a single
kernel tying the duck's board to Asimov's two. Neither can wait for the other while being waited
for (that would need each to be more than the window ahead of the other), so the pair cannot
deadlock; a peer that goes away lets the other run on alone.

The link also carries the page's pushes on the other world's robot. Nothing on it is part of
either run's lock-step record: two linked runs do not repeat, as a live run does not.
"""
from __future__ import annotations

import hashlib
import json
import socket
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass

import mujoco
import numpy as np

WINDOW_NS = 10_000_000      # neither world more than 10 ms of virtual time ahead of the other
WHOSE = {"asimov": "Asimov's", "duck": "the duck's"}
CONNECT_S = 600.0           # how long a world waits for its peer to come up


@dataclass
class PeerPush:
    """A push the other world's page asked for, in Sim.pushes' shape (`Sim._inputs` adds it)."""
    t_ns: int
    vec: tuple[float, float, float]
    duration_ns: int
    force_n: float = 0.0
    dir: str = "peer"

    def force(self) -> np.ndarray:
        return np.array(self.vec)


def robot_root(model: mujoco.MjModel, robot: str) -> int:
    """The root body of a robot in the shared model: Asimov's floating base (the first free joint
    outside the duck), or the duck's trunk (its free joint, under `duck/`)."""
    for j in range(model.njnt):
        if model.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE:
            continue
        body = int(model.jnt_bodyid[j])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or ""
        if name.startswith("duck/") == (robot == "duck"):
            return int(model.body_rootid[body])
    raise ValueError(f"no {robot} in the model")


class Joints:
    """A robot's joints in the model: its qpos and qvel addresses, and a signature of their names
    (both worlds must have built the same model)."""

    def __init__(self, model: mujoco.MjModel, robot: str):
        root = robot_root(model, robot)
        nq = {mujoco.mjtJoint.mjJNT_FREE: 7, mujoco.mjtJoint.mjJNT_BALL: 4}
        nv = {mujoco.mjtJoint.mjJNT_FREE: 6, mujoco.mjtJoint.mjJNT_BALL: 3}
        qa, va, names = [], [], []
        for j in range(model.njnt):
            if model.body_rootid[model.jnt_bodyid[j]] != root:
                continue
            t = mujoco.mjtJoint(model.jnt_type[j])
            q0, v0 = int(model.jnt_qposadr[j]), int(model.jnt_dofadr[j])
            qa += range(q0, q0 + nq.get(t, 1))
            va += range(v0, v0 + nv.get(t, 1))
            names.append(f"{mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)}@{q0}")
        self.robot = robot
        self.qadr, self.vadr = np.array(qa), np.array(va)
        self.signature = hashlib.sha256("\n".join(names).encode()).hexdigest()[:16]

    def read(self, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
        return data.qpos[self.qadr].copy(), data.qvel[self.vadr].copy()


class Peer:
    """This world's end of the link: `robot` is the one it simulates, `ghost` the other's."""

    def __init__(self, robot: str, ghost: str, model: mujoco.MjModel, data: mujoco.MjData, listen: str | None = None,
                 connect: str | None = None, window_ns: int = WINDOW_NS, log=sys.stderr):
        if bool(listen) == bool(connect):
            raise ValueError("a peer listens or connects, one of the two")
        self.robot, self.ghost, self.window_ns, self.log = robot, ghost, window_ns, log
        self.own = Joints(model, robot)
        self.other = Joints(model, ghost)
        self.cv = threading.Condition()
        self.send_lock = threading.Lock()
        self.sock: socket.socket | None = None
        self.t_peer: int | None = None              # the other world's latest state: its time,
        self.q: np.ndarray | None = None            # its robot's positions and velocities
        self.qd: np.ndarray | None = None
        self.released_ns: int | None = None         # Asimov's gantry release, when Asimov is the other's
        self.pushes: deque = deque()
        self.closed = False
        self.waits = 0                              # steps that waited for the other world
        self.wait_s = 0.0
        self.sent = 0
        self.received = 0
        q, qd = self.own.read(data)
        self._first = self._state_msg(0, q, qd, None)
        addr = listen or connect
        host, _, port = addr.removeprefix("tcp:").rpartition(":")
        self.addr = (host or "127.0.0.1", int(port))
        self.listening = bool(listen)
        threading.Thread(target=self._link, daemon=True, name="peer").start()

    # -- the link -------------------------------------------------------------
    def _say(self, msg: str) -> None:
        print(f"peer ({self.robot}): {msg}", file=self.log, flush=True)

    def _link(self) -> None:
        try:
            if self.listening:
                srv = socket.create_server(self.addr)
                self._say(f"waiting for {WHOSE[self.ghost]} world on {self.addr[0]}:{self.addr[1]}")
                srv.settimeout(CONNECT_S)
                conn, _ = srv.accept()
                srv.close()
            else:
                deadline = time.monotonic() + CONNECT_S
                while True:
                    try:
                        conn = socket.create_connection(self.addr, timeout=5)
                        break
                    except OSError:
                        if time.monotonic() > deadline:
                            raise
                        time.sleep(0.2)
            conn.settimeout(None)
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock = conn
            self._send({"type": "hello", "robot": self.robot, "own": self.own.signature, "ghost": self.other.signature})
            self._send(self._first)
            self._say(f"linked to {WHOSE[self.ghost]} world")
            for line in conn.makefile("rb"):
                self._take(json.loads(line))
        except Exception as e:  # the run goes on alone
            self._say(f"link ended: {e}")
        finally:
            with self.cv:
                self.closed = True
                self.cv.notify_all()
            self._say(f"{WHOSE[self.ghost]} world is gone: this one runs on alone")

    def _take(self, msg: dict) -> None:
        ty = msg.get("type")
        if ty == "hello":
            if msg.get("robot") != self.ghost or msg.get("own") != self.other.signature or msg.get("ghost") != self.own.signature:
                raise RuntimeError(f"the other world is not {WHOSE[self.ghost]} in the same model: {msg}")
        elif ty == "state":
            with self.cv:
                self.q, self.qd = np.array(msg["q"]), np.array(msg["qd"])
                self.t_peer = int(msg["t"])
                if "released_ns" in msg:
                    self.released_ns = msg["released_ns"]
                self.received += 1
                self.cv.notify_all()
        elif ty == "push":
            self.pushes.append((tuple(msg["vec"]), int(msg["duration_ns"]), float(msg.get("force_n", 0.0))))

    def _send(self, msg: dict) -> None:
        sock = self.sock
        if sock is None or self.closed:
            return
        data = (json.dumps(msg, separators=(",", ":")) + "\n").encode()
        with self.send_lock:
            try:
                sock.sendall(data)
            except OSError:
                pass

    @staticmethod
    def _state_msg(t: int, q: np.ndarray, qd: np.ndarray, released_ns: int | None) -> dict:
        msg = {"type": "state", "t": int(t), "q": [round(float(x), 7) for x in q], "qd": [round(float(x), 6) for x in qd]}
        if released_ns is not None:
            msg["released_ns"] = int(released_ns)
        return msg

    # -- the world's side -----------------------------------------------------
    def send_state(self, t: int, data: mujoco.MjData, released_ns: int | None = None) -> None:
        """This world's robot after a physics step that ended at `t`."""
        q, qd = self.own.read(data)
        self._send(self._state_msg(t, q, qd, released_ns))
        self.sent += 1

    def push(self, vec, duration_ns: int, force_n: float) -> None:
        """A push on the other world's robot (the page is served by this world)."""
        self._send({"type": "push", "vec": [float(v) for v in vec], "duration_ns": int(duration_ns), "force_n": float(force_n)})

    def take_pushes(self) -> list[tuple]:
        out = []
        while self.pushes:
            out.append(self.pushes.popleft())
        return out

    def wait_until(self, t: int) -> None:
        """Before stepping to `t`: wait until the other world has its first state in and is no
        more than the window behind `t` (or has gone)."""
        with self.cv:
            if self.closed or (self.t_peer is not None and self.t_peer >= t - self.window_ns):
                return
            t0 = time.monotonic()
            said = t0
            while not self.closed and (self.t_peer is None or self.t_peer < t - self.window_ns):
                self.cv.wait(timeout=1.0)
                if time.monotonic() - said > 60:
                    said = time.monotonic()
                    other = "nothing yet" if self.t_peer is None else f"{self.t_peer / 1e9:.3f} s"
                    self._say(f"waiting at {t / 1e9:.3f} s for {WHOSE[self.ghost]} world (it is at {other})")
            self.waits += 1
            self.wait_s += time.monotonic() - t0

    def latest(self) -> tuple[np.ndarray, np.ndarray] | None:
        with self.cv:
            return None if self.q is None else (self.q, self.qd)

    def report(self) -> dict:
        return {"robot": self.robot, "ghost": self.ghost, "sent": self.sent, "received": self.received,
                "waits": self.waits, "wait_s": round(self.wait_s, 1), "window_ms": self.window_ns / 1e6,
                "peer_t_s": None if self.t_peer is None else round(self.t_peer / 1e9, 4), "closed": self.closed}

    def close(self) -> None:
        sock, self.sock = self.sock, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
                sock.close()
            except OSError:
                pass


class Ghost:
    """A rider of `bridge.sim.Sim`: the other world's robot, set from the peer's latest state before
    and after every physics step (its starting pose until the first state is in)."""

    def __init__(self, sim, peer: Peer):
        self.sim, self.peer = sim, peer
        j = peer.other
        self.qadr, self.vadr = j.qadr, j.vadr
        self.q0 = sim.data.qpos[self.qadr].copy()
        self.qd0 = np.zeros(len(self.vadr))
        sim.riders.append(self)

    def _put(self) -> None:
        st = self.peer.latest()
        q, qd = st if st is not None else (self.q0, self.qd0)
        d = self.sim.data
        d.qpos[self.qadr] = q
        d.qvel[self.vadr] = qd

    def pre_step(self) -> None:
        self._put()

    def post_step(self, dt: float) -> None:
        self._put()
