"""The lock-step co-simulator: the server side of sbc-emu's NDJSON link.

Protocol (frozen; the emulator connects, the bridge listens):
  emu -> {"v":1,"op":"hello","node":..,"time_unit":"ns","period_ns":P,"t":t0,"buses":[..][,"imu":"i2c7"]}
  cosim -> {"v":1,"op":"hello","period_ns":1000000}
  emu -> {"op":"step","t":t1,"out":[frame..]}     frames sent in (t0, t1]
  cosim -> {"op":"done","t":t1,"in":[frame..][,"imu":sample]}    each in-frame t >= t1
  emu -> {"op":"stop","t":..}
Frame: {"bus":..,"t":ns,"id":n,"ext":b,"rtr":b,"fd":b,"brs":b,"data":"lowercase hex"}.
Unknown fields are ignored; missing booleans are false.

IMU (phase 5, the board's LSM6DSV on I2C7): only if the emulator's hello has
a truthy "imu" field, every done carries
  "imu":{"t":t1,"gyro":[gx,gy,gz],"accel":[ax,ay,az],"temp":25.0}
sampled at t1: gyro in rad/s, accel in m/s^2 as specific force (at rest
about +9.81 on the up axis), rounded to 6 decimals, in the axes of the
MuJoCo site `imu_in_pelvis` (assumed to be the chip's; its real mounting
rotation is unknown). Also sent while on the gantry (readings ~ gravity).
Without "imu" in the hello, done is exactly as before.

Each step: the commands in `out` are applied (in time order), physics runs
to t1, and every motor that was addressed answers with its state at t1.
A reply leaves at max(t1, t_cmd + latency [+ seeded jitter]), never before
that motor's previous reply, and replies on one bus are serialised by
their frame time at the bus bit rate. Everything is deterministic.
"""

from __future__ import annotations

import json
import math
import random
import socket
from dataclasses import dataclass, field
from pathlib import Path

from . import encos
from .bms import JbdBms
from .robot import BUS_BITRATE, BUS_BMS, MOTOR_BUSES
from .sim import IMU_TEMP_C, Motor, Push, Sim

PERIOD_NS = 1_000_000
DEFAULT_LATENCY_NS = 500_000
DEFAULT_RELEASE_DELAY_NS = 500_000_000

BUS_ORDER = {b: i for i, b in enumerate(MOTOR_BUSES + (BUS_BMS,))}


def dumps(obj) -> str:
    return json.dumps(obj, separators=(",", ":"))


def frame_ns(bus: str, dlc: int) -> int:
    """Time a classic CAN data frame with an 11-bit ID occupies the bus, plus
    interframe space: 44 + 8*dlc bits + 3 (bit stuffing ignored)."""
    return (47 + 8 * dlc) * 1_000_000_000 // BUS_BITRATE.get(bus, 1_000_000)


def make_frame(bus: str, t: int, can_id: int, data: bytes) -> dict:
    return {"bus": bus, "t": t, "id": can_id, "ext": False, "rtr": False, "fd": False, "brs": False, "data": data.hex()}


@dataclass
class Options:
    latency_ns: int = DEFAULT_LATENCY_NS
    jitter_ns: int = 0  # extra uniform [0, jitter] ns per reply, seeded
    seed: int = 0
    gantry: bool = False  # never release the base
    release_at_ns: int | None = None  # release at this virtual time
    release_delay_ns: int = DEFAULT_RELEASE_DELAY_NS  # after every leg motor is enabled
    heartbeat_ns: int = encos.HEARTBEAT_TIMEOUT_NS
    trace_every: int = 10  # trace row every N physics steps (N ms)
    pushes: tuple[Push, ...] = ()  # force on the pelvis, world frame
    period_ns: int = PERIOD_NS  # lock-step exchange period; physics stays at 1 kHz (TIMESTEP)
    bms: bool = False  # answer the battery bus as a JBD-protocol BMS (bridge/bms.py)
    linkages: tuple[tuple[int, int, float, float], ...] = ()  # (CAN id A, CAN id B, k1, k2): Sim.set_linkage
    motor_offsets: tuple[tuple[int, float], ...] = ()  # (CAN id, rad): joint = motor + offset


@dataclass
class Counters:
    steps: int = 0
    frames_out: int = 0  # emu -> bridge
    frames_in: int = 0  # bridge -> emu
    mit: int = 0
    queries: int = 0
    system: int = 0
    bms: int = 0  # battery queries answered
    ignored: int = 0  # other buses, unknown IDs, ext/rtr/fd, unsupported modes
    unsupported_modes: dict = field(default_factory=dict)


class Bridge:
    """Protocol state machine around one Sim. Feed it parsed messages with handle()."""

    def __init__(self, opts: Options | None = None, sim: Sim | None = None):
        self.opts = opts or Options()
        self.sim = sim or Sim(heartbeat_ns=self.opts.heartbeat_ns, trace_every=self.opts.trace_every, pushes=self.opts.pushes)
        by_id = {m.spec.can_id: m for m in self.sim.motors}
        for a, b, k1, k2 in self.opts.linkages:
            self.sim.set_linkage(by_id[a], by_id[b], k1, k2)
        for can_id, off in self.opts.motor_offsets:
            for m in self.sim.motors:
                if m.spec.can_id == can_id:
                    self.sim.zero[m.index] = off  # the motor reads joint - offset (joint = motor + offset)
        self.rng = random.Random(self.opts.seed)
        self.hello: dict | None = None
        self.t = 0  # the emulator's virtual time at the last step boundary
        self.bus_free = {b: 0 for b in BUS_ORDER}
        self.bms = JbdBms() if self.opts.bms else None
        self.n = Counters()
        self.stopped = False
        self.canlog: list[str] = []

    # -- protocol -----------------------------------------------------------
    def handle(self, msg: dict) -> dict | None:
        op = msg.get("op")
        if op == "hello":
            self.hello = msg
            self.t = int(msg.get("t", 0))
            self.sim.t_ns = self.t
            return {"v": 1, "op": "hello", "period_ns": self.opts.period_ns}
        if op == "step":
            t1 = int(msg["t"])
            done = {"op": "done", "t": t1, "in": self.step(t1, msg.get("out") or [])}
            if self.hello and self.hello.get("imu"):
                gyro, accel = self.sim.imu()
                done["imu"] = {"t": t1, "gyro": gyro, "accel": accel, "temp": IMU_TEMP_C}
            return done
        if op == "stop":
            self.stopped = True
            return None
        return None  # unknown ops are ignored

    def step(self, t1: int, out: list[dict]) -> list[dict]:
        self.n.steps += 1
        pending: list[tuple[int, Motor, str, int]] = []  # (t_cmd, motor, kind, query code)
        system_replies: list[tuple[int, str, int, bytes]] = []
        for k, f in sorted(enumerate(out), key=lambda kf: (int(kf[1].get("t", t1)), kf[0])):
            self.n.frames_out += 1
            self._log("out", f)
            self._command(f, t1, pending, system_replies)
        self._maybe_release(t1)
        self.sim.advance_to(t1)
        self.t = t1
        return self._replies(t1, pending, system_replies)

    # -- commands -------------------------------------------------------------
    def _command(self, f: dict, t1: int, pending: list, system_replies: list) -> None:
        bus = f.get("bus")
        t = int(f.get("t", t1))
        if bus == BUS_BMS and self.bms is not None and f.get("rtr") and not f.get("ext"):
            data = self.bms.answer(int(f["id"]))
            if data is None:
                self.n.ignored += 1
            else:
                self.n.bms += 1
                system_replies.append((t, bus, int(f["id"]), data))
            return
        if bus not in BUS_ORDER or bus == BUS_BMS or f.get("ext") or f.get("rtr") or f.get("fd"):
            self.n.ignored += 1
            return
        can_id = int(f["id"])
        data = bytes.fromhex(f.get("data", ""))
        if can_id == encos.SYSTEM_ID:
            self.n.system += 1
            self._system(bus, t, data, system_replies)
            return
        m = self.sim.by_addr.get((bus, can_id))
        if m is None:
            self.n.ignored += 1
            return
        if encos.is_mit(data):
            self.n.mit += 1
            self.sim.command(m, encos.decode_mit(data, m.ranges), t)
            pending.append((t, m, "mit", 0))
        elif encos.is_query(data):
            self.n.queries += 1
            pending.append((t, m, "query", data[1]))
        else:
            mode = data[0] >> 5 if data else -1
            self.n.unsupported_modes[mode] = self.n.unsupported_modes.get(mode, 0) + 1
            self.n.ignored += 1

    def _system(self, bus: str, t: int, data: bytes, out: list) -> None:
        """0x7FF frames [M §7-8]: query ID (every motor on the bus answers) and set zero."""
        if len(data) < 4 or data[2] != encos.SYS_HOST:
            return
        motors = [m for m in self.sim.motors if m.spec.bus == bus]
        if data[0] == 0xFF and data[1] == 0xFF and data[3] == encos.SYS_QUERY_ID:
            for m in motors:
                out.append((t, bus, encos.SYSTEM_ID, encos.encode_query_id_reply(m.spec.can_id)))
        elif data[3] == encos.SYS_SET_ZERO:
            target = (data[0] << 8) | data[1]
            for m in motors:
                if m.spec.can_id == target:
                    self.sim.set_zero(m)
                    out.append((t, bus, encos.SYSTEM_ID, encos.encode_set_zero_reply(target, True)))

    def _maybe_release(self, t1: int) -> None:
        """Release at the first step boundary at or after the release time."""
        s = self.sim
        if not s.pinned or self.opts.gantry:
            return
        if self.opts.release_at_ns is not None:
            at = self.opts.release_at_ns
        else:
            legs = [m for m in s.motors if m.spec.is_leg]
            if any(m.enabled_ns is None for m in legs):
                return
            at = max(m.enabled_ns for m in legs) + self.opts.release_delay_ns
        if s.t_ns >= at:
            s.release()

    # -- replies --------------------------------------------------------------
    def _latency(self) -> int:
        j = self.rng.randint(0, self.opts.jitter_ns) if self.opts.jitter_ns > 0 else 0
        return self.opts.latency_ns + j

    def _replies(self, t1: int, pending: list, system_replies: list) -> list[dict]:
        ready: list[tuple[int, str, int, bytes]] = []
        for t_cmd, m, kind, code in pending:
            fb = self.sim.feedback(m)
            if kind == "mit":
                data = encos.encode_type1(fb, m.ranges)  # [M §9.1.1]: MIT always answers type 1
            else:
                power = abs(float(self.sim.tau[m.index]) * fb.velocity)
                data = encos.encode_query_reply(code, m.ranges, fb, power)
                if data is None:
                    continue
            t = max(t1, t_cmd + self._latency(), m.last_reply_ns)
            m.last_reply_ns = t
            ready.append((t, m.spec.bus, m.spec.can_id, data))
        for t_cmd, bus, can_id, data in system_replies:
            ready.append((max(t1, t_cmd + self._latency()), bus, can_id, data))
        frames = []
        for t, bus, can_id, data in sorted(ready, key=lambda r: (r[0], BUS_ORDER[r[1]], r[2])):
            t = max(t, self.bus_free[bus])
            self.bus_free[bus] = t + frame_ns(bus, len(data))
            f = make_frame(bus, t, can_id, data)
            self._log("in", f)
            frames.append(f)
        frames.sort(key=lambda f: (f["t"], BUS_ORDER[f["bus"]], f["id"]))
        self.n.frames_in += len(frames)
        return frames

    def _log(self, direction: str, f: dict) -> None:
        self.canlog.append(dumps({"dir": direction, **f}))

    # -- outputs --------------------------------------------------------------
    def summary(self) -> dict:
        s = self.sim
        st = s.stats

        def z(x: float) -> float | None:  # None until this world's pelvis was free (a ghost's never is)
            return round(x, 6) if s.released_ns is not None and math.isfinite(x) else None

        return {
            "node": (self.hello or {}).get("node"),
            "t_end_ns": self.t,
            "physics_steps": s.steps,
            "released_ns": s.released_ns,
            "pelvis_z_min": z(st.pelvis_z_min),
            "pelvis_z_max": z(st.pelvis_z_max),
            "pelvis_z_min_after_release": z(st.pelvis_z_min),
            "pelvis_z_end": round(float(s.data.qpos[2]), 6),
            "fell": st.fell,
            "pushes": [{"t_ns": p.t_ns, "force_n": p.force_n, "dir": p.dir, "duration_ns": p.duration_ns} for p in s.pushes],
            "trace_rows": st.rows,
            "trace_sha256": s.trace_hash.hexdigest(),
            "lockstep_steps": self.n.steps,
            "frames_from_emu": self.n.frames_out,
            "frames_to_emu": self.n.frames_in,
            "mit_commands": self.n.mit,
            "queries": self.n.queries,
            "system_frames": self.n.system,
            **({"bms_queries": self.n.bms} if self.bms is not None else {}),
            "ignored_frames": self.n.ignored,
            "unsupported_modes": {str(k): v for k, v in sorted(self.n.unsupported_modes.items())},
            "options": {
                "latency_ns": self.opts.latency_ns,
                "jitter_ns": self.opts.jitter_ns,
                "seed": self.opts.seed,
                "gantry": self.opts.gantry,
                "release_at_ns": self.opts.release_at_ns,
                "release_delay_ns": self.opts.release_delay_ns,
            },
        }

    def write_outputs(self, out_dir: Path) -> dict:
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "trace.csv").write_text(self.sim.trace.getvalue())
        (out_dir / "can.ndjson").write_text("".join(line + "\n" for line in self.canlog))
        summary = self.summary()
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        return summary


# ---------------------------------------------------------------------------
# TCP server
# ---------------------------------------------------------------------------


def serve_connection(conn: socket.socket, bridge: Bridge) -> None:
    """Run one session on an accepted socket until stop or EOF."""
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    rfile = conn.makefile("rb")
    try:
        for raw in rfile:
            line = raw.strip()
            if not line:
                continue
            reply = bridge.handle(json.loads(line))
            if reply is not None:
                conn.sendall((dumps(reply) + "\n").encode())
            if bridge.stopped:
                break
    finally:
        rfile.close()


def listen(host: str, port: int) -> socket.socket:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    return srv
