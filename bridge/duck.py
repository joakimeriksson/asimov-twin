"""The Microduck in Asimov's world: Pollen Robotics' duck, in the same MuJoCo model as Asimov 1.

Its board is `sbc-emu --board microduck --dynamixel lockstep` (Pollen's own image), a node of the
same lock-step kernel. Its fifteen XL330 servos and its IMU board are on the board's servo bus,
the kernel's serial wire from that board's `dynamixel` port to this world's `duck_bus`. Its face
board's IMU and its time-of-flight sensor go to the board as signals.

All of the duck comes from a duck-sim checkout (`DUCK_SIM`, default `../duck-sim` beside this
repository), imported and not copied:

- `ducksim.world.attach` puts Pollen's MJCF into Menlo's spec, under the prefix `duck/`, after
  everything of Asimov's;
- `ducksim.world.World(model=, data=)` drives that duck: servo registers to actuators before each
  physics step, joints and electrics back into the registers after it;
- `ducksim.bus.Bus` answers the board's Dynamixel packets;
- `ducksim.senses` gives the face board's IMU and the 8 x 8 depth zones.

The world steps at Asimov's 1 ms with Asimov's solver options, which differ from duck-sim's own
(5 ms, MuJoCo's defaults); Pollen's policies stand and walk the duck in both.

Bus timing: each input carries the time its first byte was complete (`t`) and its last
(`t_end`), paced by the kernel at the wire's baud. The packets in it are answered from the
registers as they stand at the start of this world step (the state at the step's T_prev, at most
one slice old). The answer starts after the devices' return delay past `t_end`, never while an
earlier answer is still on the line; the kernel then carries it at the baud.
"""

from __future__ import annotations

import importlib
import math
import os
import sys
from pathlib import Path

PREFIX = "duck/"
PORT = "duck_bus"
#: where the duck sits when nobody says: in front of Asimov's gantry, facing across the room
DEFAULT_ORIGIN = (1.0, 0.6, -math.pi / 2)
HEAD_IMU_NS = 10_000_000      # the face board's IMU, 100 times a second
TOF_NS = 66_666_667           # the VL53L8CX, 15 frames a second (ducksim.board.TOF_HZ)
TRACE_NS = 10_000_000         # a trace row every 10 ms, as Asimov's

HEAD_IMU_SIGNAL = {
    "name": "duck_head_imu",
    "layout": ["qw", "qx", "qy", "qz", "gx", "gy", "gz", "ax", "ay", "az"],
    "units": ["1", "1", "1", "1", "rad/s", "rad/s", "rad/s", "m/s2", "m/s2", "m/s2"],
}
TOF_SIGNAL = {"name": "duck_tof", "layout": [f"z{i}" for i in range(64)], "units": ["mm"] * 64}
POSE_SIGNAL = {"name": "duck_pose", "layout": ["x", "y", "z", "qw", "qx", "qy", "qz"],
               "units": ["m", "m", "m", "1", "1", "1", "1"]}


def duck_sim_dir(path: str | os.PathLike | None = None) -> Path:
    d = Path(path or os.environ.get("DUCK_SIM") or Path(__file__).resolve().parent.parent.parent / "duck-sim")
    if not (d / "ducksim" / "world.py").is_file():
        raise SystemExit(f"bridge.duck: no duck-sim checkout at {d}: give --duck-sim DIR or set DUCK_SIM")
    return d


def ducksim(path: str | os.PathLike | None = None):
    """duck-sim's package, from its checkout. Its scene (Pollen's MJCF) is fetched there by its
    scripts/fetch-upstream.sh."""
    d = duck_sim_dir(path)
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))
    return importlib.import_module("ducksim")


def attacher(origin=DEFAULT_ORIGIN, duck_sim=None):
    """`Sim(attach=...)`: the duck into Menlo's spec at (x, y), facing yaw."""
    ducksim(duck_sim)
    from ducksim import world as W

    def attach(spec):
        W.attach(spec, prefix=PREFIX, pos=origin[:2], yaw=origin[2])

    return attach


class Duck:
    """The duck in a `bridge.sim.Sim` made with `attacher`: a rider of its physics steps, the far
    end of the board's servo bus, and its trace."""

    def __init__(self, sim, origin=DEFAULT_ORIGIN, keyframe: str = "SIT", duck_sim=None, imu_mount: str = "beta",
                 charger: bool = True):
        ducksim(duck_sim)
        import mujoco
        from ducksim import dxl, senses
        from ducksim.bus import Bus
        from ducksim.world import World

        self.sim, self.origin = sim, origin
        self.world = World(model=sim.model, data=sim.data, prefix=PREFIX, origin=origin, keyframe=keyframe,
                           imu_mount=imu_mount, charger=charger)
        self.bus = Bus(self.world.devices, self.world.lock)
        self.parser = dxl.Parser()
        self.byte_ns = int(round(self.bus.byte_time() * 1e9))
        self.head_imu = senses.HeadImu(sim.model, PREFIX)
        self.cam = senses.head_camera(sim.model, PREFIX)
        self.root = int(sim.model.body_rootid[self.world.trunk_body])
        self._depth = senses.depth_mm
        sim.riders.append(self)
        self.queue: list[tuple[int, bytes]] = []   # answers not yet sent: (start ns, bytes)
        self.line_free = 0
        self.next_imu = 0
        self.next_tof = 0
        self.packets = 0
        self.bytes_in = 0
        self.bytes_out = 0
        # the trace: the duck's own joints (the trunk's free joint first), every TRACE_NS
        m = sim.model
        names = []
        for j in range(m.njnt):
            if m.body_rootid[m.jnt_bodyid[j]] == self.root:
                name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j).removeprefix(PREFIX)
                n = {mujoco.mjtJoint.mjJNT_FREE: 7, mujoco.mjtJoint.mjJNT_BALL: 4}.get(mujoco.mjtJoint(m.jnt_type[j]), 1)
                names += [name] if n == 1 else [f"{name}.{k}" for k in range(n)]
        assert len(names) == len(self.world.hold_q), (len(names), len(self.world.hold_q))
        self.trace_cols = ["t_ns", "held", *names]
        self.trace_rows: list[str] = [",".join(self.trace_cols)]
        self.next_trace = 0
        self.fell = False
        self.z_max = 0.0
        self.shove: tuple[int, tuple[float, float, float]] | None = None   # (until ns, world-frame force N)
        self.shoves = 0

    def push(self, force: tuple[float, float, float], t_ns: int, duration_ns: int) -> None:
        """A force on the duck's trunk, world frame, for [t_ns, t_ns + duration_ns) (a live run's page)."""
        self.shove = (t_ns + duration_ns, tuple(force))
        self.shoves += 1

    # -- a rider of the world's physics steps ------------------------------
    def pre_step(self) -> None:
        self.world.pre_step()
        if self.shove is not None:
            until, f = self.shove
            on = self.sim.t_ns < until
            self.sim.data.xfrc_applied[self.world.trunk_body, :3] = f if on else (0.0, 0.0, 0.0)
            if not on:
                self.shove = None

    def post_step(self, dt: float) -> None:
        self.world.post_step(dt)
        t_ns = self.sim.t_ns
        if t_ns >= self.next_trace:
            self.next_trace = t_ns + TRACE_NS
            q = self.sim.data.qpos[self.world.hold_q]
            self.trace_rows.append(",".join([str(t_ns), "1" if self.world.held else "0", *(f"{x:.6f}" for x in q)]))
        z = float(self.sim.data.qpos[self.world.trunk_q + 2])
        self.z_max = max(self.z_max, z)
        if not self.world.held and z < 0.045 and self.z_max > 0.10:
            self.fell = True

    # -- the servo bus ------------------------------------------------------
    def serial(self, ev: dict, t_prev: int) -> None:
        """A `serial` input on `duck_bus`: answer the packets it completes. Its bytes are in from
        `t` (the first) to `t_end` (the last) evenly, as the kernel paced them; an event can hold
        more than one packet (sbc-emu sends a burst as one), and each is answered from the time
        its own last byte is in."""
        data = bytes.fromhex(ev.get("data", ""))
        self.bytes_in += len(data)
        t0 = int(ev["t"])
        step = (int(ev.get("t_end", t0)) - t0) / (len(data) - 1) if len(data) > 1 else 0
        for k in range(len(data)):
            t_end = max(t0 + round(k * step), t_prev)
            for ins in self.parser.feed(data[k:k + 1]):
                self._answer(ins, t_end)

    def _answer(self, ins, t_end: int) -> None:
        """Answer one packet whose last byte was in at `t_end`: the reply leaves once the line is
        free and the devices' turnaround is over."""
        reply, busy = self.bus.handle(ins)
        self.packets += 1
        if not reply:
            return
        wire = len(reply) * self.byte_ns
        start = max(t_end, self.line_free) + max(0, int(round(busy * 1e9)) - wire)
        self.line_free = start + wire
        self.queue.append((start, reply))
        self.bytes_out += len(reply)

    def outputs(self, t_prev: int, t: int) -> list[dict]:
        """What this step sends: answers due by `t`, the face board's IMU and the depth zones when
        their time has come, and the duck's pose."""
        out = []
        due = [q for q in self.queue if q[0] <= t]
        self.queue = [q for q in self.queue if q[0] > t]
        for start, reply in due:
            out.append({"type": "serial", "t": max(start, t_prev), "port": PORT, "data": reply.hex()})
        d = self.sim.data
        if t >= self.next_imu:
            self.next_imu = t + HEAD_IMU_NS
            out.append({"type": "signal", "t": t, "name": "duck_head_imu", "value": [round(x, 6) for x in self.head_imu.sample(d)]})
        if t >= self.next_tof:
            self.next_tof = t + TOF_NS
            out.append({"type": "signal", "t": t, "name": "duck_tof", "value": self._depth(self.sim.model, d, self.cam, self.root)})
        tq = self.world.trunk_q
        out.append({"type": "signal", "t": t, "name": "duck_pose", "value": [round(float(x), 6) for x in d.qpos[tq:tq + 7]]})
        return out

    def wake(self, t: int) -> int | None:
        return min((q[0] for q in self.queue), default=None)

    # -- the run's outputs ----------------------------------------------------
    def summary(self) -> dict:
        truth = self.world.truth()
        return {"origin": list(self.origin), "packets": self.packets, "bus_bytes_in": self.bus_bytes(),
                "trunk_end": [round(x, 4) for x in truth["trunk"]], "trunk_z_max": round(self.z_max, 4),
                "held_at_end": truth["held"], "fell": self.fell, "torque_on": sum(truth["torque"].values()),
                "soc": round(truth["soc"], 4), "answers_never_sent": len(self.queue)}

    def bus_bytes(self) -> dict:
        return {"in": self.bytes_in, "out": self.bytes_out}

    def write_outputs(self, out_dir: Path) -> None:
        (out_dir / "duck-trace.csv").write_text("\n".join(self.trace_rows) + "\n")
