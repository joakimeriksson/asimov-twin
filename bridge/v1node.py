"""python -m bridge.v1node: the MuJoCo bridge as a world node of the lock-step kernel.

    uv run --project bridge python -m bridge.v1node --lockstep tcp:127.0.0.1:PORT --out DIR \\
        [--cosim-tools DIR] [--end-after-silence-ms MS] [the bridge's options: --push-at ...]

The kernel (agent-sim-protocol's tools/cosim/kernel.py) owns the clock; this node speaks csim's
external-node protocol v1 with the co-simulation extensions (COSIM_PLAN.md, "A2 contract")
through the kernel's own `node.py`, which is imported from the agent-sim-protocol checkout
(`--cosim-tools DIR`, else $AGENT_SIM_COSIM, else ~/work/agent-sim-protocol/tools/cosim), not
copied. Without `--lockstep` it runs on stdin/stdout (a node the kernel spawns on a pipe).

What it declares in its hello: the board's six CAN buses as ports of kind `can` (same names
as sbc-emu's asimov-mcb), the signals out `imu` [gx, gy, gz, ax, ay, az, temp] (rad/s, m/s²
specific force, °C, in the `imu_in_pelvis` site's axes) and `pose` [x, y, z, qw, qx, qy, qz]
(the pelvis in the world), and no signals in: pushes stay options of the world.

Each step from T_prev to T: the commands that came in are applied at their `t` (the kernel
delivers them at or after T_prev), physics runs to T at 1 kHz, every addressed motor's reply is
stamped at its command's t + latency (0.5 ms; `--latency-us`, seeded `--jitter-us`), never
before that motor's previous reply, serialised per bus at the bit rate, and sent in the step
whose interval holds that time (a reply due after T waits for a later step). One `imu` and one
`pose` sample at T go out every step. `wake` is T + 1 ms (the physics rate), or the time of the next queued motor reply if sooner.

All of that is `bridge.cosim.Bridge`'s logic (ENCOS decoding, the motor map, the gantry release,
pushes, the trace and summary); this module only maps it onto v1. At `stop` it writes the
same outputs as `python -m bridge` (trace.csv, can.ndjson, summary.json) to `--out`.

Snapshots (agent-sim-protocol's `cosim-kernel --snapshot-at MS` / `--restore DIR`): the kernel's
`snapshot` pickles the whole world (`World.on_snapshot`; MuJoCo's data as its integration state,
the model left out); a run with `--restore` starts this node with COSIM_RESTORE set, and it goes
on from that file in a world made with the same options (`World.restore`), writing its outputs
to this run's `--out`.

`--duck X,Y,YAW`: Pollen Robotics' Microduck in the same world (`bridge.duck`, from a duck-sim
checkout: `--duck-sim DIR`, else $DUCK_SIM, else ../duck-sim), seated at (X, Y) on the floor
facing YAW (rad). The node then also declares the duck's servo bus as port `duck_bus` (kind
serial: wire it to `sbc-emu --board microduck --dynamixel lockstep`'s `dynamixel` at 1 Mbaud) and
the signals out `duck_head_imu`, `duck_tof` (wire them to that board's `head_imu` and `tof`) and
`duck_pose`; at `stop` it writes `duck-trace.csv` beside Asimov's trace.

Two runs, one world (`bridge.peer`): `--duck-ghost` makes this Asimov's world in a run of its own
(no duck ports: the duck is the other run's, set from its state), `--asimov-ghost` the duck's
world (no CAN ports, `imu` or `pose`: Asimov is the other run's, set from its state). The two
worlds link with `--peer-listen HOST:PORT` on one and `--peer HOST:PORT` on the other, send each
other their robot's joints after every physics step, and keep within `--peer-window-ms` (10) of
virtual time of each other. Linked runs do not repeat.

`--end-after-silence-ms MS`: once the board has commanded the motors, MS of virtual time with
no command ends the world's run there: physics stops, `t_end_ns` stays, and later steps are
answered with nothing. A controller that exits (the stand-still's last step powers the board
off) then ends the run as `python -m bridge` ended it when sbc-emu sent its stop, instead of
letting the motors time out and the robot fall while the kernel runs to its `until_ms`.
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import pickle
import sys
import threading
from pathlib import Path
from types import ModuleType

import mujoco
import numpy as np

from .cosim import Bridge, Options
from .peer import PeerPush
from .robot import BUS_BMS, MOTOR_BUSES
from .sim import IMU_TEMP_C

# The board's bus order (sbc-emu's rk3588::asimov_mcb::BUS_NAMES), BMS included: a port with
# nothing to say is still a port the topology may wire.
PORTS = ("can_waist_neck", "can_left_leg", BUS_BMS, "can_right_leg", "can_left_arm", "can_right_arm")
assert set(MOTOR_BUSES) | {BUS_BMS} == set(PORTS)

IMU_SIGNAL = {
    "name": "imu",
    "layout": ["gx", "gy", "gz", "ax", "ay", "az", "temp"],
    "units": ["rad/s", "rad/s", "rad/s", "m/s2", "m/s2", "m/s2", "degC"],
}
POSE_SIGNAL = {
    "name": "pose",
    "layout": ["x", "y", "z", "qw", "qx", "qy", "qz"],
    "units": ["m", "m", "m", "1", "1", "1", "1"],
}
PHYSICS_NS = 1_000_000
DEFAULT_COSIM_TOOLS = Path.home() / "work" / "agent-sim-protocol" / "tools" / "cosim"


def load_node_module(tools: str | os.PathLike | None = None) -> ModuleType:
    """agent-sim-protocol's tools/cosim/node.py, from `tools`, $AGENT_SIM_COSIM or the default
    checkout."""
    d = Path(tools or os.environ.get("AGENT_SIM_COSIM") or DEFAULT_COSIM_TOOLS)
    path = d / "node.py" if d.is_dir() else d
    if not path.is_file():
        raise SystemExit(f"v1node: no node.py at {path}: give --cosim-tools DIR (agent-sim-protocol's tools/cosim) or set AGENT_SIM_COSIM")
    spec = importlib.util.spec_from_file_location("cosim_node", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _V1Bridge(Bridge):
    """Bridge whose replies are timed from the command (t_cmd + latency) instead of from the end
    of the step that carried it: in v1 a step's outputs may be stamped anywhere inside it."""

    floor: int | None = None

    def _replies(self, t1, pending, system_replies):
        return super()._replies(t1 if self.floor is None else self.floor, pending, system_replies)


def to_bridge_frame(ev: dict) -> dict:
    """A v1 `frame` input (arbitration ID in `can_id`) as the frame dict Bridge.step takes (sbc-emu --cosim's shape, `id`)."""
    return {"bus": ev.get("port"), "t": int(ev["t"]), "id": int(ev.get("can_id", 0)), "ext": bool(ev.get("ext")),
            "rtr": bool(ev.get("rtr")), "fd": bool(ev.get("fd")) or ev.get("kind", "can") != "can",
            "brs": bool(ev.get("brs")), "data": ev.get("data", "")}


def to_v1_frame(f: dict) -> dict:
    """A Bridge reply frame as a v1 `frame` output (false booleans left out)."""
    ev = {"type": "frame", "t": int(f["t"]), "port": f["bus"], "kind": "can", "can_id": int(f["id"])}
    for k in ("ext", "rtr", "fd", "brs"):
        if f.get(k):
            ev[k] = True
    ev["data"] = f["data"]
    return ev


class World:
    """The v1 handler (duck-typed to node.Handler): one Bridge, stepped by the kernel."""

    ports = [{"name": p, "kind": "can"} for p in PORTS]
    signals_in: list[dict] = []
    signals_out = [IMU_SIGNAL, POSE_SIGNAL]
    deterministic = True

    def __init__(self, opts: Options | None = None, out_dir: Path | None = None, end_after_silence_ns: int | None = None,
                 log=sys.stderr, duck_origin: tuple[float, float, float] | None = None, duck_sim: str | None = None,
                 ghost: str | None = None):
        opts = opts or Options()
        self.duck = None
        self.ghost = ghost      # the other run's robot in this world (bridge.peer): "duck", "asimov" or None
        self.peer = None
        if ghost not in (None, "duck", "asimov"):
            raise SystemExit(f"v1node: no such robot to be the other run's: {ghost}")
        if duck_origin is None:
            if ghost:
                raise SystemExit("v1node: two linked worlds need --duck X,Y,YAW in both (the same model)")
            self.bridge = _V1Bridge(opts)
        else:
            from . import duck as D
            from .sim import Sim

            sim = Sim(heartbeat_ns=opts.heartbeat_ns, trace_every=opts.trace_every, pushes=opts.pushes,
                      attach=D.attacher(duck_origin, duck_sim))
            self.bridge = _V1Bridge(opts, sim)
            if ghost == "duck":         # Asimov's world: the duck is set from the other run, no servo bus here
                pass
            elif ghost == "asimov":     # the duck's world: Asimov is set from the other run, no CAN here
                self.duck = D.Duck(sim, duck_origin, duck_sim=duck_sim)
                self.ports = [{"name": D.PORT, "kind": "serial"}]
                self.signals_out = [D.HEAD_IMU_SIGNAL, D.TOF_SIGNAL, D.POSE_SIGNAL]
                sim.data.eq_active[sim.gantry] = 0      # the ghost's base is set, not welded
            else:
                self.duck = D.Duck(sim, duck_origin, duck_sim=duck_sim)
                self.ports = [*World.ports, {"name": D.PORT, "kind": "serial"}]
                self.signals_out = [*World.signals_out, D.HEAD_IMU_SIGNAL, D.TOF_SIGNAL, D.POSE_SIGNAL]
        self.live = None
        self.out_dir = out_dir
        self.end_after_silence_ns = end_after_silence_ns
        self.log = log
        self.queue: list[dict] = []  # replies due after the step that made them
        self.last_command_ns: int | None = None
        self.ended_ns: int | None = None
        self.summary: dict | None = None
        self.v1_steps = 0
        self.late_inputs = 0
        self.restored = False

    def on_hello(self, msg: dict) -> int:
        t = int(msg.get("t", 0))
        if self.restored:
            # the snapshot's hello, at its t: the world goes on as it was (the kernel keeps its wake)
            return t + PHYSICS_NS
        if self.live is not None:
            self.live.slice_ns = msg.get("slice_ns")
        self.bridge.hello = {"node": msg.get("name"), "id": msg.get("id"), "t": t, "imu": True}
        self.bridge.t = t
        self.bridge.sim.t_ns = t
        return t + PHYSICS_NS

    def on_step(self, t_prev: int, t: int, inputs: list[dict]) -> tuple[list[dict], int]:
        self.v1_steps += 1
        frames = []
        for ev in inputs:
            if self.duck is not None and ev.get("type") == "serial" and ev.get("port") == "duck_bus":
                if int(ev["t"]) < t_prev:
                    self.late_inputs += 1
                self.duck.serial(ev, t_prev)
                continue
            if ev.get("type") == "serial":   # the duck's console, wired back to a live world: the page has it
                continue
            if ev.get("type") != "frame":
                continue
            if int(ev["t"]) < t_prev:
                self.late_inputs += 1
            frames.append(dict(to_bridge_frame(ev), t=min(max(int(ev["t"]), t_prev), t)))
        if self.ended_ns is not None:
            return [], t + PHYSICS_NS
        if frames:
            self.last_command_ns = max(f["t"] for f in frames)
        elif (self.duck is None and self.ghost is None and self.end_after_silence_ns is not None
              and self.last_command_ns is not None and t - self.last_command_ns >= self.end_after_silence_ns):
            self.ended_ns = t
            print(f"v1node: no command for {self.end_after_silence_ns / 1e6:g} ms since t={self.last_command_ns / 1e9:.3f} s:"
                  f" the world's run ends at {t / 1e9:.3f} s", file=self.log)
            return [], t + PHYSICS_NS
        b = self.bridge
        b.floor = t_prev
        if self.peer is not None:
            # not more than the window ahead of the other run; then the pushes its page sent
            self.peer.wait_until(t)
            for vec, dur, f in self.peer.take_pushes():
                if self.ghost == "duck":
                    b.sim.pushes.append(PeerPush(t_ns=t, vec=vec, duration_ns=dur, force_n=f))
                elif self.duck is not None:
                    self.duck.push(vec, t, dur)
        steps = b.sim.steps
        self.queue += b.step(t, frames)
        if self.peer is not None:
            if b.sim.steps != steps:
                self.peer.send_state(b.sim.t_ns, b.sim.data, b.sim.released_ns if self.ghost == "duck" else None)
            if self.ghost == "asimov":
                b.sim.released_ns = self.peer.released_ns
        # in time order (a node's events never go back in time): the queue holds replies of
        # several steps, which interleave when the kernel splits rounds (another node's wake)
        out = sorted((to_v1_frame(f) for f in self.queue if f["t"] <= t), key=lambda e: e["t"])
        self.queue = [f for f in self.queue if f["t"] > t]
        if self.ghost != "asimov":
            gyro, accel = b.sim.imu()
            out.append({"type": "signal", "t": t, "name": "imu", "value": [*gyro, *accel, IMU_TEMP_C]})
            pose = [round(float(x), 6) for x in b.sim.data.qpos[:7]]
            out.append({"type": "signal", "t": t, "name": "pose", "value": pose})
        # wake at the next physics tick, or sooner when a queued motor reply is due: a reply
        # due between two ticks would otherwise wait up to 1 ms, longer than the poll slot of a
        # controller that waits for each motor's reply before polling the next
        if self.duck is not None:
            out += self.duck.outputs(t_prev, t)
            out.sort(key=lambda e: e["t"])
        if self.live is not None:
            out += self.live.tick(t_prev, t)
            out.sort(key=lambda e: e["t"])
        wake = t + PHYSICS_NS
        if self.queue:
            wake = min(wake, max(t + 1, min(int(f["t"]) for f in self.queue)))
        if self.duck is not None and self.duck.wake(t) is not None:
            wake = min(wake, max(t + 1, self.duck.wake(t)))
        if self.live is not None and self.live.wake(t) is not None:
            wake = min(wake, max(t + 1, self.live.wake(t)))
        return out, wake

    def link(self, listen: str | None = None, connect: str | None = None, window_ms: float = 10.0) -> None:
        """Link this world to the other run's (bridge.peer): its robot becomes a ghost here."""
        from .peer import Ghost, Peer

        if self.ghost is None:
            raise SystemExit("v1node: --peer and --peer-listen need --duck-ghost or --asimov-ghost")
        sim = self.bridge.sim
        own = "asimov" if self.ghost == "duck" else "duck"
        self.peer = Peer(own, self.ghost, sim.model, sim.data, listen=listen, connect=connect,
                         window_ns=int(round(window_ms * 1e6)), log=self.log)
        Ghost(sim, self.peer)
        self.deterministic = False

    def go_live(self, addr: str, run_dir: Path, static_dir: Path, duck_sim: str | None = None, moments: Path | None = None,
                duck_camera: str | None = None, duck_identity: str | None = None, also: list[Path] | None = None,
                record: str | None = None) -> None:
        """Serve the systems view live (viz/demo/live.py) and take the page's controls: the duck's
        console as port `duck_console` (wired to the duck board's console), pushes on both robots.
        A live run does not repeat: the page's inputs come at whatever virtual time they reach it."""
        sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "viz" / "demo"))
        import live as L

        if self.duck is None:
            raise SystemExit("v1node: --live needs --duck (the page drives the duck)")
        self.ports = [*self.ports, {"name": L.PORT, "kind": "serial"}]
        self.deterministic = False
        title = None
        if self.peer is not None:
            title = (f"ASIMOV 1 + MICRODUCK · live · two lock-step runs, one MuJoCo world, clocks within "
                     f"{self.peer.window_ns / 1e6:g} ms")
        self.live = L.Live(addr, self.bridge.sim, self.duck, run_dir, static_dir, self.duck.origin, duck_sim, log=self.log,
                           moments=moments, duck_camera=duck_camera, duck_identity=Path(duck_identity) if duck_identity else None,
                           also=also or [], peer=self.peer, record=Path(record) if record else None,
                           **({"title": title} if title else {}))

    def on_snapshot(self, t: int, path: str) -> None:
        """The kernel's snapshot (cosim-kernel --snapshot-at): the whole world, pickled. MuJoCo's
        model is not in it (`restore` loads it again, as the options build it); its data goes as
        MuJoCo's integration state (mj_getState: all that mj_step reads, exactly). A live or a
        linked run is not saved: it does not repeat (its page or the other run feeds it), and its
        server and sockets do not pickle."""
        if self.live is not None or self.peer is not None:
            raise RuntimeError("a live or linked run is not saved: it does not repeat")
        sim = self.bridge.sim
        spec = mujoco.mjtState.mjSTATE_INTEGRATION
        state = np.empty(mujoco.mj_stateSize(sim.model, spec))
        mujoco.mj_getState(sim.model, sim.data, state, spec)
        trace_hash, sim.trace_hash = sim.trace_hash, None  # a hash object does not pickle: made again from the trace
        try:
            with open(path + ".part", "wb") as f:
                _Pickler(f, sim, state, self.log).dump(self)
        except BaseException:
            Path(path + ".part").unlink(missing_ok=True)
            raise
        finally:
            sim.trace_hash = trace_hash
        os.replace(path + ".part", path)
        print(f"v1node: snapshot at {t / 1e9:.3f} s -> {path}", file=self.log)

    @classmethod
    def restore(cls, path: str, fresh: "World") -> "World":
        """The world saved by `on_snapshot`, into `fresh`'s MuJoCo model (a world made with the
        same options: the model and its linkages come from them)."""
        sim = fresh.bridge.sim
        with open(path, "rb") as f:
            world = _Unpickler(f, sim, fresh.log).load()
        ws = world.bridge.sim
        ws.trace_hash = hashlib.sha256(ws.trace.getvalue().encode())
        ws.on_step = sim.on_step
        # where this run writes its outputs is this run's (the rest is the snapshot's)
        world.log, world.out_dir = fresh.log, fresh.out_dir
        world.restored = True
        print(f"v1node: restored {path} at {ws.t_ns / 1e9:.3f} s", file=world.log)
        return world

    def on_stop(self, t: int, reason: str) -> None:
        summary = self.bridge.summary()
        summary["v1"] = {"kernel_stop_ns": t, "reason": reason, "steps": self.v1_steps, "ended_ns": self.ended_ns,
                         "replies_never_sent": len(self.queue), "late_inputs": self.late_inputs}
        if self.duck is not None:
            summary["duck"] = self.duck.summary()
        if self.peer is not None:
            summary["peer"] = self.peer.report()
            self.peer.close()
        if self.out_dir is not None:
            self.bridge.write_outputs(self.out_dir)
            if self.duck is not None:
                self.duck.write_outputs(self.out_dir)
            (self.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        self.summary = summary
        print(json.dumps(summary, indent=2), file=self.log)


_LOCKS = (type(threading.Lock()), type(threading.RLock()))


class _Pickler(pickle.Pickler):
    """The world without what cannot (or need not) be pickled: MuJoCo's model (loaded again),
    its data (as the integration state), the log stream; with the duck, its locks (made anew) and
    the model of Pollen's scene it places itself from (loaded again when wanted)."""

    def __init__(self, f, sim, state, log):
        super().__init__(f, protocol=pickle.HIGHEST_PROTOCOL)
        self.sim, self.state, self.log = sim, state, log

    def persistent_id(self, obj):
        if obj is self.sim.model:
            return ("model",)
        if obj is self.sim.data:
            return ("data", self.state)
        if obj is self.log or obj is sys.stderr or obj is sys.stdout:
            return ("log",)
        if isinstance(obj, _LOCKS):
            return ("lock", isinstance(obj, _LOCKS[1]))
        if isinstance(obj, mujoco.MjModel):
            return ("scene-model",)
        return None


class _Unpickler(pickle.Unpickler):
    def __init__(self, f, sim, log):
        super().__init__(f)
        self.sim, self.log = sim, log

    def persistent_load(self, pid):
        if pid[0] == "model":
            return self.sim.model
        if pid[0] == "data":
            m, d, spec = self.sim.model, self.sim.data, mujoco.mjtState.mjSTATE_INTEGRATION
            mujoco.mj_setState(m, d, pid[1], spec)
            # the derived quantities (sensors, contacts) of that state; mj_forward leaves the
            # integration state as it was (set again all the same)
            mujoco.mj_forward(m, d)
            mujoco.mj_setState(m, d, pid[1], spec)
            return d
        if pid[0] == "log":
            return self.log
        if pid[0] == "lock":
            return threading.RLock() if pid[1] else threading.Lock()
        if pid[0] == "scene-model":
            return None
        raise pickle.UnpicklingError(f"unknown persistent id {pid!r}")


def parse_args(argv: list[str] | None = None) -> tuple[argparse.Namespace, argparse.Namespace]:
    """This node's own options, and the bridge's (`python -m bridge`'s parser, reused)."""
    from .__main__ import parse_args as bridge_args

    p = argparse.ArgumentParser(prog="python -m bridge.v1node", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter, add_help=True)
    p.add_argument("--lockstep", metavar="ADDR", help="the kernel's address, tcp:HOST:PORT or unix:PATH (default: stdin/stdout)")
    p.add_argument("--cosim-tools", metavar="DIR", help="agent-sim-protocol's tools/cosim (node.py); default $AGENT_SIM_COSIM or "
                   f"{DEFAULT_COSIM_TOOLS}")
    p.add_argument("--end-after-silence-ms", type=float, metavar="MS",
                   help="end the world's run after MS of virtual time without a motor command (once commands began; "
                        "not with --duck or a ghost: that world runs on, and a linked run needs its time)")
    p.add_argument("--duck", metavar="X,Y,YAW", help="Pollen's Microduck in the world too, seated at (X, Y) m facing YAW rad (bridge.duck)")
    p.add_argument("--duck-sim", metavar="DIR", help="the duck-sim checkout (default $DUCK_SIM, else ../duck-sim)")
    p.add_argument("--live", metavar="HOST:PORT", help="with --duck: serve the systems view live here (viz/demo/live.py), "
                   "the duck's console as port duck_console for the page's gamepad; the run no longer repeats")
    p.add_argument("--live-run-dir", metavar="DIR", help="the kernel's run directory, whose events.ndjson the page shows (default OUT/run)")
    p.add_argument("--live-moments", metavar="FILE", help="more key-moment patterns for the live page (a JSON list, as viz/demo/build.py --moments)")
    p.add_argument("--live-duck-camera", metavar="HOST:PORT", help="with --live: the duck's camera sensor sees the world from here "
                   "(sbc-emu --camera-feed tcp:HOST:PORT --lockstep-live on the duck)")
    p.add_argument("--live-record", metavar="FILE", help="with --live: append both robots' pose every 10 ms of virtual "
                   "time to FILE (the render model's qpos; FILE.json says how to read it), to film the run afterwards")
    p.add_argument("--live-also", metavar="DIR", action="append", default=[],
                   help="with --live: another run's directory whose events the page shows too (the other run of two linked worlds)")
    g = p.add_mutually_exclusive_group()
    g.add_argument("--duck-ghost", action="store_true", help="Asimov's world of two linked runs: the duck is the other run's (bridge.peer)")
    g.add_argument("--asimov-ghost", action="store_true", help="the duck's world of two linked runs: Asimov is the other run's (bridge.peer)")
    p.add_argument("--peer-listen", metavar="HOST:PORT", help="link to the other run's world: wait for it here")
    p.add_argument("--peer", metavar="HOST:PORT", help="link to the other run's world: connect to it here")
    p.add_argument("--peer-window-ms", type=float, default=10.0, metavar="MS",
                   help="neither linked world more than MS of virtual time ahead of the other (default 10)")
    p.add_argument("--live-duck-identity", metavar="FILE", help="with --live: serve Pollen's console at /duck-console/ through the "
                   "duck's gateway on 127.0.0.1:9443 (sbc-emu --wifi-fwd), its setup code from this --identity file")
    mine, rest = p.parse_known_args(sys.argv[1:] if argv is None else argv)
    return mine, bridge_args(rest)


def main(argv: list[str] | None = None) -> int:
    from .__main__ import attach_viewer, options

    mine, a = parse_args(argv)
    node = load_node_module(mine.cosim_tools)
    silence = None if mine.end_after_silence_ms is None else int(round(mine.end_after_silence_ms * 1e6))
    duck = None
    if mine.duck is not None:
        try:
            duck = tuple(float(v) for v in mine.duck.split(","))
            assert len(duck) == 3
        except (ValueError, AssertionError):
            raise SystemExit(f"v1node: --duck {mine.duck}: expected X,Y,YAW")
    ghost = "duck" if mine.duck_ghost else "asimov" if mine.asimov_ghost else None
    world = World(options(a), a.out, silence, duck_origin=duck, duck_sim=mine.duck_sim, ghost=ghost)
    # a kernel run with --restore: go on from this node's snapshot (made with the same options)
    if os.environ.get("COSIM_RESTORE"):
        world = World.restore(os.environ["COSIM_RESTORE"], world)
    if mine.peer or mine.peer_listen:
        world.link(listen=mine.peer_listen, connect=mine.peer, window_ms=mine.peer_window_ms)
    if mine.live:
        world.go_live(mine.live, Path(mine.live_run_dir or (a.out / "run")), Path(a.out) / "live-static", mine.duck_sim,
                      Path(mine.live_moments) if mine.live_moments else None, mine.live_duck_camera, mine.live_duck_identity,
                      also=[Path(d) for d in mine.live_also], record=mine.live_record)
    if a.viewer:
        attach_viewer(world.bridge.sim)
    node.serve(world, mine.lockstep)
    return 0


if __name__ == "__main__":
    sys.exit(main())
