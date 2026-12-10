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
from pathlib import Path
from types import ModuleType

import mujoco
import numpy as np

from .cosim import Bridge, Options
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
                 log=sys.stderr):
        self.bridge = _V1Bridge(opts or Options())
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
        self.bridge.hello = {"node": msg.get("name"), "id": msg.get("id"), "t": t, "imu": True}
        self.bridge.t = t
        self.bridge.sim.t_ns = t
        return t + PHYSICS_NS

    def on_step(self, t_prev: int, t: int, inputs: list[dict]) -> tuple[list[dict], int]:
        self.v1_steps += 1
        frames = []
        for ev in inputs:
            if ev.get("type") != "frame":
                continue
            if int(ev["t"]) < t_prev:
                self.late_inputs += 1
            frames.append(dict(to_bridge_frame(ev), t=min(max(int(ev["t"]), t_prev), t)))
        if self.ended_ns is not None:
            return [], t + PHYSICS_NS
        if frames:
            self.last_command_ns = max(f["t"] for f in frames)
        elif (self.end_after_silence_ns is not None and self.last_command_ns is not None
              and t - self.last_command_ns >= self.end_after_silence_ns):
            self.ended_ns = t
            print(f"v1node: no command for {self.end_after_silence_ns / 1e6:g} ms since t={self.last_command_ns / 1e9:.3f} s:"
                  f" the world's run ends at {t / 1e9:.3f} s", file=self.log)
            return [], t + PHYSICS_NS
        b = self.bridge
        b.floor = t_prev
        self.queue += b.step(t, frames)
        # in time order (a node's events never go back in time): the queue holds replies of
        # several steps, which interleave when the kernel splits rounds (another node's wake)
        out = sorted((to_v1_frame(f) for f in self.queue if f["t"] <= t), key=lambda e: e["t"])
        self.queue = [f for f in self.queue if f["t"] > t]
        gyro, accel = b.sim.imu()
        out.append({"type": "signal", "t": t, "name": "imu", "value": [*gyro, *accel, IMU_TEMP_C]})
        pose = [round(float(x), 6) for x in b.sim.data.qpos[:7]]
        out.append({"type": "signal", "t": t, "name": "pose", "value": pose})
        # wake at the next physics tick, or sooner when a queued motor reply is due: a reply
        # due between two ticks would otherwise wait up to 1 ms, longer than the poll slot of a
        # controller that waits for each motor's reply before polling the next
        wake = t + PHYSICS_NS
        if self.queue:
            wake = min(wake, max(t + 1, min(int(f["t"]) for f in self.queue)))
        return out, wake

    def on_snapshot(self, t: int, path: str) -> None:
        """The kernel's snapshot (cosim-kernel --snapshot-at): the whole world, pickled. MuJoCo's
        model is not in it (`restore` loads it again, as the options build it); its data goes as
        MuJoCo's integration state (mj_getState: all that mj_step reads, exactly)."""
        sim = self.bridge.sim
        spec = mujoco.mjtState.mjSTATE_INTEGRATION
        state = np.empty(mujoco.mj_stateSize(sim.model, spec))
        mujoco.mj_getState(sim.model, sim.data, state, spec)
        trace_hash, sim.trace_hash = sim.trace_hash, None  # a hash object does not pickle: made again from the trace
        try:
            with open(path + ".part", "wb") as f:
                _Pickler(f, sim, state, self.log).dump(self)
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
        if self.out_dir is not None:
            self.bridge.write_outputs(self.out_dir)
            (self.out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        self.summary = summary
        print(json.dumps(summary, indent=2), file=self.log)


class _Pickler(pickle.Pickler):
    """The world without what cannot (or need not) be pickled: MuJoCo's model (loaded again),
    its data (as the integration state), the log stream."""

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
                   help="end the world's run after MS of virtual time without a motor command (once commands began)")
    mine, rest = p.parse_known_args(sys.argv[1:] if argv is None else argv)
    return mine, bridge_args(rest)


def main(argv: list[str] | None = None) -> int:
    from .__main__ import attach_viewer, options

    mine, a = parse_args(argv)
    node = load_node_module(mine.cosim_tools)
    silence = None if mine.end_after_silence_ms is None else int(round(mine.end_after_silence_ms * 1e6))
    world = World(options(a), a.out, silence)
    # a kernel run with --restore: go on from this node's snapshot (made with the same options)
    if os.environ.get("COSIM_RESTORE"):
        world = World.restore(os.environ["COSIM_RESTORE"], world)
    if a.viewer:
        attach_viewer(world.bridge.sim)
    node.serve(world, mine.lockstep)
    return 0


if __name__ == "__main__":
    sys.exit(main())
