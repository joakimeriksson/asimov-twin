"""bridge.v1node: the bridge as a v1 world node of the lock-step kernel (COSIM_PLAN.md, A2)."""

import json
import os
import socket
import threading
from pathlib import Path

import pytest

from bridge import encos, standing
from bridge.cosim import Options
from bridge.robot import MOTORS
from bridge.v1node import PORTS, World, load_node_module, main, to_bridge_frame, to_v1_frame

from .model import needs_model

MS = 1_000_000
# a checkout of agent-sim-protocol: $AGENT_SIM_PROTOCOL, or ~/work/agent-sim-protocol
TOOLS = Path(os.environ.get("AGENT_SIM_PROTOCOL") or Path.home() / "work" / "agent-sim-protocol") / "tools" / "cosim"


def mit_frames(t: int) -> list[dict]:
    """One standing-pose MIT command per motor, all at t (as the kernel delivers them)."""
    out = []
    for m in MOTORS:
        data = encos.encode_mit(standing.command(m.joint), encos.MODELS[m.model])
        out.append({"type": "frame", "t": t, "port": m.bus, "kind": "can", "can_id": m.can_id, "data": data.hex()})
    return out


def quiet(**kw) -> World:
    return World(Options(**kw), log=open("/dev/null", "w"))


@needs_model
def test_hello_declares_the_boards_buses_and_the_signals():
    w = quiet()
    assert w.on_hello({"type": "hello", "proto": 1, "id": 2, "name": "world", "t": 0}) == MS
    assert [p["name"] for p in w.ports] == list(PORTS) and {p["kind"] for p in w.ports} == {"can"}
    assert [s["name"] for s in w.signals_out] == ["imu", "pose"] and w.signals_in == []
    assert all(len(s["layout"]) == 7 == len(s["units"]) for s in w.signals_out)


@needs_model
def test_replies_are_stamped_at_command_plus_latency_inside_the_step():
    w = quiet()
    w.on_hello({"t": 0})
    out, wake = w.on_step(0, MS, [])
    assert wake == 2 * MS and [e["name"] for e in out] == ["imu", "pose"]
    assert all(e["t"] == MS for e in out)
    out, wake = w.on_step(MS, 2 * MS, mit_frames(MS))
    frames = [e for e in out if e["type"] == "frame"]
    # six replies on a leg's bus, 111 us apart from 1.5 ms: the last ones are due after T and wait
    assert len(frames) + len(w.queue) == len(MOTORS) and w.queue
    assert wake == min(f["t"] for f in w.queue) < 3 * MS  # woken for the queued replies, not the tick
    assert all(MS <= e["t"] <= 2 * MS for e in out)
    # the first reply on each bus at command + 0.5 ms, the rest serialised at the bit rate
    first = {}
    for f in frames:
        first.setdefault(f["port"], f["t"])
    assert set(first.values()) == {MS + 500_000}
    assert all(set(f) == {"type", "t", "port", "kind", "can_id", "data"} for f in frames)
    imu = [e for e in out if e.get("name") == "imu"][0]
    assert len(imu["value"]) == 7 and sum(a * a for a in imu["value"][3:6]) > 25  # gravity is in it (the site's axes)


@needs_model
def test_a_reply_due_after_the_step_waits_for_a_later_one():
    w = quiet()
    w.on_hello({"t": 0})
    out, _ = w.on_step(0, 200_000, mit_frames(0))  # a short step: replies are due at 0.5 ms
    assert [e for e in out if e["type"] == "frame"] == []
    out, _ = w.on_step(200_000, 600_000, [])
    frames = [e for e in out if e["type"] == "frame"]
    assert frames and all(200_000 <= f["t"] <= 600_000 for f in frames)
    out, _ = w.on_step(600_000, 2 * MS, [])
    assert len(frames) + len([e for e in out if e["type"] == "frame"]) == len(MOTORS)
    assert w.queue == []


@needs_model
def test_silence_ends_the_worlds_run():
    w = World(Options(), end_after_silence_ns=3 * MS, log=open("/dev/null", "w"))
    w.on_hello({"t": 0})
    w.on_step(0, MS, mit_frames(0))
    for k in range(1, 6):
        out, wake = w.on_step(k * MS, (k + 1) * MS, [])
    assert w.ended_ns == 3 * MS and out == [] and wake == 7 * MS
    assert w.bridge.summary()["t_end_ns"] == 2 * MS


def test_frames_map_both_ways():
    ev = {"type": "frame", "t": 5, "port": "can_left_leg", "kind": "can", "can_id": 3, "ext": True, "data": "01"}
    f = to_bridge_frame(ev)
    assert f == {"bus": "can_left_leg", "t": 5, "id": 3, "ext": True, "rtr": False, "fd": False, "brs": False, "data": "01"}
    assert to_v1_frame(f) == ev
    assert to_bridge_frame(dict(ev, kind="eth"))["fd"]  # not CAN: the bridge ignores it


@needs_model
@pytest.mark.skipif(not (TOOLS / "node.py").is_file(), reason="agent-sim-protocol checkout not found")
def test_cli_against_a_kernel_on_a_socket(tmp_path):
    """`python -m bridge.v1node --lockstep tcp:...`: the node connects; this test plays the kernel."""
    srv = socket.create_server(("127.0.0.1", 0))
    srv.settimeout(60)
    port = srv.getsockname()[1]
    rc = []
    args = ["--lockstep", f"tcp:127.0.0.1:{port}", "--cosim-tools", str(TOOLS), "--out", str(tmp_path), "--release-at", "0.05"]
    th = threading.Thread(target=lambda: rc.append(main(args)))
    th.start()
    conn, _ = srv.accept()
    conn.settimeout(60)
    f = conn.makefile("rw")

    def call(msg):
        f.write(json.dumps(msg) + "\n")
        f.flush()
        return json.loads(f.readline())

    done = call({"type": "hello", "proto": 1, "id": 2, "name": "world", "seed": 0, "args": {}, "slice_ns": MS, "t": 0, "nodes": []})
    assert done["type"] == "done" and done["wake"] == MS and len(done["ports"]) == 6
    replies = 0
    for k in range(100):
        inputs = mit_frames(k * MS) if k % 5 == 0 else []
        done = call({"type": "step", "t": (k + 1) * MS, "in": inputs})
        assert done["t"] == (k + 1) * MS and (k + 1) * MS < done["wake"] <= (k + 2) * MS
        replies += sum(e["type"] == "frame" for e in done["out"])
    f.write(json.dumps({"type": "stop", "t": 100 * MS, "reason": "completed"}) + "\n")
    f.flush()
    th.join(timeout=30)
    conn.close()
    srv.close()
    assert rc == [0] and replies == 20 * len(MOTORS)
    s = json.loads((tmp_path / "summary.json").read_text())
    assert s["released_ns"] == 50 * MS and s["v1"]["steps"] == 100 and s["frames_to_emu"] == replies


def test_node_module_is_found_or_named():
    with pytest.raises(SystemExit, match="no node.py"):
        load_node_module("/nonexistent")


@needs_model
def test_a_steps_events_are_in_time_order_when_rounds_are_split():
    # another node's wake splits the kernel's rounds: replies queued in one step come due in a
    # later one together with the next step's, and must still go out in time order
    w = quiet()
    w.on_hello({"t": 0})
    w.on_step(0, MS, [])
    w.on_step(MS, MS + 300_000, mit_frames(MS))
    w.on_step(MS + 300_000, MS + 400_000, mit_frames(MS + 300_000))
    out, _ = w.on_step(MS + 400_000, 3 * MS, [])
    ts = [e["t"] for e in out]
    assert len([e for e in out if e["type"] == "frame"]) > len(MOTORS) and ts == sorted(ts)


@needs_model
def test_wakes_when_a_queued_reply_is_due():
    # replies due between physics ticks: the world asks to be stepped at the first one's time,
    # not at the next tick, so a controller polling one motor at a time gets its reply in time
    w = quiet()
    w.on_hello({"t": 0})
    _, wake = w.on_step(0, 200_000, mit_frames(0))
    assert w.queue and wake == min(int(f["t"]) for f in w.queue) < 200_000 + MS
    _, wake = w.on_step(wake, 2 * MS, [])
    assert w.queue == [] and wake == 3 * MS  # nothing queued: the next physics tick


@needs_model
def test_a_restored_world_goes_on_exactly_as_the_one_that_saved(tmp_path):
    """on_snapshot, then World.restore into a fresh world with the same options: the steps after
    it give the same outputs, and at the stop the same trace (its hash too), as going on would."""
    def run(w, t0, t1, frames_at=()):
        outs = []
        for k in range(t0, t1):
            t_prev, t = k * MS, (k + 1) * MS
            outs.append(w.on_step(t_prev, t, mit_frames(t_prev) if k in frames_at else []))
        return outs

    cmds = range(0, 400, 5)  # the standing pose, every 5 ms; released at 100 ms
    a = quiet(release_at_ns=100 * MS)
    a.on_hello({"type": "hello", "t": 0})
    run(a, 0, 200, cmds)
    a.on_snapshot(200 * MS, str(tmp_path / "world.snap"))
    after_a = run(a, 200, 400, cmds)
    b = World.restore(str(tmp_path / "world.snap"), quiet(release_at_ns=100 * MS))
    assert b.on_hello({"type": "hello", "t": 200 * MS}) == 201 * MS
    after_b = run(b, 200, 400, cmds)
    assert after_b == after_a
    assert b.bridge.sim.trace.getvalue() == a.bridge.sim.trace.getvalue()
    assert b.bridge.sim.trace_hash.hexdigest() == a.bridge.sim.trace_hash.hexdigest()
    assert b.bridge.sim.released_ns == 100 * MS
