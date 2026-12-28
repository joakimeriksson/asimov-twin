"""Phase 5: IMU samples in `done` (only when the hello asks) and push disturbances."""

import json

import numpy as np
import pytest

from bridge.cosim import Bridge, Options
from bridge.sim import FELL_Z, Push, Sim

from .fake_emu import HELLO, Client, Server
from .model import needs_model

pytestmark = needs_model

MS = 1_000_000


def run(opts: Options, ms: int, imu: bool = True) -> tuple[Bridge, list[dict]]:
    """Drive a Bridge directly (no socket), one empty step per ms."""
    b = Bridge(opts)
    b.handle({**HELLO, "imu": "i2c7"} if imu else HELLO)
    return b, [b.handle({"op": "step", "t": k * MS}) for k in range(1, ms + 1)]


def test_imu_only_when_hello_asks():
    # No "imu" in the hello: done is byte-for-byte what it was before phase 5.
    for hello in (HELLO, {**HELLO, "imu": None}, {**HELLO, "imu": ""}):
        server = Server()
        c = Client(server.port)
        c.call(hello)
        c.send({"op": "step", "t": MS, "out": []})
        assert c.recv_line() == b'{"op":"done","t":1000000,"in":[]}\n'
        c.send({"op": "stop", "t": MS})
        c.close()
        server.join()
    # With it, every done carries one sample at t1.
    server = Server()
    c = Client(server.port)
    c.call({**HELLO, "imu": "i2c7"})
    for k in (1, 2):
        c.send({"op": "step", "t": k * MS, "out": []})
        done = json.loads(c.recv_line())
        assert list(done) == ["op", "t", "in", "imu"]
        imu = done["imu"]
        assert list(imu) == ["t", "gyro", "accel", "temp"] and imu["t"] == k * MS and imu["temp"] == 25.0
        assert len(imu["gyro"]) == len(imu["accel"]) == 3
        assert all(round(x, 6) == x for x in imu["gyro"] + imu["accel"])
    c.send({"op": "stop", "t": 2 * MS})
    c.close()
    server.join()


def test_imu_at_rest_on_gantry():
    # The unpowered legs dangle and the stiff weld rings for ~0.4 s (point
    # samples of x jitter by ~0.2 m/s^2 after that); average the last 100 ms.
    b, dones = run(Options(gantry=True), 500)
    last = [d["imu"] for d in dones[-100:]]
    accel = np.mean([i["accel"] for i in last], axis=0)
    assert accel.tolist() == pytest.approx([0.0, 0.0, 9.81], abs=0.3)  # specific force: +g up
    assert np.abs([i["gyro"] for i in last]).max() < 0.05
    assert b.sim.pinned


def test_imu_sampling_does_not_change_the_trajectory():
    a, _ = run(Options(release_at_ns=0), 200, imu=True)
    b, _ = run(Options(release_at_ns=0), 200, imu=False)
    assert np.array_equal(a.sim.data.qpos, b.sim.data.qpos) and np.array_equal(a.sim.data.qvel, b.sim.data.qvel)
    assert a.sim.trace_hash.hexdigest() == b.sim.trace_hash.hexdigest()


def test_push_only_in_its_window():
    sim = Sim(trace_every=10_000, pushes=[Push(20 * MS, 50.0, 10 * MS, "-y")])
    applied = []
    for _ in range(40):
        start = sim.t_ns
        sim.step()  # xfrc_applied keeps what this step applied
        applied.append((start, sim.push_n, sim.data.xfrc_applied[sim.push_body].copy()))
    for start, n, xfrc in applied:
        if 20 * MS <= start < 30 * MS:
            assert n == 50.0 and np.array_equal(xfrc, [0, -50.0, 0, 0, 0, 0])
        else:
            assert n == 0.0 and not xfrc.any()
    assert not sim.data.xfrc_applied.any()


def test_push_in_summary_and_trace():
    pushes = (Push(5 * MS, 30.0, 3 * MS, "x"), Push(15 * MS, 30.0, 3 * MS, "x"))
    b, _ = run(Options(gantry=True, trace_every=1, pushes=pushes), 20)
    s = b.summary()
    assert s["pushes"] == [
        {"t_ns": 5 * MS, "force_n": 30.0, "dir": "x", "duration_ns": 3 * MS},
        {"t_ns": 15 * MS, "force_n": 30.0, "dir": "x", "duration_ns": 3 * MS},
    ]
    assert s["fell"] is False and s["pelvis_z_min_after_release"] is None
    rows = b.sim.trace.getvalue().splitlines()
    col = rows[0].split(",").index("push_n")
    # Row k is written after the step that started at (k-1) ms.
    pushed = [int(r.split(",")[0]) // MS for r in rows[1:] if float(r.split(",")[col]) > 0]
    assert pushed == [6, 7, 8, 16, 17, 18]


def test_unpowered_robot_falls_when_pushed():
    b, _ = run(Options(release_at_ns=0, pushes=(Push(10 * MS, 500.0, 60 * MS, "x"),)), 500, imu=False)
    s = b.summary()
    assert s["fell"] is True and s["pelvis_z_min_after_release"] < FELL_Z
    # Unpushed, the same 0.5 s does not count as a fall (the straight legs hold it up).
    b, _ = run(Options(release_at_ns=0), 500, imu=False)
    assert b.summary()["fell"] is False
