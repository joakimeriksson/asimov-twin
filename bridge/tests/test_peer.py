"""bridge.peer: two lock-step runs, one world. Asimov's world and the duck's, linked over a local
socket, each stepped here by hand as its kernel would (no kernels, no boards).

Needs a duck-sim checkout as test_duck.py does; skipped without one.
"""

import json
import math
import os
import socket
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from bridge.cosim import Options
from bridge.v1node import PHYSICS_NS, World

DUCK_SIM = Path(os.environ.get("DUCK_SIM") or Path(__file__).resolve().parents[3] / "duck-sim")
SCENE = DUCK_SIM / "upstream/microduck_rl/src/mjlab_microduck/robot/microduck/scene_backlash.xml"
pytestmark = pytest.mark.skipif(not SCENE.exists(), reason=f"no duck-sim with Pollen's scene at {DUCK_SIM}")
AT = (1.0, 0.6, -math.pi / 2)
NULL = open(os.devnull, "w")


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def pair(window_ms: float = 10.0) -> tuple[World, World]:
    """Asimov's world (the duck a ghost) listening, the duck's (Asimov a ghost) connecting."""
    port = free_port()
    a = World(Options(), log=NULL, duck_origin=AT, duck_sim=str(DUCK_SIM), ghost="duck")
    d = World(Options(), log=NULL, duck_origin=AT, duck_sim=str(DUCK_SIM), ghost="asimov")
    a.link(listen=f"127.0.0.1:{port}", window_ms=window_ms)
    d.link(connect=f"127.0.0.1:{port}", window_ms=window_ms)
    for w in (a, d):
        w.on_hello({"t": 0, "name": "world"})
    deadline = time.monotonic() + 20
    while not (a.peer.received and d.peer.received) and time.monotonic() < deadline:
        time.sleep(0.02)
    assert a.peer.received and d.peer.received, "linked, each with the other's first state"
    return a, d


def run(w: World, until_ns: int) -> None:
    while w.bridge.sim.t_ns < until_ns:
        t = w.bridge.sim.t_ns
        w.on_step(t, t + PHYSICS_NS, [])


def test_each_world_declares_only_its_own_robot():
    a = World(Options(), log=NULL, duck_origin=AT, duck_sim=str(DUCK_SIM), ghost="duck")
    d = World(Options(), log=NULL, duck_origin=AT, duck_sim=str(DUCK_SIM), ghost="asimov")
    assert {p["name"] for p in a.ports} == {"can_waist_neck", "can_left_leg", "can_bms", "can_right_leg", "can_left_arm", "can_right_arm"}
    assert [s["name"] for s in a.signals_out] == ["imu", "pose"]
    assert [p["name"] for p in d.ports] == ["duck_bus"]
    assert [s["name"] for s in d.signals_out] == ["duck_head_imu", "duck_tof", "duck_pose"]
    out, _ = d.on_step(0, PHYSICS_NS, [])
    assert not any(e.get("name") in ("imu", "pose") for e in out), "the duck's world says nothing of Asimov"


def test_the_ghosts_follow_the_other_world_and_the_clocks_stay_within_the_window():
    a, d = pair()
    # the duck's world alone gets no further than the window past Asimov's (still at 0)
    th = threading.Thread(target=run, args=(d, 200 * PHYSICS_NS), daemon=True)
    th.start()
    time.sleep(1.0)
    assert d.bridge.sim.t_ns <= 11 * PHYSICS_NS, d.bridge.sim.t_ns
    run(a, 200 * PHYSICS_NS)                 # Asimov's world runs; the duck's follows
    th.join(30)
    assert not th.is_alive()
    sa, sd = a.bridge.sim, d.bridge.sim
    assert sa.t_ns == sd.t_ns == 200 * PHYSICS_NS
    # each world's ghost is the other world's robot, as the other world last sent it
    time.sleep(0.2)
    da, dd = a.peer, d.peer
    assert da.t_peer == dd.t_peer == 200 * PHYSICS_NS
    for w in (a, d):
        next(r for r in w.bridge.sim.riders if type(r).__name__ == "Ghost")._put()
    assert np.allclose(sd.data.qpos[da.own.qadr], sa.data.qpos[da.own.qadr], atol=1e-6), "Asimov in the duck's world"
    assert np.allclose(sa.data.qpos[dd.own.qadr], sd.data.qpos[dd.own.qadr], atol=1e-6), "the duck in Asimov's world"
    assert np.allclose(sd.data.qvel[da.own.vadr], sa.data.qvel[da.own.vadr], atol=1e-5)
    assert dd.waits > 0, "the duck's world waited for Asimov's"
    assert da.report()["received"] > 100 and dd.report()["received"] > 100


def test_a_push_from_the_ducks_page_moves_asimov_in_its_own_world():
    a, d = pair()
    th = threading.Thread(target=run, args=(d, 400 * PHYSICS_NS), daemon=True)
    th.start()
    a.bridge.sim.release()                   # off the gantry, so a push can move the pelvis
    d.peer.push((0.0, 400.0, 0.0), 100_000_000, 400.0)
    y0 = float(a.bridge.sim.data.qpos[1])
    run(a, 400 * PHYSICS_NS)
    th.join(30)
    pushed = [p for p in a.bridge.sim.pushes if getattr(p, "dir", "") == "peer"]
    assert len(pushed) == 1 and tuple(pushed[0].vec) == (0.0, 400.0, 0.0) and pushed[0].duration_ns == 100_000_000
    assert float(a.bridge.sim.data.qpos[1]) > y0 + 0.05, "pushed along +y"


def test_silence_does_not_end_a_linked_world():
    """--end-after-silence-ms in Asimov's world of two linked runs: the duck's world waits on its
    time, so it steps on (and keeps sending its state) after the commands stop."""
    a, d = pair()
    a.end_after_silence_ns, a.last_command_ns = 2 * PHYSICS_NS, 0
    for k in range(8):                       # (an ended world's time stays: `run` would never return)
        a.on_step(k * PHYSICS_NS, (k + 1) * PHYSICS_NS, [])
    assert a.ended_ns is None and a.bridge.sim.t_ns == 8 * PHYSICS_NS


def test_a_linked_world_is_not_saved(tmp_path):
    a, d = pair()
    run(a, 2 * PHYSICS_NS)
    with pytest.raises(RuntimeError, match="not saved"):
        a.on_snapshot(a.bridge.sim.t_ns, str(tmp_path / "world.snap"))
    assert list(tmp_path.iterdir()) == []


def test_the_ducks_world_reports_no_pelvis_heights_of_the_asimov_it_never_let_go():
    """Asimov's release comes over the link into the duck's world, whose Asimov (a ghost) never left
    its gantry there: its summary says so with None, never Infinity (which no page's JSON reads)."""
    a, d = pair()
    a.bridge.sim.release()
    run(a, 3 * PHYSICS_NS)
    deadline = time.monotonic() + 20
    while d.peer.released_ns is None and time.monotonic() < deadline:
        time.sleep(0.02)
    run(d, 3 * PHYSICS_NS)
    s = d.bridge.summary()
    assert s["released_ns"] is not None
    assert s["pelvis_z_min"] is None and s["pelvis_z_max"] is None and s["pelvis_z_min_after_release"] is None
    json.dumps(s, allow_nan=False)


def test_a_world_whose_peer_goes_runs_on_alone():
    a, d = pair()
    run(a, 5 * PHYSICS_NS)
    d.peer.close()
    th = threading.Thread(target=run, args=(a, 100 * PHYSICS_NS), daemon=True)
    th.start()
    th.join(30)
    assert not th.is_alive() and a.bridge.sim.t_ns == 100 * PHYSICS_NS
    assert a.peer.closed
