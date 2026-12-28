"""bridge.duck: Pollen's Microduck in Asimov's world, its servo bus a serial port of the v1 node.

Needs a duck-sim checkout beside this repository (or $DUCK_SIM) with Pollen's scene fetched
(its scripts/fetch-upstream.sh); skipped without one.
"""

import math
import os
from pathlib import Path

import pytest

from bridge import duck as D
from bridge.cosim import Options
from bridge.robot import MOTORS
from bridge.v1node import PHYSICS_NS, World

DUCK_SIM = Path(os.environ.get("DUCK_SIM") or Path(__file__).resolve().parents[3] / "duck-sim")
SCENE = DUCK_SIM / "upstream/microduck_rl/src/mjlab_microduck/robot/microduck/scene_backlash.xml"
pytestmark = pytest.mark.skipif(not SCENE.exists(), reason=f"no duck-sim with Pollen's scene at {DUCK_SIM}")
MS = 1_000_000
AT = (1.0, 0.6, -math.pi / 2)


def world() -> World:
    w = World(Options(), log=open("/dev/null", "w"), duck_origin=AT, duck_sim=str(DUCK_SIM))
    w.on_hello({"t": 0, "name": "world"})
    return w


def test_asimov_comes_off_its_gantry_at_its_own_feet_with_the_duck_in_the_world():
    """The gantry sets Asimov's feet down where they are, not where the duck's soles (geoms named
    *foot* too) are: released, the pelvis is where it is without the duck, even with the duck's
    soles the lowest feet in the world (here its trunk let down 2 cm, as after a fall)."""
    import mujoco

    w, alone = world(), World(Options(), log=open("/dev/null", "w"))
    m = w.bridge.sim.model
    free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
            and (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) or "").startswith(D.PREFIX)]
    w.bridge.sim.data.qpos[m.jnt_qposadr[free[0]] + 2] -= 0.02
    for x in (w, alone):
        x.bridge.sim.release()
    assert float(w.bridge.sim.data.qpos[2]) == pytest.approx(float(alone.bridge.sim.data.qpos[2]), abs=1e-9)


def test_the_duck_joins_after_everything_of_asimovs():
    w = world()
    m = w.bridge.sim.model
    # Asimov's 25 motors are still actuators 0..24, its free joint qpos[0:7]; the duck's come after
    assert len(w.bridge.sim.motors) == len(MOTORS) == 25
    assert m.nu == 25 + 15
    assert w.duck.world.trunk_q > 7
    x, y, z = w.bridge.sim.data.qpos[w.duck.world.trunk_q:w.duck.world.trunk_q + 3]
    assert (round(x, 3), round(y, 3)) == AT[:2] and z < 0.08          # seated (SIT) where it was put
    assert {"name": D.PORT, "kind": "serial"} in w.ports
    assert {s["name"] for s in w.signals_out} >= {"imu", "pose", "duck_head_imu", "duck_tof", "duck_pose"}


def test_a_ping_on_the_duck_bus_is_answered_after_the_line_and_the_return_delay():
    from ducksim import dxl

    w = world()
    ping = dxl.packet(20, dxl.PING)      # the left hip yaw
    t, t_end = 2 * MS + 10_000, 2 * MS + 10_000 * len(ping)
    out, wake = w.on_step(2 * MS, 3 * MS, [{"type": "serial", "port": D.PORT, "t": t, "t_end": t_end, "data": ping.hex()}])
    answers = [e for e in out if e["type"] == "serial"]
    assert len(answers) == 1 and answers[0]["port"] == D.PORT
    assert t_end < answers[0]["t"] < t_end + 100_000                  # the return delay, microseconds
    dev, err, params = dxl.parse_status(bytes.fromhex(answers[0]["data"]))
    assert (dev, err) == (20, 0) and len(params) == 3                # model number and firmware
    assert {e["name"] for e in out if e["type"] == "signal"} >= {"duck_head_imu", "duck_tof", "duck_pose"}
    assert wake <= 3 * MS + PHYSICS_NS


def test_two_packets_in_one_event_are_each_answered_from_their_own_end():
    """sbc-emu sends a burst of bus bytes as one event: the first packet's answer starts from
    its own last byte, not from the end of the event."""
    from ducksim import dxl

    w = world()
    a, b = dxl.packet(20, dxl.PING), dxl.packet(21, dxl.PING)
    data = a + b
    t = 2 * MS + 10_000
    t_end = t + 10_000 * (len(data) - 1)
    out, _ = w.on_step(2 * MS, 3 * MS, [{"type": "serial", "port": D.PORT, "t": t, "t_end": t_end, "data": data.hex()}])
    answers = [e for e in out if e["type"] == "serial"]
    assert [dxl.parse_status(bytes.fromhex(e["data"]))[0] for e in answers] == [20, 21]
    first_end = t + 10_000 * (len(a) - 1)
    assert first_end < answers[0]["t"] < first_end + 100_000
    assert answers[1]["t"] >= max(t_end, answers[0]["t"] + 10_000 * len(bytes.fromhex(answers[0]["data"])))


def test_a_held_duck_stays_put_while_asimov_hangs_in_its_gantry():
    w = world()
    q0 = w.bridge.sim.data.qpos[w.duck.world.hold_q].copy()
    for k in range(1, 201):
        w.on_step((k - 1) * MS, k * MS, [])
    q1 = w.bridge.sim.data.qpos[w.duck.world.hold_q]
    assert abs(q1 - q0).max() < 1e-9                                 # held: nobody turned torque on
    assert len(w.duck.trace_rows) == 1 + 20                          # a row every 10 ms
