"""--period-us (a lock-step period shorter than the 1 ms physics step) and --motor-offsets
(a robot's calibration: the motor's zero is not the joint's zero)."""

from bridge import encos
from bridge.cosim import Bridge, Options

from .fake_emu import HELLO
from .model import needs_model

pytestmark = needs_model

US = 1_000


def test_period_is_announced_and_physics_stays_at_1_khz():
    b = Bridge(Options(period_ns=100 * US))
    assert b.handle(HELLO)["period_ns"] == 100 * US
    for k in range(1, 26):  # 2.5 ms in 100 us steps
        b.handle({"op": "step", "t": k * 100 * US})
    assert b.sim.t_ns == 2_000 * US  # two whole physics steps; the third is not due yet
    assert b.sim.steps == 2


def test_reply_within_a_short_period():
    # With a 100 us period a reply 200 us after its command arrives in the step that holds
    # t_cmd + latency, not a whole millisecond later.
    b = Bridge(Options(period_ns=100 * US, latency_ns=200 * US))
    b.handle(HELLO)
    m = b.sim.motors[0]
    data = encos.encode_mit(encos.MitCommand(0.0, 0.0, 0.0, 0.0, 0.0), m.ranges).hex()
    first = {"t": 50 * US, "bus": m.spec.bus, "id": m.spec.can_id, "data": data}
    replies = []
    for k in range(1, 6):
        done = b.handle({"op": "step", "t": k * 100 * US, "out": [first] if k == 1 else []})
        replies += [(k, f["t"]) for f in done["in"]]
    assert replies and replies[0][1] <= 300 * US


def test_motor_offsets_shift_the_reported_position():
    m0 = Bridge(Options()).sim.motors[0]
    plain = Bridge(Options())
    off = Bridge(Options(motor_offsets=((m0.spec.can_id, 0.5),)))
    q_plain = plain.sim.feedback(plain.sim.motors[0]).position
    q_off = off.sim.feedback(off.sim.motors[0]).position
    assert abs((q_plain - q_off) - 0.5) < 1e-9  # joint = motor + offset


def test_bms_answers_remote_frames():
    from bridge.bms import JbdBms, crc16_modbus

    assert crc16_modbus(b"123456789") == 0x4B37  # the CRC-16/Modbus check value
    b = Bridge(Options(bms=True))
    b.handle(HELLO)
    rtr = {"t": 10 * US, "bus": "can_bms", "id": 0x100, "rtr": True, "data": ""}
    done = b.handle({"op": "step", "t": 1_000 * US, "out": [rtr]})
    (f,) = [f for f in done["in"] if f["bus"] == "can_bms"]
    data = bytes.fromhex(f["data"])
    assert f["id"] == 0x100 and len(data) == 8
    assert int.from_bytes(data[:2], "big") * 10 == JbdBms().cells * JbdBms().cell_mv
    assert int.from_bytes(data[6:], "little") == crc16_modbus(data[:6])
    # without --bms the battery bus stays silent
    b = Bridge(Options())
    b.handle(HELLO)
    assert not b.handle({"op": "step", "t": 1_000 * US, "out": [rtr]})["in"]


def test_linkage_maps_two_motors_onto_two_joints():
    import numpy as np

    b = Bridge(Options())
    s = b.sim
    ma, mb = s.motors[4], s.motors[5]  # left ankle pitch, roll
    s.set_linkage(ma, mb, 4.0, -2.0)
    s.data.qpos[ma.qadr], s.data.qpos[mb.qadr] = 0.1, 0.05
    A, B = s.feedback(ma).position, s.feedback(mb).position
    assert abs((A - B) / 4.0 - 0.1) < 1e-9 and abs((A + B) / -2.0 - 0.05) < 1e-9
    # a torque on motor A alone acts on both joints through the transpose
    s.active[:] = False
    s.active[ma.index] = True
    s.t_ff[ma.index] = 1.0
    s._inputs()
    assert np.isclose(s.data.ctrl[ma.index], 2.0) and np.isclose(s.data.ctrl[mb.index], -1.0)
