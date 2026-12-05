"""Codec tests against values derived from the ENCOS manual V1.16 (see bridge/encos.py)."""

import math
import re
import struct
from pathlib import Path

import pytest

from bridge import encos
from bridge.encos import MODELS, Feedback, MitCommand

A4310 = MODELS["EC-A4310-P2-36"]


def test_manual_example_mit_frame():
    # [M] §9.1.1 p.27, "力位混控模式示例指令表": KP=20.0, KD=5.0, position 0.0 rad,
    # velocity 0.0 rad/s, torque 0.0 N·m -> 01 47 FF 7F FF 7F F7 FF (EC-A4310-P2-36).
    data = encos.encode_mit(MitCommand(p_des=0.0, v_des=0.0, kp=20.0, kd=5.0, t_ff=0.0), A4310)
    assert data == bytes.fromhex("0147FF7FFF7FF7FF")
    cmd = encos.decode_mit(data, A4310)
    assert cmd.kp == pytest.approx(163 * 500 / 4095)  # 20/500*4095 = 163.8, truncated
    assert cmd.kd == pytest.approx(5.0)
    assert cmd.p_des == pytest.approx(-12.5 + 32767 * 25 / 65535)
    assert abs(cmd.v_des) < 36 / 4095 and abs(cmd.t_ff) < 60 / 4095


@pytest.mark.parametrize(
    "field,value,word",
    [
        # [M] §9.1.1: mode uint3 | KP uint12 | KD uint9 | pos uint16 | spd uint12 | torque uint12, MSB first.
        ("kp", 500.0, 0xFFF << 49),
        ("kd", 5.0, 0x1FF << 40),
        ("p_des", 12.5, 0xFFFF << 24),
        ("v_des", 18.0, 0xFFF << 12),
        ("t_ff", 30.0, 0xFFF),
    ],
)
def test_mit_field_positions(field, value, word):
    lo = MitCommand(p_des=-12.5, v_des=-18.0, kp=0.0, kd=0.0, t_ff=-30.0)  # every field raw 0
    assert encos.encode_mit(lo, A4310) == bytes(8)
    cmd = MitCommand(**{**lo.__dict__, field: value})
    assert int.from_bytes(encos.encode_mit(cmd, A4310), "big") == word


def test_mit_clamps_out_of_range():
    big = encos.encode_mit(MitCommand(p_des=99, v_des=99, kp=9999, kd=99, t_ff=999), A4310)
    assert big == (0x1FFFFFFFFFFFFFFF).to_bytes(8, "big")  # mode 0, every field at its maximum


@pytest.mark.parametrize("model", sorted(MODELS))
def test_mit_roundtrip_per_model(model):
    r = MODELS[model]
    cmd = MitCommand(p_des=0.4321, v_des=-1.5, kp=123.0, kd=2.5, t_ff=-0.37 * r.tor)
    back = encos.decode_mit(encos.encode_mit(cmd, r), r)
    assert back.p_des == pytest.approx(cmd.p_des, abs=25 / 65535)
    assert back.v_des == pytest.approx(cmd.v_des, abs=36 / 4095)
    assert back.kp == pytest.approx(cmd.kp, abs=500 / 4095)
    assert back.kd == pytest.approx(cmd.kd, abs=5 / 511)
    assert back.t_ff == pytest.approx(cmd.t_ff, abs=2 * r.tor / 4095)


def test_type1_zero_state_bytes():
    # [M] §10.1 p.39: type 1 in byte 0 bits 7..5, error 0; pos 0 rad -> 32767 (0x7FFF),
    # speed 0 -> 2047 (0x7FF), current 0 -> 2047; temperatures T*2+50 (25 °C -> 100).
    data = encos.encode_type1(Feedback(0.0, 0.0, 0.0, 25.0, 25.0, 0), A4310)
    assert data == bytes([0x20, 0x7F, 0xFF, 0x7F, 0xF7, 0xFF, 100, 100])


@pytest.mark.parametrize("model", sorted(MODELS))
def test_type1_roundtrip_per_model(model):
    r = MODELS[model]
    fb = Feedback(position=-1.234, velocity=3.21, current=0.4 * r.cur, motor_temp=41.5, mos_temp=30.0, error=0)
    back = encos.decode_type1(encos.encode_type1(fb, r), r)
    assert back.position == pytest.approx(fb.position, abs=25 / 65535)
    assert back.velocity == pytest.approx(fb.velocity, abs=36 / 4095)
    assert back.current == pytest.approx(fb.current, abs=2 * r.cur / 4095)
    assert back.torque(r) == pytest.approx(fb.current * r.kt, abs=2 * r.cur * r.kt / 4095)
    assert (back.motor_temp, back.mos_temp, back.error) == (41.5, 30.0, 0)


def test_type1_error_code():
    data = encos.encode_type1(Feedback(0, 0, 0, 25, 25, error=5), A4310)
    assert data[0] == 0x25 and encos.ERRORS[encos.decode_type1(data, A4310).error] == "encoder error"


def test_table_9_1_ranges():
    # [M] table 9-1 (2026.2.27): Tor/Cur/kt for our five models; KP 0..500, KD 0..5,
    # SPD ±18 rad/s, POS ±12.5 rad for all of them.
    expect = {
        "EC-A6416-P2-25": (120, 60, 2.74),
        "EC-A5013-H17-100": (90, 30, 5.9),
        "EC-A3814-H14-107": (60, 20, 4.2),
        "EC-A4315-P2-36": (70, 30, 2.8),
        "EC-A4310-P2-36": (30, 30, 1.4),
    }
    for name, (tor, cur, kt) in expect.items():
        r = MODELS[name]
        assert (r.tor, r.cur, r.kt, r.kp_max, r.kd_max, r.spd, r.pos) == (tor, cur, kt, 500, 5, 18, 12.5)


DECODER = Path(__file__).resolve().parents[2] / "external/encos/ENCOS-CAN-Decoder/HighLevelAnalyzer.py"


@pytest.mark.skipif(not DECODER.exists(), reason="external/encos not fetched")
def test_ranges_agree_with_saleae_decoder():
    # [D] MODELS: name -> (torque, current, KD max, speed), from manual V1.20 table 9-1.
    text = DECODER.read_text()
    rows = dict(
        (m.group(1), tuple(float(x) for x in m.group(2, 3, 4, 5)))
        for m in re.finditer(r"'(EC-[^']+)':\s*\((\d+),\s*(\d+),\s*(\d+),\s*(\d+)\)", text)
    )
    for name, r in MODELS.items():
        assert rows[name] == (r.tor, r.cur, r.kd_max, r.spd), name


def test_query_position_reply():
    # [M] §9.3 p.38 example "E1 01" = query current position; §10.5 p.41: type 5 reply,
    # code 1 = position in degrees as float32 (big-endian, §10), 6 bytes.
    assert encos.encode_query(encos.QUERY_POSITION_DEG) == bytes([0xE1, 0x01])
    assert encos.is_query(bytes([0xE1, 0x01]))
    data = encos.encode_query_reply(1, A4310, Feedback(math.radians(120.5), 0, 0, 25, 25))
    assert data[:2] == bytes([0xA0, 0x01]) and len(data) == 6
    assert data[2:] == struct.pack(">f", 120.5)
    assert encos.decode_query_reply_float(data) == (1, pytest.approx(120.5))


def test_query_range_replies():
    # [M] §10.5: 27 = TOR range int16 ×10, 23 = KP range uint16 ×1.
    fb = Feedback(0, 0, 0, 25, 25)
    assert encos.encode_query_reply(27, A4310, fb) == bytes([0xA0, 27]) + struct.pack(">hh", -300, 300)
    assert encos.encode_query_reply(23, A4310, fb) == bytes([0xA0, 23]) + struct.pack(">HH", 0, 500)
    assert encos.encode_query_reply(99, A4310, fb) is None


def test_system_frames():
    # [M] §8.1 p.25: query ID "FF FF 00 82" -> "FF FF 01 idH idL"; §7.2 p.23: set zero.
    assert encos.encode_query_id() == bytes.fromhex("FFFF0082")
    assert encos.encode_query_id_reply(0x13) == bytes.fromhex("FFFF010013")
    assert encos.encode_set_zero(1) == bytes.fromhex("00010003")  # the manual's example
    assert encos.encode_set_zero_reply(1, True) == bytes.fromhex("00010103")
    assert encos.encode_set_zero_reply(1, False) == bytes.fromhex("00010100")
