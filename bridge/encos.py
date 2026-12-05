"""ENCOS EC-A joint motor CAN codec (the motor side and the host side).

Every field below is cited to its source. The sources are fetched into
`external/encos/` (gitignored), never copied into this repository:

[M]  ENCOS 调试技术手册 V1.16 ("debug technical manual"),
     external/encos/s100-encos-control/ws/docs/ENCOS+调试技术手册+V1.16.pdf.
     Section numbers and the page number printed on the page ("p.27" is
     PDF page 32: the PDF has five front-matter pages).
[D]  Saleae decoder, external/encos/ENCOS-CAN-Decoder/HighLevelAnalyzer.py
     (written against manual V1.20). Used as a cross-check only.
[C]  external/encos/s100-encos-control/ws/src/hardware/encos_motors/src/protocol.cpp
     (host-side encoder used on a real EC-A6408). Cross-check only.

Bus: classic CAN, 1 Mbit/s, standard 11-bit identifiers [M §3.5 p.4, §7.1 p.23].
The identifier is the motor ID; 0x7FF is reserved for setting and query
commands [M §7.1 p.23]. Question/answer mode: a motor sends one reply per
command it receives [M §7.1 "通信模式：问答模式", §9.1.1].

All multi-byte fields are big-endian, most significant bit first
[M §10 p.39 "高位在前，低位在后"].
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

# ---------------------------------------------------------------------------
# Per-model ranges: [M] table 9-1, "EC系列力位混控协议范围 2026.2.27",
# §9.1.1 p.27. Columns: KP range, KD range, SPD range (rad/s), POS range (rad),
# Tor range (N·m), Cur range (A), kt (N·m/A), rotor inertia (kg·mm²).
# Only the five models the Asimov 1 uses (AS1-PLAN.md "Actuators") are
# tabled; [D] MODELS agrees on torque/current/KD/speed for all five.
# The red KD 0..50 footnote applies only to models marked red in the table
# (A10020, A13720, A13715, A10020-P2-24); none of ours.
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ModelRanges:
    name: str
    kp_max: float  # KP 0..kp_max
    kd_max: float  # KD 0..kd_max
    spd: float  # velocity ±spd rad/s
    pos: float  # position ±pos rad
    tor: float  # feed-forward torque ±tor N·m
    cur: float  # phase current ±cur A
    kt: float  # torque constant N·m/A (output side)
    rotor_inertia_kgmm2: float


MODELS: dict[str, ModelRanges] = {
    # name                        KP    KD   SPD   POS    TOR    CUR   kt    J
    "EC-A6416-P2-25": ModelRanges("EC-A6416-P2-25", 500, 5, 18, 12.5, 120, 60, 2.74, 104),
    "EC-A5013-H17-100": ModelRanges("EC-A5013-H17-100", 500, 5, 18, 12.5, 90, 30, 5.9, 10),
    "EC-A3814-H14-107": ModelRanges("EC-A3814-H14-107", 500, 5, 18, 12.5, 60, 20, 4.2, 3),
    "EC-A4315-P2-36": ModelRanges("EC-A4315-P2-36", 500, 5, 18, 12.5, 70, 30, 2.8, 25),
    "EC-A4310-P2-36": ModelRanges("EC-A4310-P2-36", 500, 5, 18, 12.5, 30, 30, 1.4, 19),
}

# ---------------------------------------------------------------------------
# Byte 0 bits [7:5]: the mode of a command [M §9.1 tables] and the reply
# type of a reply [M §10 p.39 table "Byte0[5:7] 报文类型"]. Bits [4:0] of a
# reply are the error code [M §10 p.39 "Byte0[0:4] 电机错误信息"].
# ---------------------------------------------------------------------------
MODE_MIT = 0  # 力位混控 (force-position hybrid, "MIT"): [M §9.1.1 p.27] mode 0x00
MODE_SERVO_POS = 1  # [M §9.1.2 p.28], not modelled
MODE_SERVO_SPD = 2  # [M §9.1.3 p.28], not modelled
MODE_CURRENT = 3  # [M §9.1.4], not modelled
MODE_QUERY = 7  # parameter query [M §9.3 p.38] mode 0x07

REPLY_TYPE1 = 1  # [M §10.1 p.39]
REPLY_QUERY = 5  # [M §10.5 p.41]

# [M §10 p.39] error codes in byte 0 bits [4:0].
ERRORS = {
    0: "no error",
    1: "over-temperature",
    2: "over-current",
    3: "over-voltage",
    4: "under-voltage",
    5: "encoder error",
    6: "brake over-voltage",
    7: "DRV driver error",
}

# [M §3.5 p.4]: "系统有心跳保护，时间间隔为 500ms": without a new control
# command for 500 ms the motor stops moving.
HEARTBEAT_TIMEOUT_NS = 500_000_000

# [M §3.5 p.4]: "发送一帧结束，最快 0.4ms 收到反馈数据帧" (fastest reply 0.4 ms
# after the command frame ends).
MIN_REPLY_LATENCY_NS = 400_000

# System identifier [M §7.1 p.23].
SYSTEM_ID = 0x7FF


# ---------------------------------------------------------------------------
# Fixed-point helpers. A field of n bits maps 0..2^n-1 linearly onto
# [lo, hi] [M §9.1.1 p.27: "0~4095 对应 0.0f~500.0f" etc.]. Encoding
# truncates: the manual's own example frame (table "力位混控模式示例指令表",
# p.27) packs KP=20.0 as 163 (20/500*4095 = 163.8) and position 0.0 rad as
# 0x7FFF (32767.5), so the conversion is a C cast, not rounding; [C]
# quantize() does the same.
# ---------------------------------------------------------------------------


def float_to_uint(x: float, lo: float, hi: float, bits: int) -> int:
    """Clamp x to [lo, hi] and quantize to an unsigned `bits`-bit field (truncating)."""
    if x != x:  # NaN
        x = lo
    x = min(max(x, lo), hi)
    return int((x - lo) / (hi - lo) * ((1 << bits) - 1))


def uint_to_float(raw: int, lo: float, hi: float, bits: int) -> float:
    return lo + raw * (hi - lo) / ((1 << bits) - 1)


# ---------------------------------------------------------------------------
# MIT (force-position hybrid) command [M §9.1.1 p.27], identifier = motor ID,
# DLC 8, 64 bits, MSB first:
#   bits 63..61  mode   uint3  = 0x00
#   bits 60..49  KP     uint12 0..4095 -> 0..KP max      (table 9-1 KP range)
#   bits 48..40  KD     uint9  0..511  -> 0..KD max      (table 9-1 KD range)
#   bits 39..24  p_des  uint16 0..65535 -> ±POS rad (output side)
#   bits 23..12  v_des  uint12 0..4095 -> ±SPD rad/s
#   bits 11..0   t_ff   uint12 0..4095 -> ±TOR N·m
# Motor current = (KP*(p_des-p) + KD*(v_des-v) + t_ff) / KT [M §4.1 p.6,
# §9.1.1]. "驱动收到该指令，只返回 1 类型报文": the motor always answers
# with a type 1 reply [M §9.1.1 p.27].
# [D] dec_force_pos and [C] encode_mit use the same bit positions.
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class MitCommand:
    p_des: float = 0.0  # rad
    v_des: float = 0.0  # rad/s
    kp: float = 0.0
    kd: float = 0.0
    t_ff: float = 0.0  # N·m


def encode_mit(cmd: MitCommand, r: ModelRanges) -> bytes:
    kp = float_to_uint(cmd.kp, 0.0, r.kp_max, 12)
    kd = float_to_uint(cmd.kd, 0.0, r.kd_max, 9)
    p = float_to_uint(cmd.p_des, -r.pos, r.pos, 16)
    v = float_to_uint(cmd.v_des, -r.spd, r.spd, 12)
    t = float_to_uint(cmd.t_ff, -r.tor, r.tor, 12)
    word = (MODE_MIT << 61) | (kp << 49) | (kd << 40) | (p << 24) | (v << 12) | t
    return word.to_bytes(8, "big")


def is_mit(data: bytes) -> bool:
    return len(data) == 8 and (data[0] >> 5) == MODE_MIT


def decode_mit(data: bytes, r: ModelRanges) -> MitCommand:
    if not is_mit(data):
        raise ValueError("not an ENCOS MIT command (mode 0, DLC 8)")
    word = int.from_bytes(data, "big")
    return MitCommand(
        kp=uint_to_float((word >> 49) & 0xFFF, 0.0, r.kp_max, 12),
        kd=uint_to_float((word >> 40) & 0x1FF, 0.0, r.kd_max, 9),
        p_des=uint_to_float((word >> 24) & 0xFFFF, -r.pos, r.pos, 16),
        v_des=uint_to_float((word >> 12) & 0xFFF, -r.spd, r.spd, 12),
        t_ff=uint_to_float(word & 0xFFF, -r.tor, r.tor, 12),
    )


# ---------------------------------------------------------------------------
# Type 1 reply [M §10.1 p.39], identifier = motor ID, DLC 8:
#   byte 0   bits 7..5 type = 0x01, bits 4..0 error code (0..7)
#   bytes 1-2  position uint16 0..65535 -> -12.5..12.5 rad (output side)
#   bytes 3-4h velocity uint12 0..4095 -> -18.0..18.0 rad/s
#   bytes 4l-5 current  uint12 0..4095 -> table 9-1 current range (±CUR A)
#   byte 6   motor (coil) temperature uint8 = T[°C]*2 + 50
#   byte 7   MOS temperature uint8 = T[°C]*2 + 50
# The manual fixes position and velocity at ±12.5 rad / ±18 rad/s here; we
# use the model's POS/SPD ranges, identical for all five models.
# [D] dec_type1 and [C] decode_feedback agree.
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Feedback:
    position: float  # rad
    velocity: float  # rad/s
    current: float  # A (phase current)
    motor_temp: float  # °C
    mos_temp: float  # °C
    error: int = 0

    def torque(self, r: ModelRanges) -> float:
        return self.current * r.kt


def temp_to_u8(t_c: float) -> int:
    return max(0, min(255, int(t_c * 2 + 50)))


def u8_to_temp(raw: int) -> float:
    return (raw - 50) / 2


def encode_type1(fb: Feedback, r: ModelRanges) -> bytes:
    p = float_to_uint(fb.position, -r.pos, r.pos, 16)
    v = float_to_uint(fb.velocity, -r.spd, r.spd, 12)
    c = float_to_uint(fb.current, -r.cur, r.cur, 12)
    return bytes(
        [
            (REPLY_TYPE1 << 5) | (fb.error & 0x1F),
            p >> 8,
            p & 0xFF,
            v >> 4,
            ((v & 0xF) << 4) | (c >> 8),
            c & 0xFF,
            temp_to_u8(fb.motor_temp),
            temp_to_u8(fb.mos_temp),
        ]
    )


def decode_type1(data: bytes, r: ModelRanges) -> Feedback:
    if len(data) != 8 or (data[0] >> 5) != REPLY_TYPE1:
        raise ValueError("not an ENCOS type 1 reply")
    p = (data[1] << 8) | data[2]
    v = (data[3] << 4) | (data[4] >> 4)
    c = ((data[4] & 0xF) << 8) | data[5]
    return Feedback(
        position=uint_to_float(p, -r.pos, r.pos, 16),
        velocity=uint_to_float(v, -r.spd, r.spd, 12),
        current=uint_to_float(c, -r.cur, r.cur, 12),
        motor_temp=u8_to_temp(data[6]),
        mos_temp=u8_to_temp(data[7]),
        error=data[0] & 0x1F,
    )


# ---------------------------------------------------------------------------
# Parameter query [M §9.3 p.38], identifier = motor ID, DLC 2..8:
#   byte 0  bits 7..5 mode = 0x07, bits 4..0 reserved
#   byte 1  query code (example "E1 01" = query current position)
# Type 5 reply [M §10.5 p.41]: byte 0 = (5 << 5) | error, byte 1 = query
# code, then the data. Codes 1..4: float32 big-endian, 6 bytes total:
#   1 position in degrees, 2 speed in rpm, 3 phase current A, 4 power W.
# Codes 22..28 (kt and the MIT ranges), 4 or 6 bytes:
#   22 kt, uint16 ×100; 23 KP min/max uint16 ×1; 24 KD min/max uint16 ×1;
#   25 POS min/max int16 ×100; 26 SPD int16 ×100; 27 TOR int16 ×10;
#   28 CUR int16 ×10.
# ---------------------------------------------------------------------------

QUERY_POSITION_DEG = 1
QUERY_SPEED_RPM = 2
QUERY_CURRENT_A = 3
QUERY_POWER_W = 4


def encode_query(code: int) -> bytes:
    # The manual's example "E1 01" (query position, §9.3 p.38) sets the
    # reserved bits to 1; the motor ignores them ("目前无效"). [C]
    # query_brake_state also sends 0xE1.
    return bytes([(MODE_QUERY << 5) | 0x01, code & 0xFF])


def is_query(data: bytes) -> bool:
    return 2 <= len(data) <= 8 and (data[0] >> 5) == MODE_QUERY


def encode_query_reply(code: int, r: ModelRanges, fb: Feedback, power_w: float = 0.0) -> bytes | None:
    """The type 5 reply to query `code`, or None for codes we do not model."""
    head = bytes([(REPLY_QUERY << 5) | (fb.error & 0x1F), code])
    if code == QUERY_POSITION_DEG:
        return head + struct.pack(">f", math.degrees(fb.position))
    if code == QUERY_SPEED_RPM:
        return head + struct.pack(">f", fb.velocity * 60.0 / (2 * math.pi))
    if code == QUERY_CURRENT_A:
        return head + struct.pack(">f", fb.current)
    if code == QUERY_POWER_W:
        return head + struct.pack(">f", power_w)
    if code == 22:
        return head + struct.pack(">H", int(round(r.kt * 100)))
    ranges = {
        23: (">HH", 0, r.kp_max, 1),
        24: (">HH", 0, r.kd_max, 1),
        25: (">hh", -r.pos, r.pos, 100),
        26: (">hh", -r.spd, r.spd, 100),
        27: (">hh", -r.tor, r.tor, 10),
        28: (">hh", -r.cur, r.cur, 10),
    }
    if code in ranges:
        fmt, lo, hi, scale = ranges[code]
        return head + struct.pack(fmt, int(round(lo * scale)), int(round(hi * scale)))
    return None


def decode_query_reply_float(data: bytes) -> tuple[int, float]:
    """(query code, value) of a 6-byte type 5 reply carrying a float32."""
    if len(data) != 6 or (data[0] >> 5) != REPLY_QUERY:
        raise ValueError("not a 6-byte ENCOS type 5 reply")
    return data[1], struct.unpack(">f", data[2:6])[0]


# ---------------------------------------------------------------------------
# System frames on identifier 0x7FF [M §7.2-§8.1 pp.23-25]. Every motor on
# a bus sees them and only the addressed one answers [M §8.1 p.25 note].
#   set zero [M §7.2 p.23]:   host  idH idL 00 03       ok: idH idL 01 03 / fail: idH idL 01 00
#   query ID [M §8.1 p.25]:   host  FF FF 00 82         ok: FF FF 01 idH idL / fail: 80 80 01 80
# Set ID (0x04, §7.3) and reset ID (0x05, §7.4) are not modelled: the
# bridge's IDs are fixed by the robot's wiring.
# ---------------------------------------------------------------------------

SYS_HOST = 0x00
SYS_MOTOR = 0x01
SYS_SET_ZERO = 0x03
SYS_SET_ID = 0x04
SYS_RESET_ID = 0x05
SYS_QUERY_ID = 0x82


def encode_set_zero(motor_id: int) -> bytes:
    return bytes([motor_id >> 8, motor_id & 0xFF, SYS_HOST, SYS_SET_ZERO])


def encode_query_id() -> bytes:
    return bytes([0xFF, 0xFF, SYS_HOST, SYS_QUERY_ID])


def encode_query_id_reply(motor_id: int) -> bytes:
    return bytes([0xFF, 0xFF, SYS_MOTOR, motor_id >> 8, motor_id & 0xFF])


def encode_set_zero_reply(motor_id: int, ok: bool) -> bytes:
    return bytes([motor_id >> 8, motor_id & 0xFF, SYS_MOTOR, SYS_SET_ZERO if ok else 0x00])
