"""The Asimov 1's 25 motors: bus, CAN ID, ENCOS model and MuJoCo joint.

CAN IDs per bus come from Menlo's RPU image (facts noted in
cache/menlo/NOTES.md; published here as facts, nothing copied). Motor
models per joint come from AS1-PLAN.md "Actuators". Joint names are the
MuJoCo model's (external/asimov-1/sim-model/asimov_1_25dof/xml).

Open question 1 (AS1-PLAN.md): the ankle is a parallel linkage driven by
motors A and B together. Its geometry is unknown, so the bridge maps
ankle A -> ankle pitch and ankle B -> ankle roll one-to-one.
"""

from __future__ import annotations

from dataclasses import dataclass

# Buses in the board's names (sbc-emu --board asimov-mcb).
BUS_LEFT_LEG = "can_left_leg"
BUS_RIGHT_LEG = "can_right_leg"
BUS_LEFT_ARM = "can_left_arm"
BUS_RIGHT_ARM = "can_right_arm"
BUS_WAIST_NECK = "can_waist_neck"
BUS_BMS = "can_bms"  # 500 kbit/s, battery: no traffic in the emulation (open question 2)

MOTOR_BUSES = (BUS_LEFT_LEG, BUS_RIGHT_LEG, BUS_LEFT_ARM, BUS_RIGHT_ARM, BUS_WAIST_NECK)
BUS_BITRATE = {b: 1_000_000 for b in MOTOR_BUSES} | {BUS_BMS: 500_000}

A6416 = "EC-A6416-P2-25"
A5013 = "EC-A5013-H17-100"
A3814 = "EC-A3814-H14-107"
A4315 = "EC-A4315-P2-36"
A4310 = "EC-A4310-P2-36"


@dataclass(frozen=True)
class MotorSpec:
    bus: str
    can_id: int
    name: str  # the motor's name on the robot
    joint: str  # the MuJoCo joint it drives
    model: str  # ENCOS model (bridge/encos.py MODELS)

    @property
    def is_leg(self) -> bool:
        return self.bus in (BUS_LEFT_LEG, BUS_RIGHT_LEG)


def _leg(bus: str, base: int, side: str) -> list[MotorSpec]:
    rows = [
        ("hip pitch", "hip_pitch", A6416),
        ("hip roll", "hip_roll", A5013),
        ("hip yaw", "hip_yaw", A3814),
        ("knee", "knee", A4315),
        ("ankle A", "ankle_pitch", A4310),  # assumed one-to-one (open question 1)
        ("ankle B", "ankle_roll", A4310),  # assumed one-to-one (open question 1)
    ]
    return [
        MotorSpec(bus, base + i, f"{side} {n}", f"{side}_{j}_joint", m) for i, (n, j, m) in enumerate(rows)
    ]


def _arm(bus: str, base: int, side: str) -> list[MotorSpec]:
    rows = [
        ("shoulder pitch", "shoulder_pitch", A5013),
        ("shoulder roll", "shoulder_roll", A4315),
        ("shoulder yaw", "shoulder_yaw", A3814),
        ("elbow", "elbow", A4310),
        ("wrist yaw", "wrist_yaw", A4310),
    ]
    return [
        MotorSpec(bus, base + i, f"{side} {n}", f"{side}_{j}_joint", m) for i, (n, j, m) in enumerate(rows)
    ]


MOTORS: tuple[MotorSpec, ...] = tuple(
    _leg(BUS_LEFT_LEG, 0x01, "left")
    + _leg(BUS_RIGHT_LEG, 0x07, "right")
    + _arm(BUS_LEFT_ARM, 0x0D, "left")
    + _arm(BUS_RIGHT_ARM, 0x12, "right")
    + [
        MotorSpec(BUS_WAIST_NECK, 0x17, "waist yaw", "waist_yaw_joint", A6416),
        MotorSpec(BUS_WAIST_NECK, 0x18, "neck yaw", "neck_yaw_joint", A4310),
        MotorSpec(BUS_WAIST_NECK, 0x19, "neck pitch", "neck_pitch_joint", A4310),
    ]
)

assert len(MOTORS) == 25
assert len({m.joint for m in MOTORS}) == 25
assert len({m.can_id for m in MOTORS}) == 25


def mapping_table() -> str:
    """The bus/ID/joint table as Markdown (printed by `python -m bridge --print-map`)."""
    lines = [
        "| Bus | CAN ID | Motor | MuJoCo joint | ENCOS model |",
        "|---|---|---|---|---|",
    ]
    for m in MOTORS:
        lines.append(f"| `{m.bus}` | 0x{m.can_id:02X} | {m.name} | `{m.joint}` | {m.model} |")
    return "\n".join(lines)
