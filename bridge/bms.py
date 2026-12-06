"""A battery management system on the CAN bus, speaking the JBD (Jiabaida) CAN protocol.

The host polls with remote frames (RTR, no data) on 0x100..0x110; the BMS answers each with an
8-byte data frame on the same ID: three big-endian 16-bit fields, then a CRC-16/Modbus of those
six bytes. Frames carrying fewer fields fill the rest with zeros.

  0x100  total voltage (10 mV), current (10 mA, signed; + = charging), remaining capacity (10 mAh)
  0x101  full capacity (10 mAh), cycle count, state of charge (%)
  0x102  balance status cells 1-16, cells 17-32, protection status
  0x103  FET status, production date (packed y/m/d), software version
  0x104  number of cells (high byte) and NTC sensors (low byte) in field 1
  0x105  NTC 1-3 temperatures (0.1 K)    0x106  NTC 4-6
  0x107  cell 1-3 voltages (mV)          0x108..0x110  cells 4-30, three per frame

The battery is a fixed, healthy pack: the bridge does not simulate charge or heat.
"""

from __future__ import annotations

from dataclasses import dataclass

FIRST_ID = 0x100
LAST_ID = 0x110


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def _frame(*fields: int, crc_le: bool = True) -> bytes:
    body = b"".join((f & 0xFFFF).to_bytes(2, "big") for f in (list(fields) + [0, 0, 0])[:3])
    crc = crc16_modbus(body)
    return body + crc.to_bytes(2, "little" if crc_le else "big")


@dataclass
class JbdBms:
    cells: int = 13
    cell_mv: int = 3900
    current_ma: int = -2000  # discharging
    full_mah: int = 20_000
    soc_pct: int = 80
    ntc: int = 2
    temp_c: float = 30.0
    cycles: int = 12
    sw_version: int = 0x0100
    date: int = (2026 - 2000) << 9 | 1 << 5 | 1  # 2026-01-01
    crc_le: bool = True

    def answer(self, can_id: int) -> bytes | None:
        """The data frame for a remote frame on can_id, or None (not a BMS ID)."""
        if not FIRST_ID <= can_id <= LAST_ID:
            return None
        f = lambda *x: _frame(*x, crc_le=self.crc_le)  # noqa: E731
        if can_id == 0x100:
            return f(self.cells * self.cell_mv // 10, self.current_ma // 10, self.full_mah * self.soc_pct // 100 // 10)
        if can_id == 0x101:
            return f(self.full_mah // 10, self.cycles, self.soc_pct)
        if can_id == 0x102:
            return f(0, 0, 0)
        if can_id == 0x103:
            return f(0b11, self.date, self.sw_version)  # charge and discharge FETs on
        if can_id == 0x104:
            return f(self.cells << 8 | self.ntc)
        if can_id in (0x105, 0x106):
            k = round(self.temp_c * 10 + 2731)
            first = (can_id - 0x105) * 3
            return f(*[k if first + i < self.ntc else 0 for i in range(3)])
        first = (can_id - 0x107) * 3
        return f(*[self.cell_mv if first + i < self.cells else 0 for i in range(3)])
