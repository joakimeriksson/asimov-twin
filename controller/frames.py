"""Write the stand-still controller's command file: one ENCOS MIT frame per motor, encoded by the
bridge's codec (bridge/encos.py, the one place the ENCOS format lives) from the standing pose and
gains (bridge/standing.py). Each line: the bus's SPI device, the motor's CAN ID, the 8 data bytes.

    uv run --project bridge python -m controller.frames > out/controller/standstill.txt
"""
from bridge.encos import MODELS, encode_mit
from bridge.robot import MOTORS
from bridge.standing import command

# the board's wiring: each bus's MCP2518FD by SPI device (AS1-PLAN decision 7: never by canN)
SPI = {
    "can_waist_neck": "spi0.0",
    "can_left_leg": "spi0.1",
    "can_bms": "spi1.0",
    "can_right_leg": "spi1.1",
    "can_left_arm": "spi4.0",
    "can_right_arm": "spi4.1",
}

print("# stand-still: bus (SPI device), motor CAN ID (hex), ENCOS MIT command (hex); joint in the comment")
for m in MOTORS:
    data = encode_mit(command(m.joint), MODELS[m.model])
    print(f"{SPI[m.bus]} {m.can_id:03x} {data.hex()}  # {m.joint}")
