#!/usr/bin/env python3
"""Print the Asimov 1 hardware map that AS1-PLAN.md relies on, read from the KiCad PCB files.

Reads pad nets from the PCBs (more reliable than schematic geometry) in external/asimov-1
(fetch it with scripts/fetch-asimov-1.sh) and checks them against the device tree overlay.

    python3 scripts/hwmap.py            # print the tables
    python3 scripts/hwmap.py --check    # also exit 1 if a fact in EXPECTED no longer holds

Standard library only.
"""
import os, re, sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "external", "asimov-1", "electrical")
MCB = os.path.join(ROOT, "rpu/motion_control/board/board.kicad_pcb")
PDB = os.path.join(ROOT, "rpu/power_distribution/board/board.kicad_pcb")
HAT = os.path.join(ROOT, "media/hat/board/board.kicad_pcb")
DTS = os.path.join(ROOT, "rpu/motion_control/mcb-io.dts")


def footprints(path):
    """{reference: (value, {pad: net})} for every footprint on a KiCad 8 PCB."""
    pcb = open(path, encoding="utf-8").read()
    out = {}
    for m in re.finditer(r'\n\t\(footprint "[^"]+"(.*?)\n\t\)', pcb, re.S):
        body = m.group(1)
        ref = re.search(r'\(property "Reference" "([^"]+)"', body)
        val = re.search(r'\(property "Value" "([^"]+)"', body)
        if not ref:
            continue
        pads = {}
        for p in re.finditer(r'\(pad "([^"]*)"(.*?)\n\t\t\)', body, re.S):
            n = re.search(r'\(net (?:\d+ )?"([^"]*)"\)', p.group(2))
            if n and not n.group(1).startswith("unconnected"):
                pads.setdefault(p.group(1), n.group(1))
        out[ref.group(1)] = (val.group(1) if val else "", pads)
    return out


def short(net):
    return net.rsplit("/", 1)[-1]


def main():
    check = "--check" in sys.argv
    mcb, pdb, hat = footprints(MCB), footprints(PDB), footprints(HAT)
    problems = []

    # MCP2518FD (VDFN-14): pin 1 TXCAN, 4 INT, 13 nCS. SN65HVD230: pin 1 D (TX), 6 CANL, 7 CANH.
    mcps = {r: v for r, v in mcb.items() if v[0].startswith("MCP2518FD")}
    xcvr = {}
    for r, (val, pads) in mcb.items():
        if val == "SN65HVD230":
            xcvr[pads["1"]] = pads["7"].rstrip("+")          # TX net -> CANn
    # PDB connectors carrying each CANn+ (and the CAN3_BOARD loop-through).
    conn = {}
    for r, (val, pads) in pdb.items():
        for p, n in pads.items():
            m = re.fullmatch(r"/?(CAN\d|CAN3_BOARD)\+", n)
            if m:
                conn.setdefault(m.group(1), []).append(f"{r} {val}")

    # Overlay: spiN reg R -> label, interrupt.
    dts = open(DTS, encoding="utf-8").read()
    ov = {}
    for frag in re.finditer(r"target = <&(spi\d)>;(.*?)\n    \};", dts, re.S):
        for node in re.finditer(r"(can\d): mcp2518fd@(\d).*?interrupt-parent = <&(gpio\d)>;\s*interrupts = <(\d+) (\d)>", frag.group(2), re.S):
            ov[(frag.group(1).upper(), node.group(2))] = (node.group(1), f"{node.group(3)} pin {node.group(4)} type {node.group(5)}")

    print("CAN map (MCB + PDB pad nets, mcb-io.dts):")
    print(f"  {'SPI/CS':10} {'overlay':7} {'MCP':5} {'INT net':10} {'board net':9} PDB connectors")
    rows = []
    for ref, (val, pads) in sorted(mcps.items()):
        cs = short(pads["13"])                                # e.g. SPI0_CS1
        spi, c = cs.split("_CS")
        net = xcvr.get(pads["1"], "?")
        label, irq = ov.get((spi, c), ("?", "?"))
        ports = conn.get(net, [])
        if net == "CAN3":
            ports = ports + [p + " (via CAN3_BOARD)" for p in conn.get("CAN3_BOARD", [])]
        rows.append((spi, c, label, ref, short(pads["4"]), net, ports, irq))
    for spi, c, label, ref, irq_net, net, ports, irq in sorted(rows):
        print(f"  {spi + ' cs' + c:10} {label:7} {ref:5} {irq_net:10} {net:9} {', '.join(ports)}   [irq {irq}]")

    imu = [v for v in mcb.values() if v[0].startswith("LSM6DSV")]
    print("\nIMU:")
    for val, pads in imu:
        # LSM6DSV LGA-14: 1 SDO/SA0, 4 INT1, 9 INT2, 12 CS, 13 SCL, 14 SDA
        sa0 = pads.get("1", "nc")
        addr = {"GND": "0x6A", "+3V3": "0x6B"}.get(sa0, "?")
        print(f"  {val}: SCL={short(pads.get('13', 'nc'))} SDA={short(pads.get('14', 'nc'))} "
              f"SA0={sa0} -> I2C address {addr}, CS={pads.get('12', 'nc')} (high = I2C mode), "
              f"INT1={pads.get('4', 'nc')} INT2={pads.get('9', 'nc')}")

    rs485 = [r for r, v in mcb.items() if v[0].startswith("SN65HVD10")]
    print(f"\nRS485 transceivers placed on the MCB: {rs485 or 'none'}")

    print("\nPDB other connectors:")
    for r in sorted(pdb):
        val, pads = pdb[r]
        if r.startswith(("J117", "J118", "J120", "TP10")):
            print(f"  {r} {val}: " + " ".join(f"{p}={short(n)}" for p, n in sorted(pads.items())))

    print("\nPi 5 HAT (40-pin header nets):")
    def gpio_via_resistor(net):
        # The part's signal net reaches a header GPIO through one series resistor.
        for rr, (_, rp) in hat.items():
            if rr.startswith("R") and net in rp.values():
                other = [n for n in rp.values() if n != net]
                if other and re.fullmatch(r"/GPIO\d+", other[0]):
                    return f"{short(other[0])} via {rr}"
        return "none (not software-visible)"
    for r in ("SW101", "D101", "BUZZER101", "D102"):
        val, pads = hat[r]
        sig = [n for n in pads.values() if n not in ("GND", "+3V3", "+5V")]
        print(f"  {r} {val}: " + "; ".join(f"{short(n)} -> {gpio_via_resistor(n)}" for n in sig))

    if check:
        expected = {
            ("SPI0", "0"): ("can0", "CAN3"), ("SPI0", "1"): ("can1", "CAN0"),
            ("SPI1", "0"): ("can2", "CAN4"), ("SPI1", "1"): ("can3", "CAN1"),
            ("SPI4", "0"): ("can4", "CAN5"), ("SPI4", "1"): ("can5", "CAN2"),
        }
        got = {(s, c): (l, n) for s, c, l, _, _, n, _, _ in rows}
        if got != expected:
            problems.append(f"CAN map changed: {got}")
        if rs485:
            problems.append("RS485 transceivers now placed")
        if not imu or imu[0][1].get("1") != "GND":
            problems.append("IMU SA0 no longer GND")
        for p in problems:
            print("CHECK FAILED:", p)
        print("check:", "FAIL" if problems else "ok")
        sys.exit(1 if problems else 0)


if __name__ == "__main__":
    main()
