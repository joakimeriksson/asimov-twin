# Plan: emulate the Asimov 1's computers, closed-loop with its MuJoCo model

Status: phase 0 done (2026-12-05). Phase 1 done on sbc-emu branch `claude/radxa-cm5`
(open as sbc-emu PR #137). Phase 2 done on `claude/rk3588-spi-gpio` (commit 01997a0), open as sbc-emu PR #138,
stacked on #137. Phase 3 done on `claude/asimov-mcb` (commit f389f4a), open as sbc-emu PR #140, stacked on #138: Linux's
mcp251xfd brings up all six CAN buses (`scripts/asimov-mcb-can.txt`).

## Goal

Run the software of both Asimov 1 computers on emulated hardware, with
the motion-control side closed-loop against the robot's MuJoCo model,
before we have the physical robot.

## Two repositories

| Repository | Holds | Phases |
|---|---|---|
| [sbc-emu](https://github.com/joakimeriksson/sbc-emu) | Hardware models anyone can use: boards, SoC peripherals, chips, the host CAN back-end, the lock-step link | 1 to 5, 8a to 8d |
| asimov-twin (this one) | What is specific to the robot: MuJoCo bridge, actuator models, demos, run scripts | 0, 6, 7, 8e |

Work in sbc-emu follows its AGENTS.md and CONTRIBUTING.md and lands as
pull requests there: one branch and worktree per topic
(`git worktree add ../sbc-emu-<topic> -b claude/<topic> origin/main`),
`cargo test --workspace`, `cargo build --release` and the wasm check
before pushing, the board's `scripts/*.txt` boot scripts run by hand, the
Areas table in AGENTS.md kept current, and every device snapshotted
(`emu_core::snap`). Expect sbc-emu checked out next to this repository
(`../sbc-emu`). `scripts/setup.sh` fetches it and adds the phase worktree.

Keep sbc-emu's command-line flags generic (for example
`--can N=HOST:PORT`), so they serve any robot. The carrier's wiring goes
in a named board, `asimov-mcb`, on top of a plain `radxa-cm5`.

## Reproducing phase 0

```sh
sh scripts/fetch-asimov-1.sh          # external/asimov-1 at 8706ae8 (MESHES=1 adds the STLs)
python3 scripts/hwmap.py --check      # the CAN map, IMU, HAT and connector facts below, from the PCBs
```

`hwmap.py` reads pad nets from the KiCad PCB files (the placed parts and
their actual nets) and checks them against `mcb-io.dts`. `external/` is
fetched, never committed.

## Hardware map (verified)

Sources: asimov-1 at commit 8706ae8 (`electrical/`, `sim-model/`,
README), Menlo's docs at docs.menlo.ai/asimov/1, Menlo's Arm blog post on
the motion stack, and kernel source on git.kernel.org. "Inferred" marks
what the files imply but do not state.

### Motion Control Board (torso, the "RPU")

- Radxa CM5 (RK3588S2) on the MCB through three Hirose DF40 100-pin
  connectors. The Power Distribution Board (PDB) stacks on top and carries
  all external connectors except Ethernet and USB-C.
- Six MCP2518FD (`U601-U603`, `U607-U609`), each with its own 40 MHz
  crystal and an SN65HVD230 transceiver, plus a 120 Ω terminator per bus.
  SPI runs at 1.8 V from the CM5, level-shifted to 3.3 V by TXB0104s.
  The SN65HVD230 is a classic-CAN transceiver rated to 1 Mbps, so the
  buses are CAN 2.0, not CAN-FD data rates.
- Only the MCP2518FD's main INT pin (pin 4) is wired; INT0/INT1 and CLKO
  are not.
- The CAN map, from `hwmap.py`. The board nets (CAN0-CAN5) and the
  overlay's labels (can0-can5) are numbered differently:

| SPI, CS | Overlay label | Chip | IRQ (falling edge) | Board net | PDB connector | Bus |
|---|---|---|---|---|---|---|
| SPI0 cs0 (gpio3 21) | can0 | U602 | gpio4 2 | CAN3 | J106 NECK_PITCH, J112 NECK_YAW, J115 WAIST | Torso: neck pitch, neck yaw, waist yaw (3) |
| SPI0 cs1 (gpio4 0) | can1 | U607 | gpio4 1 | CAN0 | J104 LEFT_LEG | Left leg (6) |
| SPI1 cs0 (gpio4 4) | can2 | U603 | gpio4 5 | CAN4 | J113 BATT_IN | Battery (inferred: the BMS; the 500 kbps bus) |
| SPI1 cs1 (gpio0 27) | can3 | U608 | gpio0 28 | CAN1 | J105 RIGHT_LEG | Right leg (6) |
| SPI4 cs0 (gpio4 7) | can4 | U601 | gpio4 13 | CAN5 | J107 LEFT_ARM | Left arm (5) |
| SPI4 cs1 (gpio0 18) | can5 | U609 | gpio4 6 | CAN2 | J109 RIGHT_ARM | Right arm (5) |

- The torso bus is one chain (inferred from the PDB and the motor
  cables): MCB CAN3 → J106 → neck pitch → neck yaw → J112, joined on the
  PDB to J115 by the net CAN3_BOARD → waist yaw.
- Five motor buses carry 6 + 6 + 5 + 5 + 3 = 25 actuators. That matches
  Menlo's "25 motors on five buses, can0 to can4".
- SPI pin mux: SPI0 M2, SPI1 M2, SPI4 M0. Chip selects are GPIOs, not the
  controller's native CS.
- The overlay sets `spi-max-frequency = 20 MHz`, which mcp251xfd lowers
  to about 17 MHz (85 % of SYSCLK/2).
- IMU: one LSM6DSV (`U203`) on I2C7 M2 at address 0x6A (SA0 to GND, CS
  high for I2C mode).
  - INT1 and INT2 are not connected, so software must poll it.
  - The overlay enables `i2c7` but declares no IMU node. Menlo's firmware
    therefore reads it from user space (`/dev/i2c-7`), not through
    st_lsm6dsx (inferred).
- Debug UART: UART2 M0, brought out as test pads TP101/TP102 on the PDB,
  at 1.5 Mbaud (`scripts/serial.sh`).
- USB: two USB 2.0 host ports (USB2 HOST0/1) on PDB J118/J117, and a
  USB-C port on the MCB for MaskROM flashing (2207:350b).
- Ethernet: one RJ45 on the MCB, from the CM5's own GbE. A 1 m cable runs
  from it to the Pi 5, and Menlo's docs call it "private to the two
  computers".
- J120 "GPIO" on the PDB: four CM5 GPIOs (GPIO3_B7, C0, C4, D4)
  level-shifted to 5 V. Their use is not documented (see the open
  questions).

### Actuators (ENCOS EC-A series; Menlo's docs give part numbers, not the brand)

| Joints | Model | Rated / peak (N·m) |
|---|---|---|
| Hip pitch, waist yaw | EC-A6416-P2-25 | 40 / 120 |
| Hip roll, shoulder pitch | EC-A5013-H17-100 | 30 / 90 |
| Hip yaw, shoulder yaw | EC-A3814-H14-107 | 20 / 60 |
| Knee, shoulder roll | EC-A4315-P2-36 | 25 / 75 |
| Ankle A, ankle B, elbow, wrist yaw, neck yaw, neck pitch | EC-A4310-P2-36 | 12 / 36 (ankles 40 and 17 rated in joint space) |

- Protocol: ENCOS's own. It is classic CAN with standard 11-bit IDs at
  1 Mbps. Commands use MIT-style packing (position, velocity, kp, kd,
  torque), and a motor replies only when polled.
- The documentation is ENCOS's "调试技术手册 V1.16" (debug technical
  manual), which is only published inside a community repository
  (github.com/yujiuyeguo/s100-encos-control). Saleae has a decoder for it
  (github.com/miles-p/ENCOS-CAN-Decoder).
- Menlo names no protocol. Its CAN mapping page says "under
  confirmation".
- The ankles are a parallel linkage: motors A and B together drive ankle
  pitch and roll.

### Head ("Head Compute Unit")

- Raspberry Pi 5. Its links:
  - Ethernet to the CM5 (above).
  - Wi-Fi for the user's network (mDNS `<name>.local`, falling back to a
    hotspot `asimov-XXXX` at 10.42.0.1).
- Head board (EasyEDA Pro; PCB only, no schematic sheets in the file):
  - Audio is a TI PCM2900C, a USB 1.1 audio codec (stereo ADC/DAC,
    12 MHz crystal), not I2S. It connects to the Pi through a USB-C to
    USB-A cable, so Linux sees a USB Audio Class 1 card (`snd-usb-audio`).
  - An NS4110B class-D amplifier drives the one speaker.
  - The microphones are GTA2718B parts.
  - The board also has a 5 V DC-DC module and an XC6220 3.3 V regulator.
- HAT (`hwmap.py`):
  - Button: GPIO4, active low through 430 Ω, 2.2 kΩ pull-up.
  - Green LED: GPIO17, active high.
  - Buzzer: GPIO27. The GSD9605YB-3V2800 is a magnetic transducer rated
    at 2.8 kHz, so it probably needs a toggled drive.
  - Red LED: the TPS26631 eFuse's fault output, not visible to software.
- Camera: 2 MP monocular. Its interface (CSI or USB) is not in the files.

### Simulation model

- `sim-model/asimov_1_25dof/xml/asimov_1_25dof.xml`:
  - A floating base and 25 hinge joints with ranges, armature and
    `actuatorfrcrange`.
  - No actuators: "the training code configures them".
  - Timestep 0.005 s.
  - IMU sensors (gyro, accelerometer, velocimeter, framequat) at the site
    `imu_in_pelvis`.
- Joint torque limits match the actuator table. Ankle pitch and roll are
  ±40 and ±17 N·m: the model has ankle joints, not the A/B motors.
- The model's IMU is in the pelvis, while the board's LSM6DSV is in the
  torso, above the waist yaw. Menlo's kit lists "IMUs" (plural).
- Validated by Menlo with MuJoCo 3.4.0. Meshes total 118 MB (fetched on
  demand).

### Menlo's software (for reference; not released)

- CM5:
  - Debian with a PREEMPT_RT kernel (version not stated).
  - 200 Hz control loop polling the motors, 500 Hz IMU fusion, 50 Hz
    ONNX policy.
  - SCHED_FIFO threads pinned to A76 cores.
- Pi 5: media, LiveKit and the web UI.
- Images `asimov-rpu-<ver>.img.xz` and `asimov-rpi-<ver>.img.xz` are
  available only on request.
- Menlo's own processor-in-the-loop runs the firmware against SocketCAN
  vcan0-4 with an actuator emulator that adds 0.4-2 ms reply delays. Our
  emulation reaches the same software one layer lower: on the real kernel
  driver.

### Corrections to the original facts

1. The six buses are not "left leg, right leg, left arm, right arm, torso"
   plus one unnamed: the sixth bus (SPI1 cs0, net CAN4) goes to the
   battery connector. The torso bus carries neck pitch, neck yaw and
   waist yaw, chained through the PDB.
2. The overlay's labels can0-can5 are not the board's CAN0-CAN5 (table
   above).
   - Neither fixes the Linux interface names: Linux names CAN netdevs in
     probe order.
   - The plan must not assume `can0` is any particular bus.
3. There is no RS485 port. The `rs485.kicad_sch` sheet (two SN65HVD10 on
   UART0/UART4) is not instantiated in the board schematic, and no
   SN65HVD10 is placed on the PCB.
4. The IMU is on I2C7 at 0x6A with no interrupt lines.
5. The "falling-edge interrupts on gpio0/gpio4" are confirmed, and there
   is a detail worth modelling exactly: the MCP2518FD's INT is
   level-active-low, the overlay asks for falling-edge, and the driver
   reads the interrupt status in a loop until it is clear.
6. The carrier's "two USB 2.0 ports" are on the PDB. The MCB's own USB-C
   is for flashing.
7. The Pi 5 and the CM5 are linked by a direct Ethernet cable. The kit's
   "network board" is not in the electrical files (see the open
   questions).
8. Head audio is a USB codec, not I2S (phase 8d changes).
9. The MuJoCo model has ankle pitch/roll joints and no actuators. The
   bridge must convert between the A/B motors and the joints.

### What sbc-emu has today (survey at 89aa35a)

- **RK3588:** `rk3588/` serves only `orangepi5`.
  - 4× A55 + 4× A76, GICv3, UART2, arch timer, DW MMC (PIO), GMAC1 +
    YT8531, generic xHCI, generic ECAM PCIe, VOP2/HDMI, I2S-TDM, I2C6
    (rk3x) with ES8388, GRF, SCMI clocks/resets, Mali-G610.
  - Missing: CRU, PMU, pinctrl, GPIO, SPI, other I2C buses and eMMC.
  - RAM is capped at 2 GiB.
- **Device tree:** always generated (`rk3588/src/boot.rs`). There is no
  `--dtb` path for RK3588. RK3288/H3/Tegra210 have one (patching a stock
  DTB like U-Boot), to copy if needed.
- **GPIO:** `rockchip-rk3288/src/gpio.rs` is the v1 bank. RK3588 uses v2
  (hi-word write masks, different offsets).
- **SPI:** there is no SPI slave trait. The Pi 4's MCP3008 is hardwired
  into its SPI model.
- **I2C:** there is a shared `peripherals::i2c::I2cDevice` trait with
  many chips behind it. `imu_motion.rs` (esp crates) drives IMU samples
  deterministically from guest time.
- **Host links and lock-step:**
  - There is no CAN of any kind and no record/replay.
  - Host links today (`--net nat`, `--rover-uart`, `--usb-serial`) are
    polled on the wall clock and are not repeatable.
  - There is no lock-step co-simulation. Only an NDJSON
    `hello/step/stop/done` design for Cooja exists, in
    `docs/history/SBC-EMUPLAN.md`.
- **Reusable for the Pi 5:**
  - PCI `Function` trait; Pi 4 PCIe + VL805 xHCI; BCM43455 Wi-Fi
    (`peripherals/src/bcm43455`, brcmfmac).
  - USB audio card and UVC webcam (both used by ugv-rover-twin on the
    Orin).
- **CI:** cargo tests on macOS, Linux and wasm. There are no real-kernel
  boot tests in CI. Guest-dependent tests skip when `cache/` is empty.

## Decisions

1. **CM5 kernel: Debian's generic arm64 kernel, mainline-based, with a
   device tree sbc-emu generates.**
   - The DT follows mainline `rk3588s-radxa-cm5.dtsi`, first in Linux 7.0
     (its node names, `vcc_3v3_s3`, the RK806 rails as fixed regulators),
     plus the nodes of `mcb-io.dts` translated in.
   - Why not Radxa's vendor 6.1 kernel:
     - The overlay is plain mainline. It uses `microchip,mcp2518fd`, the
       pinctrl labels `spi0m2_pins`/`i2c7m2_xfer`/`pcfg_pull_*` exist in
       mainline, and `vcc_3v3_s3` exists in mainline's CM5 dtsi.
     - `max-freq` is a dead BSP property that no kernel reads, vendor or
       mainline.
     - Menlo says only "Debian with PREEMPT_RT".
     - sbc-emu's RK3588 already boots Debian 6.12 and Armbian 6.18 kernels
       on generated DTs, with no CRU.
   - Phase 1 must confirm that Debian's kernel has `spi-rockchip`,
     `gpio-rockchip`, `i2c-rk3x`, `mcp251xfd` and `st_lsm6dsx` (6.2+), as
     modules in the initramfs.
   - Prefer 6.12 (the existing fixture). Move to a 7.x Debian kernel only
     if it lacks one of them.
   - Test with Menlo's own image (`asimov-rpu`) when we have one.
2. **A test keeps the generated DT honest to `mcb-io.dts`.** `hwmap.py`
   (here) and a check in sbc-emu compare the generated `asimov-mcb` nodes
   (SPI buses, `reg`, `cs-gpios`, interrupts, clock, I2C7) against the
   overlay compiled with `dtc`. Then the overlay stays the source of
   truth without an overlay loader.
3. **Pi 5 kernel: Raspberry Pi OS Lite's `rpi-6.12` kernel with its own
   `bcm2712-rpi-5-b.dtb`**, `/chosen` and `/memory` patched as the
   firmware would.
   - This uses the stock-DTB path, not a generated tree, because the RP1's
     description (`rp1.dtsi`) is large and the stock kernel expects it
     exactly.
   - Mainline only has the RP1 since 6.17 (Ethernet, GPIO and USB since
     6.18, I2C since 7.1, SPI after 7.3) and stays a fallback.
4. **CM5 RAM: 2 GiB** (sbc-emu's current cap) until something needs more.
   Real CM5s have 4-16 GB; lifting the cap is a separate sbc-emu PR.
5. **Lock-step is part of phase 4, not phase 6.**
   - The host CAN back-end gets two modes:
     - **free-running:** a socket per bus, like `--rover-uart`; not
       repeatable.
     - **lock-step:** one socket to a co-simulator. sbc-emu owns the
       virtual clock and stops every period P (default 1 ms of virtual
       time). It sends the frames each bus transmitted, with timestamps,
       and waits for the co-simulator's frames and sensor inputs for the
       next period.
   - Base the lock-step mode on the NDJSON `hello/step/done` design in
     `docs/history/SBC-EMUPLAN.md`.
   - Phase 5's host-settable IMU samples ride the same link.
6. **Actuator layer: generic below, ENCOS above.**
   - The bridge models a motor as a CAN node (ID, poll/reply, latency)
     around a joint PD/torque model.
   - The ENCOS frame encoding is one codec module, each field cited to
     the ENCOS V1.16 manual, which is fetched by script and not
     committed.
   - Phase 7's controller is ours, so it works with the codec whether or
     not Menlo's firmware ever runs.
7. **Bus-to-interface naming:** the emulated board probes the six
   controllers in DT order (SPI0 cs0, cs1, SPI1, SPI4). The demo finds
   each bus by its SPI device path
   (`/sys/bus/spi/devices/spiN.C/net/*`), never by `canN`.

## Open questions

1. **Ankle linkage geometry** (A/B motor angle ↔ ankle pitch/roll). It is
   in the mechanical CAD (not fetched) or Menlo's firmware.
   - Until known, the bridge maps A→pitch and B→roll one-to-one and says
     so.
   - Check against the joint-space ratings: ankle A 40 N·m, ankle B
     17 N·m.
2. **Motor CAN IDs** on each bus, and the 500 kbps bus: is CAN4 the
   battery's BMS, and what protocol does it speak?
   - Without an answer, the battery bus carries no traffic in the
     emulation.
3. **ENCOS protocol details**: command and reply formats, ID scheme and
   how many motors per poll. Find out whether a manual can be fetched
   from a stable URL; the community repo is the only copy found.
   - Answered for phase 6 from the V1.16 manual (`bridge/encos.py`
     cites each field): the MIT command (§9.1.1) is one 8-byte frame to
     the motor's ID and always gets one 8-byte type 1 reply (§10.1); one
     motor per poll. Ranges per model are in table 9-1. Still open: the
     stable URL, and whether Menlo's firmware changes any range.
4. **Which IMU the firmware uses** for the body state: the torso LSM6DSV
   (on the board) or a pelvis IMU, which the model and the kit's "IMUs"
   suggest, possibly on a PDB USB port. Decides where the bridge samples
   MuJoCo's IMU.
5. **J120's four 5 V GPIOs** (GPIO3_B7/C0/C4/D4): fan, status LEDs or
   e-stop? Modelled as plain GPIOs, logged.
6. **The "network board"**: not in the electrical files. If it is a
   switch between the Pi and the CM5, nothing changes. If it carries a
   4G/5G modem, it is out of scope.
7. **Camera interface**: CSI-2 (the Pi 5's MIPI ports, behind the RP1, a
   large job) or USB UVC (sbc-emu has one).
8. **IP addresses** on the Pi-CM5 link: not published. Use 10.0.0.1/2
   until Menlo's images say otherwise.
9. **Buzzer drive:** a steady level or toggling? A magnetic 2.8 kHz
   transducer suggests toggling. Model GPIO27 as a logged pin plus a tone
   detector.
10. **Edge interrupt with a level source:** with a falling-edge trigger,
    the mcp251xfd IRQ thread must clear every cause, or INT stays low and
    no new edge comes. The model reproduces this faithfully (INT is a
    level, the GPIO bank detects edges); phase 3 has a test for it.

## Phases

One branch and pull request each, in the repository named. Each phase
ends with the tests listed, its docs updated (sbc-emu:
`docs/radxa-cm5.md`, `docs/asimov-mcb.md`, `docs/raspberry-pi-5.md`;
here: AS1-README.md) and a script that reproduces the result.

| # | Repository | Phase |
|---|---|---|
| 0 | asimov-twin | Verify the facts and complete this plan. **Done; waiting for review.** |
| 1 | sbc-emu | `radxa-cm5` board. **Done**: PR [#137](https://github.com/joakimeriksson/sbc-emu/pull/137) (`claude/radxa-cm5`, 936fde4). |
| 2 | sbc-emu | Rockchip SPI controller and RK3588 GPIO banks. **Done**: PR [#138](https://github.com/joakimeriksson/sbc-emu/pull/138) (`claude/rk3588-spi-gpio`, 01997a0), stacked on #137; the `SpiDevice` trait (phase 3's "SPI slave trait") came with it. |
| 3 | sbc-emu | MCP2518FD model, SPI slave trait, `asimov-mcb` board. **Done**: PR [#140](https://github.com/joakimeriksson/sbc-emu/pull/140) (`claude/asimov-mcb`, f389f4a), stacked on #138; frames in by script (`can BUS FRAME`), out to `--can-log`. The IMU stays in phase 5. |
| 4 | sbc-emu | Host CAN back-end, record/replay, lock-step link. **Done** (lock-step, record, replay): PR [#141](https://github.com/joakimeriksson/sbc-emu/pull/141) (`claude/can-cosim`, 5a6838d, 9794b78); `docs/cosim.md`. The free-running socket/SocketCAN back-end is not done. |
| 5 | sbc-emu | LSM6DSV model on I2C7. **Done** (2026-12-06): sbc-emu PR [#142](https://github.com/joakimeriksson/sbc-emu/pull/142) (`claude/asimov-imu`, caba896, stacked on #141). `/dev/i2c-7` as on the robot, and Linux's `st_lsm6dsx` reads gravity from the model. The bridge sends MuJoCo's IMU samples in lock-step. The controller damps its ankles with the gyro, and with that it survives a 140 N push that makes it fall without. |
| 6 | asimov-twin | MuJoCo bridge and actuator models. **Done** (`bridge/`, AS1-README "Bridge"): verified with the real emulator in phase 7; sends IMU samples and applies pushes (phase 5). |
| 7 | asimov-twin | Stand-still demo and regression test. **Done** (2026-12-06): `scripts/run-standstill.sh` passes (60,000 commands, 60,000 replies, 11.5 s standing, pelvis 0.610-0.616 m) and `scripts/check-standstill-repeat.sh` gives byte-identical sessions and traces. Pure joint PD (no IMU yet). |
| 8a | sbc-emu | `pi5` board. **Done** (2026-12-06): branch `claude/pi5` (ed9834f). Raspberry Pi's stock `kernel_2712.img` (6.18, 16 KiB pages) boots to a shell on 4 A76 cores; 16 KiB granule support added to `arm-a64`. |
| 8b | sbc-emu | PCIe `pcie2`, MIP0 MSI, the RP1: Ethernet (macb, DHCP and TCP verified), USB (2× DWC3 xHCI), GPIO (54 lines). **Done** (2026-12-06): PR [#144](https://github.com/joakimeriksson/sbc-emu/pull/144) (`claude/pi5-rp1`, 5cc77be, stacked on 8a). RP1 I2C/SPI/PWM/UART not yet. |
| 8c | sbc-emu | Wi-Fi (CYW43455 on SDIO). Not started. |
| 8d | sbc-emu | `--board asimov-head`: HAT button/LED/buzzer (host-visible, `button`, `wait-gpio`, `gpio` events), PCM2900C USB audio (WAV in/out round-trips), optional UVC camera. **Done** (2026-12-06): `claude/pi5-head` (4dadb68, stacked on 8b). |
| 8e | asimov-twin | Both boards in one run. **Done** (2026-12-06): `scripts/run-both-lockstep.sh` (`scripts/asimov-both.yaml`): head (`asimov-head`), CM5 (`asimov-mcb`) and the MuJoCo world under agent-sim-protocol's lock-step kernel, the boards' eth0 on one 1 GbE wire (sbc-emu `claude/lockstep-eth`, 142311c: `--net lockstep`). Ping 5/5 (RTT avg 2.0 ms, then 1.7 ms with the robot standing) and a TCP exchange both ways while the stand-still runs (60,000/60,000 replies, 11.59 s standing, pelvis 0.610-0.616 m); two runs' events.ndjson and session.ndjson byte-identical; 55-59 s wall for 20 s. AS1-README "Both boards in one run". |
| A2 | sbc-emu + agent-sim-protocol | Lock-step as a csim v1 node (`--lockstep`), the bridge as a v1 world node. **Done** (2026-12-06): sbc-emu `claude/lockstep` (42e5348); asimov-twin `scripts/run-standstill-lockstep.sh`; the stand-still passes under the kernel and repeats byte for byte; it is agent-sim-protocol's vector `conformance/vectors/asimov/standstill-lockstep`. |
| M | asimov-twin (private) | Menlo's own motion firmware on the emulated board. **In progress**: it boots, finds all motors, the IMU and a battery (bridge `--period-us`, `--motor-offsets`, `--bms`) and holds its safe mode without faults; moving further needs the head's command protocol (from the Pi image). 2026-12-06: the vendor's software ran on both boards (the head image on the emulated Pi 5, the motion firmware on the CM5) on one Ethernet wire and one clock with the MuJoCo world under the lock-step kernel; the head's software commanded the firmware into standing and the robot stood after the gantry let go. Notes and run kit in `cache/menlo/` only. |

1. **`radxa-cm5` board** on the rk3588 crate:
   - A `Board::RadxaCm5` with root compatible `radxa,cm5-io`,
     `radxa,cm5`, `rockchip,rk3588s`, generated DT.
   - UART2 console at 1.5 Mbaud, 8 cores, 2 GiB.
   - A pinned fixture script (Debian kernel + Alpine initramfs carrying
     the modules above), `scripts/radxa-cm5-shell.txt`, a quickstart
     case and a snapshot test.
   - Test: boot to a shell; `cat /proc/device-tree/compatible`;
     `modprobe` each needed module succeeds (`modinfo` lists them).
   - Result (2026-12-05): `scripts/radxa-cm5-shell.txt` passes in 7 s
     wall. It reaches the shell at 0.8 s virtual, with 8 CPUs, the timer,
     tmpfs, all nine modules (24 with dependencies) loaded, `vcan` up,
     `eth0` link up at 1 Gbps (`rgmii-id`), and a reboot. Debian 6.12 has
     every driver needed, so no kernel change.
     - The board is a `BoardModel` on the rk3588 machine, and its id tags
       its snapshots.
     - A ping to the emulator's virtual gateway was left out: a local
       safety hook blocks commands that name that address. Run it by hand
       if wanted.
2. **Rockchip SPI (`rockchip,rk3588-spi` with its `rockchip,rk3066-spi`
   fallback, as mainline's rk3588s DT has it) and RK3588 GPIO v2 banks
   with interrupts**, at
   the register level the stock drivers use: `spi-rockchip.c` in PIO/IRQ
   mode (no `dmas` in the DT) and `gpio-rockchip.c` v2.
   - Registers are cited from those drivers and the RK3588 TRM.
   - SPI0, SPI1 and SPI4 at their RK3588 addresses; GPIO0-4.
   - Tests:
     - Unit tests per register.
     - In the guest: `spidev_test` loopback on SPI0 with a test loopback
       device.
     - `gpiomon` sees a falling edge on gpio4 2 driven by the boot
       script's `gpio` command.
     - An interrupt count in `/proc/interrupts`.
3. **MCP2518FD model** driven by the unmodified mainline `mcp251xfd`
   driver, and the `asimov-mcb` board on `radxa-cm5` that wires six of
   them as in the table above.
   - The model covers the SPI instruction set with CRC variants, the
     registers and message RAM the driver touches, the TEF, the RX FIFO,
     timestamps (TBC from the 40 MHz clock), and INT as a level.
   - It also adds a generic `SpiDevice` trait to `peripherals`; the Pi 4's
     MCP3008 can move onto it later.
   - The DT carries the overlay's nodes, and a test compares them against
     the compiled `mcb-io.dts` (decision 2).
   - Tests:
     - All six interfaces come up (`ip link set canN up type can bitrate
       1000000`, the battery bus at 500000).
     - `cansend`/`candump` pass frames between two controllers looped onto
       one emulated bus.
     - The edge-interrupt test: a burst of frames while the IRQ thread is
       busy loses none.
     - `ip -details link` shows the right clock (40 MHz).
4. **Host CAN back-end**, generic flags:
   - `--can N=HOST:PORT`: free-running socket per bus.
   - `--can-record FILE` and `--can-replay FILE`.
   - `--cosim HOST:PORT`: the lock-step link of decision 5.
   - Frames carry virtual timestamps.
   - On Linux hosts, an optional SocketCAN vcan bridge in free-running
     mode only.
   - Tests:
     - A recorded run replayed gives an identical `candump` log in the
       guest.
     - A Python test co-simulator echoes frames in lock-step, and two runs
       give byte-identical traces.
5. **LSM6DSV model** on I2C7 at 0x6A, registers from the LSM6DSV
   datasheet and `st_lsm6dsx`. Gyro and accelerometer samples come from
   the lock-step link, or from a deterministic motion function as in
   `imu_motion.rs`. FIFO and interrupts are not modelled (INT pins not
   connected).
   - Tests:
     - `i2cget -y 7 0x6a 0x0f` reads WHO_AM_I 0x70.
     - With an `st,lsm6dsv` test node, the IIO raw reads match the
       injected samples.
6. **Python bridge** (`mujoco` package, here):
   - It is the lock-step co-simulator. It steps the 25-DoF model at 1 kHz
     (decision 5's 1 ms period) and answers on the five motor buses as
     the 25 actuators (ENCOS codec, generic motor model, fixed reply
     latency of 0.5 ms, or seeded jitter like Menlo's emulator).
   - It feeds the LSM6DSV from the model's IMU site (open question 4) and
     adds the A/B ankle mapping (open question 1).
   - The model's missing actuators are added at load time from the
     actuator table, without editing Menlo's XML.
   - Tests:
     - A pure-Python test drives the bridge with scripted CAN frames and
       checks the joint response.
     - `scripts/run-bridge-selftest.sh`.
7. **Demo and regression test:**
   - A small PD stand-still controller on the emulated CM5 (ours, C or
     Python with SocketCAN, buses found by SPI path per decision 7)
     keeps the robot upright for 10 s of virtual time.
   - Two runs give identical CAN traces (`--can-record`), and the pelvis
     height stays within 2 cm.
   - `scripts/run-standstill.sh` and a viewer like ugv-rover-twin's.
8. **Raspberry Pi 5** (final task, headless; several pull requests):
   - a. **`pi5` board:**
     - BCM2712 with Cortex-A76 cores (reuse the A76 profile from rk3588),
       GIC-400 (GICv2), arch timer.
     - PL011 debug UART, SD card (Broadcom SDHCI).
     - Stock `rpi-6.12` kernel and DTB to a shell, without the RP1.
     - Test: boot script reaches a shell.
   - b. **The PCIe root complex (`pcie2`) and the RP1 behind it** (PCI
     1de4:0001), as `drivers/misc/rp1` and the stock drivers use them:
     - Ethernet (Cadence GEM, `macb`).
     - USB (two DWC3 xHCI, reusing the generic xHCI).
     - GPIO, I2C, SPI and PWM on the 40-pin header.
     - Interrupts over the RP1's MSI-X.
     - I2S is dropped: no head peripheral uses it.
     - Tests: `lspci` shows the RP1; `ip link` shows eth0; `lsusb`
       shows the root hubs; `gpioinfo` lists the RP1's 54 lines.
   - c. **Wi-Fi:** the Pi 5 has the same CYW43455 on SDIO as the Pi 4, so
     reuse `peripherals/src/bcm43455`. Test: `iw dev wlan0 scan` and a
     join, as on the Pi 4.
   - d. **The head's peripherals:**
     - The HAT: button on GPIO4 (active low), LED on GPIO17, buzzer on
       GPIO27, all logged and settable from the host.
     - The PCM2900C as a USB Audio Class 1 device on an RP1 USB port,
       reusing sbc-emu's USB sound card model with the PCM2900C's
       descriptors, capture and playback to host WAV files.
     - The camera only if it is USB (open question 7), reusing the UVC
       model. If it is CSI-2, document it as missing.
     - Tests: `aplay -l` shows the PCM2900C; a recorded WAV round-trips;
       `gpioset`/`gpioget` on the HAT pins.
   - e. **Both boards in one run** (here):
     - The emulated Pi 5 and CM5 on one Ethernet link and one virtual
       clock. The lock-step co-simulator (phase 6's bridge) is the clock
       master for both and forwards Ethernet frames between them.
     - Test: a ping and a TCP connection between them while the phase 7
       demo runs, with identical traces across two runs.
   - Out of scope for the Pi 5: VideoCore VII GPU, HDMI, video codecs,
     CSI-2 (unless open question 7 says otherwise).

## Rules

- Model registers from the Linux driver source and datasheets. Never guess
  a register; write down the source for each one.
- No vendor binaries or OS images in either repository; fetch scripts only.
  The same goes for the ENCOS manual and Menlo's files (`external/`).
- Every sbc-emu phase ends with a test in its CI and an update to its
  board page (docs/asimov-mcb.md, docs/raspberry-pi-5.md) saying what
  works, how it was tested and what is missing.
- Every asimov-twin phase ends with a script that reproduces its result
  and an update to AS1-README.md.
- If a fact above turns out wrong, fix this plan and tell me; do not work
  around it silently.
