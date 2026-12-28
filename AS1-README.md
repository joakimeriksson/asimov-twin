# asimov-twin: the Asimov 1 humanoid, emulated

Site: [joakimeriksson.github.io/asimov-twin](https://joakimeriksson.github.io/asimov-twin/) (from `docs/`).

Status: phase 0 (planning) done, waiting for review. Phase 6 (the MuJoCo
bridge, below) runs against a fake emulator client; see
[AS1-PLAN.md](AS1-PLAN.md).

The Asimov 1 has two computers. This repository ties emulators of both
together and puts them in a physics simulation of the robot.

| On the robot | Emulated by | Role |
|---|---|---|
| Radxa CM5 on the Motion Control Board (torso) | [sbc-emu](https://github.com/joakimeriksson/sbc-emu) `--board asimov-mcb` (planned) | Motion control: six CAN buses to 25 actuators, IMU |
| Raspberry Pi 5 (head) | [sbc-emu](https://github.com/joakimeriksson/sbc-emu) `--board pi5` (planned) | Media and networking: microphones, speaker, camera |

The hardware models (boards, chips, buses) live in sbc-emu. This
repository holds what is specific to the robot: the MuJoCo bridge, the
actuator models, the run scripts and the demos.

Hardware source: [menloresearch/asimov-1](https://github.com/menloresearch/asimov-1)
(schematics, device tree overlay, MuJoCo model).

Asimov is a product of Menlo Research. This is an independent project,
not affiliated with or endorsed by Menlo Research; the name only says
which hardware it emulates.

## Getting the hardware sources

```sh
sh scripts/fetch-asimov-1.sh          # asimov-1 electrical/ and sim-model/ into external/ (pinned)
python3 scripts/hwmap.py --check      # the CAN bus map, IMU, HAT pins, read from the KiCad PCBs
```

`external/` is fetched, never committed.

## Bridge (phase 6)

`bridge/` is the lock-step co-simulator. It listens for sbc-emu's
`--board asimov-mcb` lock-step link, plays the robot's 25 ENCOS motors on
the five motor CAN buses, and steps Menlo's 25-DoF MuJoCo model at 1 kHz.

```sh
MESHES=1 sh scripts/fetch-asimov-1.sh        # the model's STL meshes
sh scripts/setup.sh                          # external/encos/ (the codec's sources; tests cross-check them)
sh scripts/run-bridge-selftest.sh            # codec, wire format, 10 s standing, determinism
uv run --project bridge python -m bridge     # listen on 127.0.0.1:7600, outputs to out/bridge/
uv run --project bridge python -m bridge --help
```

Without the model the tests that build the bridge skip, saying what to fetch. So do the ones
that need `external/encos/`, a duck-sim checkout (`$DUCK_SIM`, default `../duck-sim`) or
agent-sim-protocol (`$AGENT_SIM_PROTOCOL`, default `~/work/agent-sim-protocol`). CI
(`.github/workflows/ci.yml`) fetches all of them and runs the tests on Python 3.11 and 3.13 with
`NO_SKIPS=1`, so a skip fails there, with MuJoCo rendering on Mesa's EGL (`MUJOCO_GL=egl`: the
runner has no display); it also runs pyflakes (`uvx ruff check`).

Each session writes `out/bridge/trace.csv` (every 10 ms by default: base
position and orientation, then q, qd and torque per joint, then `push_n`
and the IMU sample `imu_gx..imu_gz`, `imu_ax..imu_az`),
`can.ndjson` (every frame both ways) and `summary.json` (pelvis height
min/max after release, `fell`, `pushes`, frame counts, the trace's
SHA-256). Same inputs give byte-identical outputs.

- **Protocol:** NDJSON over TCP, `hello`/`step`/`done`/`stop`, times in
  ns of the board's virtual time, period 1 ms (AS1-PLAN decision 5; the
  frozen spec is in the docstring of `bridge/cosim.py`, and
  `bridge/tests/test_protocol.py` pins it byte for byte).
- **IMU (phase 5):** if the emulator's hello has a truthy `imu` field
  (sbc-emu sends `"imu":"i2c7"` for the LSM6DSV), every `done` gains
  `"imu":{"t":t1,"gyro":[gx,gy,gz],"accel":[ax,ay,az],"temp":25.0}`,
  sampled at t1: gyro rad/s from the model's `imu_ang_vel`, accel m/s²
  from `imu_lin_acc` (specific force: about +9.81 on the up axis at rest),
  6 decimals. Sent on the gantry too. Without `imu` in the hello nothing
  changes. Taking samples does not change the trajectory.
- **Push:** `--push-at SECONDS [SECONDS ..]` (repeatable) `--push-force N`
  (default 100) `--push-ms MS` (default 60) `--push-dir x|y|-x|-y`
  (world axes, default x) applies that force to `pelvis_link` through
  `xfrc_applied` for every physics step starting in the window. `fell` in
  summary.json: the pelvis went below 0.35 m after release.
- **Codec:** `bridge/encos.py`, every field cited to ENCOS's debug manual
  V1.16 (MIT command §9.1.1, type 1 reply §10.1, per-model ranges table
  9-1, queries §9.3/§10.5, 0x7FF §7.2/§8.1).
- **Motor model:** per command the motor stores the MIT setpoints and
  applies `kp*(p_des-q) + kd*(v_des-qd) + t_ff` every physics step,
  clamped to the joint's `actuatorfrcrange` (torque actuators added at
  load time; Menlo's XML is not edited). No command: zero torque. ENCOS's
  500 ms heartbeat: a motor that gets no command for 500 ms goes back to
  zero torque (`--no-heartbeat` turns that off).
- **Gantry:** the pelvis is welded in place (feet 1 mm above the floor)
  while the guest boots. It is released 500 ms after every leg motor has
  had a command with non-zero gain or torque (`--release-delay-ms`), or at
  `--release-at SECONDS`; `--gantry` never releases. On release the base
  is set down so the feet are 1 mm above the floor.
- **Standing:** `bridge/standing.py` holds the pose and gains that keep
  the model up for 10 s with pure joint PD (hips/knees kp 300, kd 5;
  ankles 200/5 pitch, 100/3 roll; see the file). The ankles must be
  stiffer than the body as an inverted pendulum (m·g·h ≈ 210 N·m/rad,
  shared by two ankles): with ankle pitch kp 80, or hip/knee kp 150, the
  model falls within seconds.

Assumed, until known:

- Ankle A drives ankle pitch and ankle B ankle roll, one-to-one (open
  question 1: the linkage geometry is not published).
- A motor's position is the MuJoCo joint coordinate (zero offset 0, same
  sign; elbows read their `ref` of ±0.785 rad in the model pose). The real
  motors' zero and direction are not known.
- Reply latency 0.5 ms (`--latency-us`), optionally plus seeded uniform
  jitter (`--jitter-us`, `--seed`; Menlo's own emulator uses 0.4-2 ms).
  A reply leaves at max(t1, t_cmd + latency), and replies on one bus are
  spaced by their frame time at 1 Mbit/s. The reported state is the
  joint state at the end of the period the command arrived in.
- The battery bus (`can_bms`) carries nothing. Only MIT commands,
  parameter queries (codes 1-4, 22-28) and the 0x7FF ID query / set zero
  are answered; other ENCOS modes are counted and ignored.
- The IMU's axes are those of the MuJoCo site `imu_in_pelvis` (the pelvis
  frame); the real chip's mounting rotation is not known. No noise, bias
  or thermal model; temperature is a constant 25 °C. On the gantry the
  stiff weld rings: x reads ±0.2 m/s² from sample to sample.

The motors (CAN IDs from Menlo's RPU image; models from the actuator
table in AS1-PLAN.md):

| Bus | CAN ID | Motor | MuJoCo joint | ENCOS model |
|---|---|---|---|---|
| `can_left_leg` | 0x01 | left hip pitch | `left_hip_pitch_joint` | EC-A6416-P2-25 |
| `can_left_leg` | 0x02 | left hip roll | `left_hip_roll_joint` | EC-A5013-H17-100 |
| `can_left_leg` | 0x03 | left hip yaw | `left_hip_yaw_joint` | EC-A3814-H14-107 |
| `can_left_leg` | 0x04 | left knee | `left_knee_joint` | EC-A4315-P2-36 |
| `can_left_leg` | 0x05 | left ankle A | `left_ankle_pitch_joint` | EC-A4310-P2-36 |
| `can_left_leg` | 0x06 | left ankle B | `left_ankle_roll_joint` | EC-A4310-P2-36 |
| `can_right_leg` | 0x07 | right hip pitch | `right_hip_pitch_joint` | EC-A6416-P2-25 |
| `can_right_leg` | 0x08 | right hip roll | `right_hip_roll_joint` | EC-A5013-H17-100 |
| `can_right_leg` | 0x09 | right hip yaw | `right_hip_yaw_joint` | EC-A3814-H14-107 |
| `can_right_leg` | 0x0A | right knee | `right_knee_joint` | EC-A4315-P2-36 |
| `can_right_leg` | 0x0B | right ankle A | `right_ankle_pitch_joint` | EC-A4310-P2-36 |
| `can_right_leg` | 0x0C | right ankle B | `right_ankle_roll_joint` | EC-A4310-P2-36 |
| `can_left_arm` | 0x0D | left shoulder pitch | `left_shoulder_pitch_joint` | EC-A5013-H17-100 |
| `can_left_arm` | 0x0E | left shoulder roll | `left_shoulder_roll_joint` | EC-A4315-P2-36 |
| `can_left_arm` | 0x0F | left shoulder yaw | `left_shoulder_yaw_joint` | EC-A3814-H14-107 |
| `can_left_arm` | 0x10 | left elbow | `left_elbow_joint` | EC-A4310-P2-36 |
| `can_left_arm` | 0x11 | left wrist yaw | `left_wrist_yaw_joint` | EC-A4310-P2-36 |
| `can_right_arm` | 0x12 | right shoulder pitch | `right_shoulder_pitch_joint` | EC-A5013-H17-100 |
| `can_right_arm` | 0x13 | right shoulder roll | `right_shoulder_roll_joint` | EC-A4315-P2-36 |
| `can_right_arm` | 0x14 | right shoulder yaw | `right_shoulder_yaw_joint` | EC-A3814-H14-107 |
| `can_right_arm` | 0x15 | right elbow | `right_elbow_joint` | EC-A4310-P2-36 |
| `can_right_arm` | 0x16 | right wrist yaw | `right_wrist_yaw_joint` | EC-A4310-P2-36 |
| `can_waist_neck` | 0x17 | waist yaw | `waist_yaw_joint` | EC-A6416-P2-25 |
| `can_waist_neck` | 0x18 | neck yaw | `neck_yaw_joint` | EC-A4310-P2-36 |
| `can_waist_neck` | 0x19 | neck pitch | `neck_pitch_joint` | EC-A4310-P2-36 |

## Stand-still, closed loop (phase 7)

```sh
SBC_EMU=../sbc-emu scripts/run-standstill.sh
```

The whole loop:

1. The emulated motion control board (sbc-emu `--board asimov-mcb`) boots Debian's kernel.
2. It brings up the five motor buses by SPI device, then runs our controller (`controller/standstill.rs`).
3. The controller sends each of the 25 motors its ENCOS MIT command at 200 Hz over SocketCAN, through the real `mcp251xfd` driver and the emulated MCP2518FDs.
4. The bridge plays the motors against the MuJoCo model, in lock-step with the board (`--cosim`; sbc-emu's `docs/cosim.md`).
5. The robot hangs on the gantry until every leg motor is commanded, then stands on its own.

The script fails unless:

- every motor answered every command, without an error;
- the robot stood at least 10 s after the release;
- the pelvis height stayed within 2 cm.

Output goes to `out/standstill/`:

- `console.log`: the board's console;
- `session.ndjson`: the lock-step session, which `--can-replay` can rerun;
- the bridge's `trace.csv` and `summary.json`.

About the controller:

- It is a plain program: it holds the pose and leaves the PD control to the motors (the MIT command carries position and gains).
- Its command file comes from the bridge's codec (`controller/frames.py`: pose and gains from `bridge/standing.py`), so the ENCOS format lives in one place.
- It is `#![no_std]` Rust with raw Linux system calls. It builds as a static aarch64 binary with the Rust target and linker that rustup already has (`controller/build.sh`), with no C cross-compiler or musl target.
- `run-standstill.sh` appends it, with its command file, to the CM5 fixture's initramfs.

Result (2026-12-06):

- The board ran 14.3 s of virtual time: boot, buses up at 2.2 s, then 12 s of control. That was 14,264 lock-step exchanges.
- 60,000 commands got 60,000 replies, with 0 errors.
- The gantry released at 2.76 s. After that the robot stood for 11.5 s, pelvis height 0.610-0.616 m.
- `scripts/check-standstill-repeat.sh` runs it twice. The lock-step sessions and the physics traces are byte-identical: every CAN frame at the same nanosecond.
  - That needs reproducible inputs. `controller/mkcpio.py` writes the controller's archive with fixed inodes and times, and the board's console gets no keyboard.
- To see it, `scripts/view-standstill.py` replays the trace on the model.
  - Interactive viewer: `uv run --project bridge mjpython scripts/view-standstill.py` (macOS needs `mjpython`).
  - Video: `uv run --project bridge python scripts/view-standstill.py --video out/standstill/standstill.mp4`.
- A run takes about 95 s of wall time on an M-series Mac, about 6.6 times slower than real time, with 1 ms lock-step exchanges.

Not yet:

- With the IMU (phase 5), the controller reads the LSM6DSV through `/dev/i2c-7` every cycle. It moves the ankle targets against the body's rotation, by 0.05 rad per rad/s of gyro. 0.1 rad per rad/s limit-cycles at about 0.6 rad/s.
  - Measured in the bridge's physics, with a 100 ms push on the pelvis, this raises the largest push survived:

    | Direction | No IMU | With IMU |
    |---|---|---|
    | Forward | 121 N | 150 N |
    | Backward | 65 N | 84 N |
    | Sideways | 140 N | 140 N |

  - On the emulated board, a 140 N forward push at 6 s:
    - with the IMU, the pelvis dipped to 0.602 m and the robot recovered;
    - without it (`IMU=noimu`), the robot fell.

    Run it with `PUSH="--push-at 6 --push-force 140 --push-ms 100 --push-dir x" OUT=out/push sh scripts/run-standstill.sh`.
  - Tilt feedback, from the accelerometer's angle, made pushes worse in every form tried, so it is left out. This is damping, not a balance controller.
- Menlo's own firmware is not run.
- The ankle A/B mapping is assumed (AS1-PLAN open question 1).

## Stand-still under the lock-step kernel

```sh
SBC_EMU=../sbc-emu-lockstep scripts/run-standstill-lockstep.sh          # REPEAT=1: twice, sessions compared
```

The same stand-still, with the clock owned by agent-sim-protocol's lock-step kernel (`tools/cosim/kernel.py`, COSIM_PLAN.md "A2 contract") instead of by the bridge:

- The board is a v1 node: `sbc-emu run --board asimov-mcb ... --lockstep tcp:...` (sbc-emu branch `claude/lockstep`, its `docs/lockstep.md`). It declares its six CAN buses as ports, its console, and an `imu` signal in.
- The bridge is a v1 world node: `python -m bridge.v1node --lockstep tcp:... --out DIR [the bridge's options]` (`bridge/v1node.py`). It declares the same six ports, and the signals out `imu` `[gx, gy, gz, ax, ay, az, temp]` and `pose` `[x, y, z, qw, qx, qy, qz]`; `wake` is always t + 1 ms. It reuses `bridge.cosim.Bridge` (ENCOS, motor map, gantry, pushes, trace, summary) and imports the kernel's `node.py` from the agent-sim-protocol checkout (`--cosim-tools`, `$AGENT_SIM_COSIM`, or `~/work/agent-sim-protocol/tools/cosim`).
- `scripts/asimov-standstill.yaml` is the topology: the six buses wired board to world, `world.imu` into `mcb.imu`.
- Replies are stamped at command time + 0.5 ms and sent in the step that holds that time. Every wire carries one slice of delay (an output of slice k is delivered in slice k+1), so a reply reaches the board 1-2 ms after its command instead of 0.5-1 ms.
- The world ends its own run 100 ms after the last motor command (`--end-after-silence-ms 100`), as the bridge's run ended when sbc-emu's `--cosim` sent its stop: otherwise the motors time out after the controller exits and the robot falls while the kernel runs to `until_ms`.

Output in `out/standstill-lockstep/` (or `OUT=`): `run/` (the kernel's run directory: `events.ndjson` with the console as `log` events and every CAN frame, `session.ndjson`, `result.json`; `conformance/check.py run-dir` passes), `console.log`, the bridge's `summary.json`, `trace.csv`, `can.ndjson`, and `mcb-session.ndjson` (the board's own recording; `sbc-emu ... --lockstep-replay` plays it back without the kernel or the world).

Result (2026-12-06):

- 60,000 commands, 60,000 replies, 0 missing, 0 errors; 2,400 IMU reads, 0 errors. The gantry released at 2.83 s; the robot then stood 11.59 s, pelvis height 0.610-0.616 m. Kernel verdict pass, 0 late stamps.
- 28,654 kernel rounds to 20 s (the board's guest powers off at 14.4 s; after that only the world is stepped, and does nothing). Exchanges: board 16,720, world 20,493 (the board's `wake` splits some rounds below 1 ms). 84 s of wall time, mean 2.9 ms per round.
- `REPEAT=1`: the second run's `session.ndjson` (35 MB) is byte-identical to the first's (`--compare`), and so are the bridge's summary and `trace_sha256`.
- The board alone replays both its own recording and the kernel's session (`run/session.ndjson#mcb`) with "replay identical".
- `conformance/check.py run-dir` passes on both runs (warnings only: `frame`, `signal` and `script` are not yet core event types). A CAN `frame` event carries its arbitration ID as `can_id`; on the protocol stream `id` is a request's id.
- `out/lockstep-vector/` keeps such a run (`run/`, `run2/`, the bridge's outputs) for agent-sim-protocol's `conformance/vectors/asimov/`.

## Both boards in one run (phase 8e)

```sh
SBC_EMU=../sbc-emu-rk3588-spi-gpio scripts/run-both-lockstep.sh     # REPEAT=1: twice, events.ndjson compared; VECTOR=1: 4 s, --no-session
```

The robot's two computers on one virtual clock and one Ethernet link, with the MuJoCo world as the third node, under agent-sim-protocol's lock-step kernel (`scripts/asimov-both.yaml`). The kernel, not the bridge, is the clock master (the plan's first idea); it also carries the Ethernet frames.

- The head: `sbc-emu run --board asimov-head --net lockstep ... --lockstep tcp:...` (the emulated Pi 5, fixture `cache/pi5` of the sbc-emu checkout, built by its `scripts/pi5-fixture.sh` if missing). The motion control board: `--board asimov-mcb --net lockstep`, as in the stand-still above. `--net lockstep` (sbc-emu branch `claude/lockstep-eth`, `docs/lockstep.md` "Ethernet") makes each board's NIC the port `eth0` (kind `eth`): whole L2 frames without FCS, stamped when the MAC sent them, delivered to the MAC at their arrival time.
- The wire: `[mcb.eth0, head.eth0, {rate_bps: 1e9, overhead_bytes: 20, delay_us: 0}]`, 1 GbE point to point; the CAN wires and the IMU as in `asimov-standstill.yaml`.
- The private /24 as on the robot: the CM5 is 10.0.0.2, the head 10.0.0.1, static (`ip addr add`; nothing on the link answers DHCP).
- `scripts/both-mcb.txt`: the CM5 brings eth0 up and starts a TCP listener in the background (BusyBox `nc -l -p 5000`, it answers `CM5_ACK`) before the CAN buses and the stand-still controller, as `standstill.txt`; it prints what the listener got only after `STANDSTILL_DONE`, so nothing is written to the console while the controller runs.
- `scripts/both-head.txt`: the head brings eth0 up, pings the CM5 (5 pings, 0.2 s apart), sends `HEAD_HELLO` over TCP to the listener and prints the answer; three seconds later, with the robot standing, it pings again, then powers off.
- The runner checks the CM5's stand-still criteria (as `run-standstill-lockstep.sh`), every ping answered, `CM5_ACK` at the head and `HEAD_HELLO` at the CM5 (in a `VECTOR=1` run, which ends before the CM5 prints it: the frame carrying it on the wire), and the kernel's verdict.

Output in `out/both-lockstep/` (or `OUT=`): `run/` (the kernel's run directory, both consoles as `log` events, every CAN and Ethernet frame), `console.log` (the CM5), `head-console.log`, the bridge's outputs, and both boards' own recordings `mcb-session.ndjson` and `head-session.ndjson`.

Result (2026-12-06):

- Ping at 1.9-2.7 s, before the gantry lets go (the controller already commanding the motors): 5/5, round trip 1.339/2.024/2.982 ms (min/avg/max; the first includes ARP). With the robot standing (5.8-6.6 s): 5/5, 0.964/1.685/1.893 ms. A round trip is about two kernel slices: an output of one slice is delivered in the next.
- TCP: connection, `HEAD_HELLO` to the CM5 and `CM5_ACK` back, both ends closing cleanly (nc exit 0 on both), done at 2.75 s. 40 Ethernet frames on the wire in the run (23 from the CM5, 17 from the head, IPv6 neighbour discovery included).
- The stand-still undisturbed: 60,000 commands, 60,000 replies, 0 missing, 0 errors; 2,400 IMU reads, 0 errors; the gantry released at 3.21 s (0.38 s later than alone: the network line comes first in the boot script), then 11.59 s standing, pelvis height 0.610-0.616 m.
- Kernel: pass, 31,544 rounds to 20 s, 0 late stamps, 0 undeclared outputs; exchanges: CM5 17,566, head 3,391 (it powers off at 6.6 s and is then stepped only for frames from the CM5), world 20,518. 55-59 s of wall time per run on an M-series Mac, mean 1.7 ms per round.
- `REPEAT=1`: the two runs' `events.ndjson` (20 MB) and `session.ndjson` (37 MB) are byte-identical; `conformance/check.py run-dir` passes on both (warnings only). The head replays its part of the kernel's session alone (`--lockstep-replay run/session.ndjson#head`) with "replay identical".
- `VECTOR=1` (4 s, 9,867 rounds, 10 s of wall time): passes, `events.ndjson` identical in both runs; `out/both-vector/run` is the run directory.
- `bridge/v1node.py` now sends a step's replies in time order: with a third node the kernel splits rounds at the head's wake times, replies queued in several steps came due together, and the world's events went back in time (`check.py` E1). The two-node stand-still's events are unchanged byte for byte.

## A second robot in the same world: Pollen's Microduck (phase 9)

```sh
# the duck alone: its computer and the world (Asimov hangs limp in its gantry)
SBC_EMU=../sbc-emu DUCK_SIM=../duck-sim scripts/run-duck-lockstep.sh
# both robots: Asimov's two computers, the duck's and one MuJoCo world, four nodes on one clock
BOTH=1 SBC_EMU=../sbc-emu DUCK_SIM=../duck-sim OUT=out/asimov-duck scripts/run-duck-lockstep.sh
sh viz/demo/run-demo.sh out/asimov-duck            # the replay, with the duck in the room
```

[Pollen Robotics' Microduck](https://github.com/pollen-robotics/microduck), a 25 cm biped, joins
the run as a fourth node (`scripts/asimov-duck.yaml`):

- **Its computer:** [duck-sim](https://github.com/joakimeriksson/duck-sim)'s emulated RK3566
  (`sbc-emu run --board microduck`) boots Pollen's own production image (`microduck_yocto`,
  microduck-os 1.5.0, unmodified) from its eMMC. `--dynamixel lockstep` gives its servo bus to the
  kernel as the port `dynamixel`, and the face board's senses come as the signals `head_imu` and
  `tof` (sbc-emu's `docs/lockstep.md`). The duck's RTC starts at 2027-01-01 under lock-step.
- **Its body:** the world node loads Pollen's MuJoCo model into the same `MjSpec` as Asimov's
  (`python -m bridge.v1node --duck X,Y,YAW`, default `1.0,0.6,-90°`: a metre in front of the
  gantry and to Asimov's left). `bridge/duck.py` uses duck-sim's own models of the parts (`ducksim.world`,
  `ducksim.bus`, `ducksim.senses`): the 15 Dynamixel XL330 servos and the body IMU board on the
  bus, the face board's head IMU and time of flight. The duck is attached after everything of
  Asimov's, so Asimov's 25 motors stay actuators 0..24 and its trace columns are unchanged. Both
  robots step in Asimov's solver at 1 ms (duck-sim steps the duck at 5 ms with MuJoCo's default
  solver; it stands and walks in both).
- **The bus:** `[duck.dynamixel, world.duck_bus, {baud: 1000000}]`. The kernel paces the bytes at
  1 Mbit/s; the world answers each packet from the moment its last byte is in, after the line is
  free and the servo's return delay, from the state at the start of the step. sbc-emu sends a
  burst of bytes as one event, so a 20 ms control tick is a handful of events, not hundreds.
- **What it does:** its console script (`scripts/duck-console.txt`, typed into the duck's debug
  shell by `--script`) waits until `robotctl health` says robotd is healthy, then runs Pollen's own
  `robotctl endurance` with a fixed seed: the duck stands up and walks, stands and turns near
  where it started, driven by Pollen's walking policies. Asimov's motion board runs the
  stand-still for the whole run (`STAND_S`). Its controller is our own; Menlo's firmware stays
  out of this run.
- **The replay:** `viz/demo/build.py` reads the duck's trace (`duck-trace.csv`) with the world's
  and poses both robots; the duck keeps Pollen's colours. The page adds the duck's console, a
  box for its computer with its bus traffic and what it is doing, and its moments on the
  timeline (Pollen's OS starts, robotd healthy, stands up, walks). The duck's camera has no
  picture under lock-step, so the page has no view from its head.
- **Its files:** nothing of Pollen's is in this repository. The duck's model, policies and image
  come from duck-sim's `scripts/fetch-upstream.sh` and Pollen's microduck-os release
  (`DUCK_IMAGE`); the model's meshes are under CC BY-NC-SA 4.0, and a replay built with them
  (`out/`, never committed) carries them too.

Result (2026-12-26), four nodes, 90 s:

- **Kernel:** pass, 562,032 rounds, 1,488,253 events, 0 late stamps, 0 undeclared outputs;
  exchanges: CM5 213,219, head 2,324 (it powers off at 6.7 s), duck 362,031, world 195,496.
- **Asimov:** the gantry released it at 3.20 s and it stood for the rest of the run, pelvis
  0.610-0.616 m: 436,525 motor commands, all answered. Its boot and network are as in phase 8e.
- **The duck:** Pollen's OS starts at 1.06 s, robotd is healthy at 9.64 s and the duck stands up
  at 9.70 s; from 16.9 s it walks and stands in turns (six walks of 8-14 s), and ends upright
  0.36 m from where it sat, trunk at 0.12 m. On its bus: 12,387 packets, 603 KB from robotd and
  1.41 MB of answers, none late; 8,438 events from the duck (a burst of bytes as one; one event per
  byte was 602,518 for the same run).
- **Repeat:** two runs, one of them while sbc-emu's test suite loaded the machine: `events.ndjson`,
  both traces and the summary byte-identical. The duck alone (`scripts/duck-alone.yaml`, 40 s)
  repeats byte for byte too, once its RTC no longer starts at the host's time.
- **Speed:** 379-381 s of wall time per run on an M-series MacBook, 4.2× slower than real time
  (the duck alone runs at about half of real time). The duck asks for a round more often than the
  others (362,031 exchanges against the world's 195,496): its timers are the next thing to look at.
- Not there: the duck's camera picture (its link to duck-sim's render runs on the wall clock), so
  `mediad` streams an empty sensor; the duck and Asimov do not meet (the duck walks within its
  0.6 m goal radius and a 1.2 m fence, a metre from the gantry).

### Live: drive the duck from the browser

```sh
BOTH=1 LIVE=127.0.0.1:8785 SBC_EMU=../sbc-emu DUCK_SIM=../duck-sim scripts/run-duck-lockstep.sh
# then open http://127.0.0.1:8785/ (Ctrl-C stops the run; an hour of virtual time by default)
```

The same four nodes, with the systems view served while the run goes and the duck driven from
it as a gamepad would drive it:

- **The page:** `python -m bridge.v1node --live HOST:PORT` serves `viz/demo/index.html` from the
  world node (`viz/demo/live.py`). In live mode the page grows its data as the run goes instead of
  loading a recorded run: the robots' pose is forward kinematics of the world's state on the render
  model, every 10 ms of virtual time; the consoles, the wires' traffic, the signals, the motor
  commands and the key moments come from the kernel's `events.ndjson` as it is written, counted as
  `build.py` counts a recorded one. The timeline grows from the left; there is nothing to scrub.
- **The gamepad:** the duck's console gets a second wire, `[duck.console, world.duck_console,
  {baud: 1500000}]`. Its console script (`scripts/duck-live.txt`) waits for robotd, switches on
  Pollen's UDP pad daemon (`netpadd`, its key in the user layer of `robotd.toml`, as
  `robotctl configure` writes it), then types `scripts/duck-pad.sh` into `/run` and runs it on the
  console. That bash loop reads the lines the world sends (`P` sticks, `T` buttons, `Q` quack,
  `C` a shell command) and sends Pollen's 28-byte pad packets to netpadd on 127.0.0.1:4210, 20 a
  second. Pollen's own pad mapping (`pad-map`) does the rest: Start stands the duck up, Start
  again hands it to the policy, D-pad right picks head + drive, the left stick walks and turns,
  the right one looks, A sits and stands, Y, LB and RB play the excited, yes and no emotions.
  Everything after the console is Pollen's software, unchanged.
- **The keys:** W A S D or the arrows walk and turn; I J K L look; Space stands the duck up
  (Start, Start 2.5 s later, D-pad right 0.7 s after that, on the duck's clock), then sits and
  stands it; E, Y, N and Q are excited, yes, no and quack; P and O push the duck (2.5 N) or Asimov
  (80 N) from a random side for 100 or 80 ms; G and F follow the duck or Asimov. The box under the
  duck's console runs a shell command on the duck (in the background; its output comes out on the
  console).
- **Both robots' eyes:** the camera panel shows Asimov's head camera or the duck's (C, or the two
  buttons on it); the duck's is Pollen's `head_camera` in its face, turned and opened as duck-sim
  does it.
- **The duck's own camera and console:** in a live run the duck's board also gets its Wi-Fi and a
  camera that sees the world (sbc-emu `--lockstep-live`, which allows `--wifi-fwd` and
  `--camera-feed` under lock-step and tells the kernel the board's run does not repeat). The world
  renders the render model, room and Asimov included, from the duck's camera, 30 pictures a second
  of virtual time (`DuckEyes`, `--live-duck-camera`), and the emulated GC2093 sees them; the console
  script joins sbc-emu's access point (`scripts/duck-wifi.txt`). The page's link *duck's console*
  is Pollen's own console (duck-sim's `ducksim.duck_console`, through the duck's authenticated
  gateway on its Wi-Fi, `--live-duck-identity`): its connect button brings up the camera over
  WebRTC (Pollen's mediad, ISP and H.264 encoder on the emulated RK3566), telemetry, posture,
  skills and sounds. MuJoCo's near plane is a fraction of the model's size, which the room makes
  18 cm; the duck's renderer uses 3 cm (nearer, it sees the inside of its own head).
- **Not repeatable:** the page's inputs reach the world at whatever virtual time it has when they
  arrive, so a live run is declared non-deterministic. Its `events.ndjson` still holds every input
  at the time it went in.

Result (2026-12-26): the duck alone, live, 150 s of virtual time in 420 s: robotd healthy and the
pad loop up at 10.2 s (`netpadd: pad client connected — driving`); Space stood the duck up
(`Start — robot.init`, `policy outcome=enabled`, `mode=HeadDrive`); the left stick at 70 % walked it
1.9 m in 13 s, upright; the excited emotion played; a push and shell commands from the page
worked. With Asimov's two computers too, the live run computes at about 0.2× real time. With the
duck's Wi-Fi and camera (four nodes, 2026-12-26): the duck joined the access point at about 11 s,
Pollen's console connected through its gateway and streamed the duck's view of the room, the
bookshelf, the floor lamp and Asimov's feet as Asimov walked past.

### Two runs, one world (`bridge.peer`)

The duck and Asimov meet only in the physics, so they need not share a kernel. Split, each robot is a
lock-step run of its own: Asimov's two boards and a world (`v1node --duck-ghost --peer-listen
HOST:PORT`), and the duck's board and a world (`v1node --asimov-ghost --peer HOST:PORT`). Both
worlds build the same model; each simulates its own robot and sets the other's joints from the
other world's latest state before and after every physics step (a `Ghost`). A ghost does not give
way: a contact pushes this world's robot, and the other world sees the same contact from its side.
The two worlds keep within `--peer-window-ms` (10) of virtual time of each other, so the page has
one time; the duck's board no longer waits in Asimov's 100 µs rounds. The live page shows both
runs' events (`--live-also` the other run's directory) and forwards pushes and the duck's pad to
the right world. Linked runs do not repeat.

Result (2026-12-27): 0.13–0.14× real time for both robots, against 0.106× on one clock, the same
stretch of Menlo's tour; Asimov's run sets the pace. Four tests (`bridge/tests/test_peer.py`).

## Demo: the systems view

```sh
SBC_EMU=../sbc-emu-rk3588-spi-gpio OUT=out/demo-both sh scripts/run-both-lockstep.sh   # a run (about a minute)
sh viz/demo/run-demo.sh out/demo-both                  # build, render, serve: http://127.0.0.1:8770/
VIDEO=0 sh viz/demo/run-demo.sh out/demo-both          # without the fallback videos
FILM=out/demo-both/film.mp4 sh viz/demo/run-demo.sh out/demo-both   # the page as a film
```

One page that replays a recorded lock-step run at real time, with play, pause, speed and
scrubbing. A run is computed several times slower than real time (the two-board run above takes
about 3×, the vendor software at a 100 µs slice about 14×), so the page replays it and does not
run it live. Everything on the page comes from the run's records:

- **World:** the robot in 3D (three.js, orbitable), posed from the world's `trace.csv` at 100 Hz.
  `viz/demo/build.py` runs forward kinematics on the model for every row and writes each visual
  mesh's world pose (`poses.bin`) and the model's meshes, simplified to 0.8 mm (`robot.bin`).
  The gantry's strap shows while the pelvis is pinned.
- **Room:** the robot stands in a furnished open-plan room, 10 × 7.8 m (`viz/demo/scene.py`):
  - the layout:
    - garden doors ahead of it;
    - a living area with a sofa, a coffee table, an armchair, a floor lamp and a bookshelf;
    - a dining table with six chairs, and a kitchen;
    - a workbench, a door and a sideboard behind the gantry.
  - The furniture stands clear of the recorded runs' paths: the walk-around goes from the gantry
    to the dining table, past the coffee table.
  - Light:
    - the sun comes in only through the windows, so the walls and the ceiling cast shadows;
    - the lamps add warm light;
    - the floor is darkened under the furniture and along the walls.
  - Walls and the ceiling disappear while the camera is outside them, so an orbit from outside
    looks in.
  - The CPU renderer gives the sun a shadow map: the furniture once, the robot every frame.
  - `python viz/demo/scene.py DEST` puts the current room into an existing build, without
    redoing the forward kinematics.
- **Paint:** `viz/demo/livery.py` colours the robot like the orange Asimov 1 in Asimov's public
  renders (`livery.bin`, one colour per triangle). It cuts each paint line into the mesh first, so
  the colour edges follow their curves. Both renderers shade the robot smoothly: each corner of a
  triangle takes the mean normal of the faces around it, except across a sharp edge.
- **Head camera:** the same scene drawn from a camera on the head. Menlo's model has no camera.
  The README says only "2MP monocular camera", so the placement is assumed (`viz/demo/scene.py`):
  - on `neck_pitch_link`, so it turns with the neck;
  - at the front of the head mesh, 5 cm above the pitch axis;
  - looking straight ahead, level at neck pitch 0;
  - 55° vertical field of view.

  The room, its furniture and the gantry frame are only in the render scene. The physics of a
  run never sees them: the robot walks on MuJoCo's flat floor.
- **Consoles:** both boards' serial consoles, rebuilt from the kernel's `serial` events. Each line
  appears at its virtual time. A prompt that waits for its command shows the prompt first.
- **System:**
  - the kernel's wires as a diagram: head ⇄ eth0 ⇄ CM5 ⇄ six CAN buses ⇄ motors ⇄ MuJoCo, and the
    IMU signal;
  - frames per second per wire and direction, counted from `events.ndjson` in 100 ms bins;
  - the robot's mode: the firmware's own, if a pattern names it, else the motor commands' gains
    (none, zero torque, damping with kp 0, or position hold with kp > 0);
  - the gantry and the pelvis height.
- **Timeline:**
  - key moments from console patterns: Linux boots, link up, the shell prompt, the scripts'
    markers, power-off;
  - the first Ethernet frame, the first motor command with gain, and the gantry release;
  - the motor command state, and the pelvis height plot.

  Click or drag the timeline to scrub; ← and → jump between moments.
- **Clock:** the virtual time, and the cost of the run: its wall time against its virtual time,
  from the kernel's `result.json`.

Notes:

- `--moments FILE.json` adds patterns, for example a firmware's own mode lines
  (`{"regex": "...", "label": "...", "mode": "{1}"}`; see `build.py`).
- three.js comes from cdn.jsdelivr.net. `THREE=path/to/three` copies a local package next to the
  page (`build/`, and the orbit controls and room environment from `examples/jsm/`).
- Without three.js the page shows `third.mp4` and `headcam.mp4`. `viz/demo/render.py` draws them
  with a small CPU rasterizer (`softrender.py`), because MuJoCo's offscreen renderer needs a
  CoreGraphics connection, which sandboxes and SSH sessions lack.
- `viz/demo/serve.py` serves the page on 127.0.0.1 only, with the range requests that video
  seeking needs.
- `film.py` films the page frame by frame in headless Chromium (Playwright), after a title card.

## License

asimov-twin's own code and documents are under the BSD 3-Clause License ([LICENSE](LICENSE)).

Nothing of Menlo's is in this repository:
- **Hardware files and MuJoCo model:** `scripts/fetch-asimov-1.sh` fetches them from
  [menloresearch/asimov-1](https://github.com/menloresearch/asimov-1) into `external/`. There they
  stay under their own licenses: CERN-OHL-S-2.0 for the hardware, GPL-2.0 for the software.
- **The ENCOS motor documents** stay in `external/encos/` too.
- **Menlo's OS images and firmware** are available only on request and are never part of this
  repository or its history. Facts learned from them are stated in our own words.
