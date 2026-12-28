# asimov-twin

**Real firmware, virtual robot.** The Asimov 1 humanoid with both of its computers emulated and its body simulated, all on one virtual clock.

[![Asimov 1 walking in the simulation: watch the 41-second film on YouTube](docs/media/poster.jpg)](https://www.youtube.com/watch?v=YEwDwxJO_pY)

▶ [Watch the film on YouTube](https://www.youtube.com/watch?v=YEwDwxJO_pY) · [Project page](https://joakimeriksson.github.io/asimov-twin/) · [Full technical notes](AS1-README.md)

[Asimov 1](https://github.com/menloresearch/asimov-1) is Menlo Research's open-source humanoid. asimov-twin runs its software without the robot. There are no mocks and no stubbed drivers: the vendor's own Linux images boot on emulated boards, find their motors over emulated CAN, and balance and walk a robot that exists only in MuJoCo.

## How it works

```
  Head: Raspberry Pi 5        Motion board: Radxa CM5 (RK3588)       World: MuJoCo
  sbc-emu, emulated     ⇄     sbc-emu, emulated                ⇄     25 motors, IMU, body
           Ethernet (1 GbE)          six CAN buses, IMU over I²C

  ───────────── one virtual clock: agent-sim-protocol's lock-step kernel ─────────────
```

- **Both computers are emulated.** [sbc-emu](https://github.com/joakimeriksson/sbc-emu) runs the real Linux images instruction by instruction. It also emulates the chips around them: the Ethernet link between the boards, six MCP2518FD CAN controllers and the LSM6DSV IMU.
- **The body is simulated.** The bridge (`bridge/`) plays the robot's 25 ENCOS motors on the CAN buses against Asimov's published MuJoCo model at 1 kHz.
- **One clock for everything.** The lock-step kernel from [agent-sim-protocol](https://github.com/joakimeriksson/agent-sim-protocol) runs each node for a 100 µs slice, then delivers the frames sent in that slice at the start of the next. Nothing depends on how fast the host is, so **two runs give byte-identical results**.

## What happens in a run

1. Both boards boot Linux on emulated Arm cores.
2. The motion board brings up its CAN buses, finds all 25 motors and passes its self-test.
3. The head connects over emulated Ethernet. A Python SDK script asks the robot to stand.
4. The gantry lets go. The firmware's balance policy holds the robot up, reading the simulated IMU every step.
5. The robot walks, steered by the SDK.

The film's run is **639,783 lock-step rounds** across **3 nodes**, with **0 differences** between repeated runs. A run computes about ten times slower than real time on a laptop.

## Run it yourself

You need [uv](https://docs.astral.sh/uv/), Rust (via rustup) and a checkout of [sbc-emu](https://github.com/joakimeriksson/sbc-emu) next to this repository.

```sh
# fetch the robot's published hardware files and MuJoCo model into external/
MESHES=1 sh scripts/fetch-asimov-1.sh

# test the bridge: motor codec, wire format, 10 s standing, determinism
sh scripts/run-bridge-selftest.sh

# the motion board alone, holding the robot up with our own controller
SBC_EMU=../sbc-emu scripts/run-standstill.sh

# both boards and the world under the lock-step kernel
SBC_EMU=../sbc-emu OUT=out/demo-both sh scripts/run-both-lockstep.sh

# replay the run in the browser: http://127.0.0.1:8770/
sh viz/demo/run-demo.sh out/demo-both
```

The stand-still runs use our own small controller (`controller/standstill.rs`, `no_std` Rust) and need nothing from the vendor. Running Menlo's firmware needs their OS images, which Menlo provides on request. They are never part of this repository.

## The demo

`viz/demo/` replays a recorded run in the browser at real speed, with play, pause and scrubbing:

- the robot in 3D, painted like the real Asimov 1;
- the head camera's view;
- both boards' serial consoles, line by line at their virtual time;
- every wire's traffic, the robot's mode and the pelvis height on a timeline.

## A second robot: Pollen's Microduck

[Pollen Robotics' Microduck](https://github.com/pollen-robotics/microduck) can share the world. Its computer, an RK3566 emulated by [duck-sim](https://github.com/joakimeriksson/duck-sim) and sbc-emu, boots Pollen's own production image. Its servo bus runs to the same MuJoCo world as Asimov's, through the same lock-step kernel. Pollen's robotd stands the duck up and walks it with Pollen's policies while Asimov stands beside it: four nodes on one clock, and repeat runs are byte-identical.

```sh
BOTH=1 SBC_EMU=../sbc-emu DUCK_SIM=../duck-sim OUT=out/asimov-duck sh scripts/run-duck-lockstep.sh
sh viz/demo/run-demo.sh out/asimov-duck
```

To drive the duck yourself, run it live: `LIVE=127.0.0.1:8785` serves the same page while the run goes, and the page becomes the duck's gamepad (walk, turn, look, sit, emotions, pushes on either robot).

It needs a duck-sim checkout with Pollen's files fetched, and Pollen's microduck-os image ([AS1-README.md](AS1-README.md#a-second-robot-in-the-same-world-pollens-microduck-phase-9)).

## Repository layout

| Path | What it is |
|---|---|
| `bridge/` | The MuJoCo world node: ENCOS motor codec, motor models, gantry, IMU, pushes, traces |
| `controller/` | Our stand-still controller for the motion board |
| `scripts/` | Fetching the hardware sources, run scripts, lock-step topologies |
| `viz/demo/` | The replay page, its software renderer and the paint |
| `docs/` | The [project page](https://joakimeriksson.github.io/asimov-twin/) |
| [AS1-README.md](AS1-README.md) | Technical notes: protocol, motor map, results of every phase |
| [AS1-PLAN.md](AS1-PLAN.md) | The plan and its open questions |

## The parts, all open

| Project | Role |
|---|---|
| **asimov-twin** | This repository: the bridge, motor models, run scripts and demo |
| [sbc-emu](https://github.com/joakimeriksson/sbc-emu) | The board emulator: Raspberry Pi 5 and RK3588 machines that boot unmodified Linux |
| [agent-sim-protocol](https://github.com/joakimeriksson/agent-sim-protocol) | The lock-step protocol and kernel that keeps emulators and simulators on one clock |
| [menloresearch/asimov-1](https://github.com/menloresearch/asimov-1) | Menlo Research's open design: schematics, mechanical files, MuJoCo model |
| [duck-sim](https://github.com/joakimeriksson/duck-sim) | The Microduck's world models (servos, IMUs, time of flight) and its run setup |
| [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck) | Pollen Robotics' Microduck: its software, and with microduck_rl its MuJoCo model and policies |
| [MuJoCo](https://mujoco.org/) | The physics engine |

## License

asimov-twin's own code and documents are under the BSD 3-Clause License ([LICENSE](LICENSE)).

Nothing of Menlo's is in this repository. `scripts/fetch-asimov-1.sh` fetches the hardware files and MuJoCo model into `external/`, where they keep their own licenses: CERN-OHL-S-2.0 for the hardware and GPL-2.0 for the software.

asimov-twin is an independent project, not affiliated with or endorsed by Menlo Research. Asimov 1 is their robot; the name only says which hardware is emulated. Nor is it affiliated with Pollen Robotics: the Microduck is theirs, and its files (model meshes under CC BY-NC-SA 4.0, software under Apache-2.0) are fetched by duck-sim, never stored here.
