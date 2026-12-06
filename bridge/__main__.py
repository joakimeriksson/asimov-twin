"""python -m bridge: listen for sbc-emu's lock-step link and play the 25 motors.

    uv run --project bridge python -m bridge [--listen 127.0.0.1:7600] [--out out/bridge]
        [--push-at SECONDS ... --push-force NEWTONS --push-ms MS --push-dir x|y|-x|-y]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .cosim import DEFAULT_LATENCY_NS, DEFAULT_RELEASE_DELAY_NS, Bridge, Options, listen, serve_connection
from .robot import mapping_table
from .sim import PUSH_DIRS, Push


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog="python -m bridge", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--listen", default="127.0.0.1:7600", help="HOST:PORT to listen on (default %(default)s)")
    p.add_argument("--out", type=Path, default=Path("out/bridge"), help="output directory (trace.csv, can.ndjson, summary.json)")
    p.add_argument("--latency-us", type=float, default=DEFAULT_LATENCY_NS / 1000, help="reply latency (default %(default)s µs)")
    p.add_argument("--jitter-us", type=float, default=0.0, help="extra seeded uniform reply delay 0..J µs (Menlo's emulator: latency 400, jitter 1600)")
    p.add_argument("--seed", type=int, default=0, help="jitter seed")
    p.add_argument("--gantry", action="store_true", help="never release the base")
    p.add_argument("--release-at", type=float, metavar="SECONDS", help="release the base at this virtual time")
    p.add_argument("--release-delay-ms", type=float, default=DEFAULT_RELEASE_DELAY_NS / 1e6, help="release this long after every leg motor got an enabled command (default %(default)s)")
    p.add_argument("--no-heartbeat", action="store_true", help="motors keep their last command forever (ENCOS: 500 ms timeout)")
    p.add_argument("--trace-every", type=int, default=10, help="trace row every N ms of virtual time (default %(default)s)")
    p.add_argument("--push-at", type=float, action="extend", nargs="+", default=[], metavar="SECONDS", help="push the pelvis at this virtual time (several values or repeated flags: several pushes)")
    p.add_argument("--push-force", type=float, default=100.0, metavar="NEWTONS", help="push force (default %(default)s N)")
    p.add_argument("--push-ms", type=float, default=60.0, metavar="MS", help="push duration (default %(default)s ms)")
    p.add_argument("--push-dir", choices=list(PUSH_DIRS), default="x", help="push direction, world axes (default %(default)s)")
    p.add_argument("--keep-listening", action="store_true", help="after a session ends, wait for the next connection")
    p.add_argument("--period-us", type=float, default=1000.0,
                   help="lock-step exchange period (default 1000 µs). Shorter lets a reply reach the board within "
                        "a command's poll slot; physics still steps every 1 ms")
    p.add_argument("--motor-offsets", type=Path, default=None,
                   help="JSON {\"<CAN id>\": rad}: joint = motor reading + offset (each motor reports its joint angle minus this) "
                        "(a robot's calibration: motor zero != joint zero)")
    p.add_argument("--linkage", type=Path, default=None,
                   help="JSON [[\"<CAN id A>\", \"<CAN id B>\", k1, k2], ...]: motors A and B drive joints A and B "
                        "together (a parallel ankle): joint A = (A - B) / k1, joint B = (A + B) / k2")
    p.add_argument("--bms", action="store_true", help="answer the battery bus (can_bms) as a JBD-protocol BMS")
    p.add_argument("--viewer", action="store_true", help="show the robot live in MuJoCo's viewer (macOS: run under mjpython)")
    p.add_argument("--print-map", action="store_true", help="print the bus/CAN ID/joint table and exit")
    args, rest = [], list(sys.argv[1:] if argv is None else argv)
    while rest:  # `--push-dir -x`: argparse would take -x for an option
        a = rest.pop(0)
        args.append(f"{a}={rest.pop(0)}" if a == "--push-dir" and rest and rest[0] in PUSH_DIRS else a)
    return p.parse_args(args)


def options(a: argparse.Namespace) -> Options:
    return Options(
        latency_ns=int(round(a.latency_us * 1000)),
        jitter_ns=int(round(a.jitter_us * 1000)),
        seed=a.seed,
        gantry=a.gantry,
        release_at_ns=None if a.release_at is None else int(round(a.release_at * 1e9)),
        release_delay_ns=int(round(a.release_delay_ms * 1e6)),
        heartbeat_ns=0 if a.no_heartbeat else Options.heartbeat_ns,
        trace_every=a.trace_every,
        period_ns=int(round(a.period_us * 1000)),
        bms=a.bms,
        linkages=tuple((int(x[0], 0), int(x[1], 0), float(x[2]), float(x[3])) for x in json.load(open(a.linkage)))
        if a.linkage else (),
        motor_offsets=tuple(sorted((int(k, 0), float(v)) for k, v in json.load(open(a.motor_offsets)).items()))
        if a.motor_offsets else (),
        pushes=tuple(
            Push(int(round(t * 1e9)), a.push_force, int(round(a.push_ms * 1e6)), a.push_dir) for t in a.push_at
        ),
    )


def attach_viewer(sim) -> None:
    """Show the simulation live: MuJoCo's passive viewer, refreshed every 16 physics steps.
    It only reads the state, so a run with the viewer is the same run as without."""
    import mujoco.viewer

    v = mujoco.viewer.launch_passive(sim.model, sim.data, show_left_ui=False, show_right_ui=False)
    v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    v.cam.trackbodyid = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "pelvis_link")
    v.cam.distance, v.cam.azimuth, v.cam.elevation = 2.6, 135.0, -12.0

    def sync() -> None:
        if sim.steps % 16 == 0 and v.is_running():
            v.sync()

    sim.on_step = sync


def main(argv: list[str] | None = None) -> int:
    a = parse_args(argv)
    if a.print_map:
        print(mapping_table())
        return 0
    host, _, port = a.listen.rpartition(":")
    srv = listen(host or "127.0.0.1", int(port))
    print(f"bridge: listening on {host}:{port}", file=sys.stderr)
    session = 0
    try:
        while True:
            conn, peer = srv.accept()
            bridge = Bridge(options(a))
            if a.viewer:
                attach_viewer(bridge.sim)
            print(f"bridge: session {session} from {peer[0]}:{peer[1]}", file=sys.stderr)
            with conn:
                serve_connection(conn, bridge)
            out = a.out if not a.keep_listening else a.out / f"session-{session}"
            summary = bridge.write_outputs(out)
            print(json.dumps(summary, indent=2))
            session += 1
            if not a.keep_listening:
                return 0
    finally:
        srv.close()


if __name__ == "__main__":
    sys.exit(main())
