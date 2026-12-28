"""`python -m bridge` end to end: listen, one session, outputs written."""

import json
import socket
import threading

from bridge.__main__ import main
from bridge.robot import MOTORS

from .fake_emu import run_standing
from .model import needs_model


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@needs_model
def test_cli_session_writes_outputs(tmp_path, capsys):
    port = free_port()
    rc = []
    args = ["--listen", f"127.0.0.1:{port}", "--out", str(tmp_path), "--trace-every", "5", "--release-at", "0.2"]
    th = threading.Thread(target=lambda: rc.append(main(args)))
    th.start()
    for _ in range(500):  # until the listener is up
        try:
            r = run_standing(boot_s=0.1, control_s=0.4, port=port)
            break
        except ConnectionRefusedError:
            threading.Event().wait(0.01)
    th.join(timeout=30)
    assert rc == [0]
    summary = json.loads((tmp_path / "summary.json").read_text())
    assert summary["released_ns"] == 200_000_000 and summary["frames_to_emu"] == len(r.replies)
    trace = (tmp_path / "trace.csv").read_text().splitlines()
    assert len(trace) == 1 + 500 // 5 and trace[0].startswith("t_ns,pinned,base_x")
    assert len(trace[0].split(",")) == 9 + 3 * len(MOTORS) + 7
    assert trace[0].endswith(",push_n,imu_gx,imu_gy,imu_gz,imu_ax,imu_ay,imu_az")
    can = (tmp_path / "can.ndjson").read_text().splitlines()
    assert len(can) == 2 * len(r.replies)


def test_print_map(capsys):
    assert main(["--print-map"]) == 0
    out = capsys.readouterr().out
    assert "| `can_left_leg` | 0x01 | left hip pitch | `left_hip_pitch_joint` | EC-A6416-P2-25 |" in out
    assert out.count("\n") == 2 + 25


def test_push_flags():
    from bridge.__main__ import options, parse_args
    from bridge.sim import Push

    o = options(parse_args(["--push-at", "1", "2.5", "--push-at", "3", "--push-force", "80", "--push-ms", "40", "--push-dir", "-y"]))
    assert o.pushes == tuple(Push(t, 80.0, 40_000_000, "-y") for t in (1_000_000_000, 2_500_000_000, 3_000_000_000))
    o = options(parse_args(["--push-at", "0.5"]))
    assert o.pushes == (Push(500_000_000, 100.0, 60_000_000, "x"),)
    assert options(parse_args([])).pushes == ()
