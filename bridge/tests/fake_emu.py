"""A stand-in for sbc-emu's lock-step client, over a real TCP socket.

It plays the emulated CM5: hello, a boot period without CAN traffic, then a
200 Hz controller that sends one ENCOS MIT command per motor per tick and
decodes the replies.
"""

from __future__ import annotations

import hashlib
import json
import socket
import threading
from dataclasses import dataclass, field

from bridge import encos, standing
from bridge.cosim import PERIOD_NS, Bridge, Options, listen, serve_connection
from bridge.robot import BUS_BMS, MOTOR_BUSES, MOTORS

HELLO = {
    "v": 1,
    "op": "hello",
    "node": "asimov-mcb",
    "time_unit": "ns",
    "period_ns": PERIOD_NS,
    "t": 0,
    "buses": ["can_waist_neck", "can_left_leg", "can_bms", "can_right_leg", "can_left_arm", "can_right_arm"],
}


class Client:
    def __init__(self, port: int):
        # a bridge that dies in its thread never answers: fail after a minute, not hang the run
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=60)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.rfile = self.sock.makefile("rb")
        self.received = hashlib.sha256()  # every byte the bridge sent

    def send(self, obj: dict) -> None:
        self.sock.sendall((json.dumps(obj, separators=(",", ":")) + "\n").encode())

    def recv_line(self) -> bytes:
        line = self.rfile.readline()
        self.received.update(line)
        return line

    def call(self, obj: dict) -> dict:
        self.send(obj)
        return json.loads(self.recv_line())

    def close(self) -> None:
        self.rfile.close()
        self.sock.close()


class Server:
    """The bridge on an ephemeral port, serving one session in a thread."""

    def __init__(self, opts: Options | None = None):
        self.bridge = Bridge(opts or Options())
        self.srv = listen("127.0.0.1", 0)
        self.port = self.srv.getsockname()[1]
        self.error: BaseException | None = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        try:
            conn, _ = self.srv.accept()
            with conn:
                serve_connection(conn, self.bridge)
        except BaseException as e:  # surfaced by join()
            self.error = e
        finally:
            self.srv.close()

    def join(self) -> Bridge:
        self.thread.join(timeout=60)
        assert not self.thread.is_alive(), "bridge session did not end"
        if self.error:
            raise self.error
        return self.bridge


@dataclass
class RunResult:
    bridge: Bridge | None
    received_sha256: str
    replies: list[tuple[int, int, dict]] = field(default_factory=list)  # (t1 of the step, motor index, frame)
    commands: int = 0
    last_feedback: dict[str, encos.Feedback] = field(default_factory=dict)
    imu: list[dict] = field(default_factory=list)  # every done's "imu", when asked for


def run_standing(
    opts: Options | None = None,
    boot_s: float = 1.0,
    control_s: float = 2.5,
    control_every_ms: int = 5,
    port: int | None = None,
    imu: bool = False,
) -> RunResult:
    """Boot quietly, then hold the standing pose at 200 Hz on all 25 motors.
    With `port`, talk to a bridge already listening there instead of starting one.
    With `imu`, the hello asks for IMU samples (as sbc-emu's LSM6DSV does)."""
    server = Server(opts) if port is None else None
    c = Client(server.port if server else port)
    hello = c.call({**HELLO, "imu": "i2c7"} if imu else HELLO)
    period = hello["period_ns"]
    cmds = {m.joint: standing.command(m.joint) for m in MOTORS}
    ranges = {m.joint: encos.MODELS[m.model] for m in MOTORS}
    index = {(m.bus, m.can_id): i for i, m in enumerate(MOTORS)}
    res = RunResult(server.bridge if server else None, "")
    t = 0
    boot_steps = int(boot_s * 1e9) // period
    total = boot_steps + int(control_s * 1e9) // period
    for k in range(total):
        t0, t1 = t, t + period
        out = []
        if k >= boot_steps and (k - boot_steps) % control_every_ms == 0:
            # Per bus, frames 130 µs apart from t0 + 10 µs (all within (t0, t1]).
            slot = {b: 0 for b in MOTOR_BUSES}
            for m in MOTORS:
                ft = t0 + 10_000 + slot[m.bus] * 130_000
                slot[m.bus] += 1
                data = encos.encode_mit(cmds[m.joint], ranges[m.joint])
                out.append({"bus": m.bus, "t": ft, "id": m.can_id, "ext": False, "rtr": False, "fd": False, "brs": False, "data": data.hex()})
                res.commands += 1
        done = c.call({"op": "step", "t": t1, "out": out})
        assert done["op"] == "done" and done["t"] == t1, done
        assert ("imu" in done) == imu
        if imu:
            res.imu.append(done["imu"])
        for f in done["in"]:
            res.replies.append((t1, index[(f["bus"], f["id"])], f))
            m = MOTORS[index[(f["bus"], f["id"])]]
            res.last_feedback[m.joint] = encos.decode_type1(bytes.fromhex(f["data"]), ranges[m.joint])
        t = t1
    c.send({"op": "stop", "t": t})
    assert c.rfile.readline() == b""  # the bridge closes the session
    c.close()
    if server:
        server.join()
    res.received_sha256 = c.received.hexdigest()
    return res


__all__ = ["BUS_BMS", "Client", "HELLO", "RunResult", "Server", "run_standing"]
