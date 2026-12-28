"""Pins the lock-step wire format: hello / step / done / stop, byte for byte."""

import json

from bridge import encos
from bridge.cosim import Options
from bridge.robot import MOTORS

from .fake_emu import HELLO, Client, Server
from .model import needs_model

pytestmark = needs_model

LEFT_HIP_PITCH = MOTORS[0]
A6416 = encos.MODELS[LEFT_HIP_PITCH.model]


def frame(bus, t, can_id, data, **kw):
    f = {"bus": bus, "t": t, "id": can_id, "ext": False, "rtr": False, "fd": False, "brs": False, "data": data.hex()}
    f.update(kw)
    return f


def test_wire_format():
    server = Server(Options(latency_ns=500_000))
    c = Client(server.port)

    # 1. hello: the reply is exactly this line.
    c.send(HELLO)
    assert c.recv_line() == b'{"v":1,"op":"hello","period_ns":1000000}\n'

    # 2. A step with nothing on the buses: an empty done for the same t.
    c.send({"op": "step", "t": 1_000_000, "out": []})
    assert c.recv_line() == b'{"op":"done","t":1000000,"in":[]}\n'

    # A step without "out" at all, plus unknown fields, is the same.
    c.send({"op": "step", "t": 2_000_000, "whatever": [1, 2]})
    assert c.recv_line() == b'{"op":"done","t":2000000,"in":[]}\n'

    # 3. One MIT command at t=2.9 ms: the reply goes out at t_cmd + 0.5 ms = 3.4 ms > t1.
    cmd = encos.encode_mit(encos.MitCommand(kp=10.0, kd=1.0), A6416)
    c.send({"op": "step", "t": 3_000_000, "out": [frame("can_left_leg", 2_900_000, 0x01, cmd)]})
    line = c.recv_line()
    done = json.loads(line)
    assert list(done) == ["op", "t", "in"] and done["t"] == 3_000_000
    (f,) = done["in"]
    assert list(f) == ["bus", "t", "id", "ext", "rtr", "fd", "brs", "data"]
    assert f["bus"] == "can_left_leg" and f["id"] == 1 and f["t"] == 3_400_000
    assert (f["ext"], f["rtr"], f["fd"], f["brs"]) == (False, False, False, False)
    assert f["data"] == f["data"].lower() and len(f["data"]) == 16
    fb = encos.decode_type1(bytes.fromhex(f["data"]), A6416)
    assert fb.error == 0 and fb.motor_temp == 25.0

    # An early command: the reply is never before t1.
    c.send({"op": "step", "t": 4_000_000, "out": [frame("can_left_leg", 3_100_000, 0x01, cmd)]})
    (f,) = json.loads(c.recv_line())["in"]
    assert f["t"] == 4_000_000

    # Missing booleans are false; ext/rtr/fd frames, unknown IDs, the BMS bus are ignored.
    bare = {"bus": "can_left_leg", "t": 4_500_000, "id": 2, "data": cmd.hex()}
    ignored = [
        frame("can_left_leg", 4_500_000, 3, cmd, ext=True),
        frame("can_left_leg", 4_500_000, 4, cmd, rtr=True),
        frame("can_left_leg", 4_500_000, 5, cmd, fd=True),
        frame("can_left_leg", 4_500_000, 0x40, cmd),
        frame("can_bms", 4_500_000, 0x10, b"\x01\x02"),
    ]
    c.send({"op": "step", "t": 5_000_000, "out": [bare] + ignored})
    (f,) = json.loads(c.recv_line())["in"]
    assert (f["id"], f["t"]) == (2, 5_000_000)

    # 0x7FF query ID on the waist/neck bus: all three motors answer, serialised on the bus.
    c.send({"op": "step", "t": 6_000_000, "out": [frame("can_waist_neck", 5_000_001, 0x7FF, encos.encode_query_id())]})
    replies = json.loads(c.recv_line())["in"]
    assert [bytes.fromhex(r["data"]) for r in replies] == [encos.encode_query_id_reply(i) for i in (0x17, 0x18, 0x19)]
    assert all(r["id"] == 0x7FF for r in replies)
    ts = [r["t"] for r in replies]
    assert ts[0] == 6_000_000 and ts == sorted(ts) and len(set(ts)) == 3

    # 4. stop ends the session: the bridge closes the connection without replying.
    c.send({"op": "stop", "t": 6_000_000})
    assert c.rfile.readline() == b""
    c.close()
    bridge = server.join()
    assert bridge.stopped and bridge.n.ignored == 5 and bridge.n.mit == 3


def test_hello_period_is_always_1ms():
    server = Server()
    c = Client(server.port)
    reply = c.call({**HELLO, "period_ns": 2_000_000, "extra": "ignored"})
    assert reply == {"v": 1, "op": "hello", "period_ns": 1_000_000}
    c.send({"op": "stop", "t": 0})
    c.close()
    server.join()
