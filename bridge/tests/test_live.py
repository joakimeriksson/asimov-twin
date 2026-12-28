"""viz/demo/live.py: the systems view live, served by the world node (bridge.v1node --live).

Needs a duck-sim checkout as test_duck.py does; skipped without one. No kernel and no boards: the
world is stepped here, and events.ndjson is written by hand.
"""

import json
import math
import os
import socket
import struct
import time
import urllib.request
from pathlib import Path

import pytest

from bridge import duck as D
from bridge.cosim import Options
from bridge.v1node import PHYSICS_NS, World

DUCK_SIM = Path(os.environ.get("DUCK_SIM") or Path(__file__).resolve().parents[3] / "duck-sim")
SCENE = DUCK_SIM / "upstream/microduck_rl/src/mjlab_microduck/robot/microduck/scene_backlash.xml"
pytestmark = pytest.mark.skipif(not SCENE.exists(), reason=f"no duck-sim with Pollen's scene at {DUCK_SIM}")
AT = (1.0, 0.6, -math.pi / 2)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture(scope="module")
def live(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("live")
    (tmp / "run").mkdir()
    console = "Welcome to microduck OS\nPAD_READY\nsh-5.3# ".encode().hex()
    (tmp / "run/events.ndjson").write_text(
        '{"type":"mote_added","t":0,"node":1,"name":"duck"}\n'
        f'{{"type":"serial","t":5000000,"node":1,"port":"console","data":"{console}"}}\n'
        '{"type":"serial","t":6000000,"node":1,"port":"dynamixel","data":"ff"}\n')
    w = World(Options(), log=open("/dev/null", "w"), duck_origin=AT, duck_sim=str(DUCK_SIM))
    port, cam = free_port(), free_port()
    w.go_live(f"127.0.0.1:{port}", tmp / "run", tmp / "static", str(DUCK_SIM),
              duck_camera=f"127.0.0.1:{cam}", duck_identity=str(tmp / "identity.txt"))
    w.on_hello({"t": 0, "name": "world", "slice_ns": 1_000_000})
    assert w.live.ready.wait(120)
    w.cam_port = cam
    return w, f"http://127.0.0.1:{port}"


def step(w: World, n: int) -> list[dict]:
    out = []
    for _ in range(n):
        t = w.bridge.sim.t_ns
        o, _ = w.on_step(t, t + PHYSICS_NS, [])
        out += o
    return out


def get(base: str, path: str) -> bytes:
    return urllib.request.urlopen(base + path, timeout=10).read()


def post(base: str, path: str, body: dict) -> dict:
    req = urllib.request.Request(base + path, json.dumps(body).encode(), {"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=10).read())


def test_a_live_world_declares_the_ducks_console_and_does_not_repeat(live):
    w, _ = live
    assert {"name": "duck_console", "kind": "serial"} in w.ports
    assert w.deterministic is False


def test_the_page_gets_the_model_the_pose_and_the_runs_events(live):
    w, base = live
    step(w, 30)
    d = json.loads(get(base, "/data.json"))
    assert d["live"] is True and d["meshes"] and "duck" in d["consoles"]
    assert 30 < d["duck_camera"]["fovy"] < 45 and d["links"]["duck"]["url"] == "/duck-console/"
    pose = get(base, "/live/pose")
    assert len(pose) == 4 * (1 + (len(d["meshes"]) + 2) * 7)        # the meshes, Asimov's camera, the duck's
    t = struct.unpack("<f", pose[:4])[0]
    assert 0.02 <= t <= 0.031
    for _ in range(50):          # the events thread reads events.ndjson as it grows
        st = json.loads(get(base, "/live/state?b=0&c=&z=0"))
        if st["pad"]:
            break
        time.sleep(0.05)
    assert st["pad"] is True and st["slice_us"] == 1000
    assert [ln[1] for ln in st["consoles"]["duck"]] == ["Welcome to microduck OS", "PAD_READY"]
    assert st["partial"]["duck"][1] == "sh-5.3# "
    assert st["wires"]["dynamixel"]["duck"][0] == 1
    labels = [m["label"] for m in st["moments"]]
    assert "duck: Pollen's OS starts" in labels and "duck: your gamepad is on" in labels
    assert len(st["z"]) == 3                                  # one pelvis height per 10 ms
    # only what the page does not have yet
    st2 = json.loads(get(base, "/live/state?b=0&c=duck:2&z=3"))
    assert st2["consoles"]["duck"] == [] and st2["z"] == []


def test_the_gamepad_becomes_lines_on_the_ducks_console(live):
    w, base = live
    assert post(base, "/live/stand", {})["ok"]
    assert post(base, "/live/pad", {"ly": 0.5, "lx": -1})["ok"]
    assert post(base, "/live/tap", {"button": "y"})["ok"]
    assert post(base, "/live/type", {"text": "robotctl health\n"})["ok"]
    assert not post_quiet(base, "/live/tap", {"button": "nope"})
    t0 = w.bridge.sim.t_ns
    out = step(w, 4000)
    lines = [(o["t"] - t0, bytes.fromhex(o["data"]).decode()) for o in out if o.get("port") == "duck_console"]
    sent = [s for _, s in lines]
    assert "P -32767 16384 0 0\n" in sent and "T 8\n" in sent and "C robotctl health\n" in sent
    # Start, Start 2.5 s later, D-pad right 3.2 s after the first: on the duck's time, not the page's
    starts = [t for t, s in lines if s in ("T 64\n", "T 2048\n")]
    assert len(starts) == 3 and starts[1] - starts[0] == 2_500_000_000 and starts[2] - starts[0] == 3_200_000_000
    # Y, pressed with the stand-up, waits its turn: after the stand-up's last press, not inside it
    assert next(t for t, s in lines if s == "T 8\n") >= starts[2] + 700_000_000
    assert all(o["t"] <= w.bridge.sim.t_ns for o in out)


def test_the_recorder_keeps_every_snapshot_in_the_render_model(live, tmp_path):
    w, base = live
    lv = w.live
    lv.record_path, lv.record, lv.recorded = tmp_path / "rec.bin", None, 0
    step(w, 500)                                        # 50 snapshots of 10 ms
    lv.record.flush()
    meta = json.loads((tmp_path / "rec.bin.json").read_text())
    raw = (tmp_path / "rec.bin").read_bytes()
    assert meta["nq"] == lv.render[0].nq and len(raw) == lv.recorded * meta["row_bytes"] and lv.recorded >= 49
    t = [struct.unpack_from("<q", raw, i * meta["row_bytes"])[0] for i in range(lv.recorded)]
    assert all(b - a == 10_000_000 for a, b in zip(t, t[1:]))
    # the duck's trunk, where the world has it, in the render model's qpos
    import numpy as np
    model = lv.render[0]
    q = np.frombuffer(raw[-meta["row_bytes"] + 8:], "<f4")
    j = next(j for j in range(model.njnt) if model.jnt_type[j] == 0 and (mujoco_name(model, j) or "").startswith(D.PREFIX))
    a = int(model.jnt_qposadr[j])
    tq = w.duck.world.trunk_q
    assert np.allclose(q[a:a + 3], lv.snap_q[tq:tq + 3], atol=1e-5)
    lv.record_path = None


def mujoco_name(model, j):
    import mujoco
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)


def test_presses_reach_the_duck_spaced_and_a_second_stand_up_is_not_a_second_start(live):
    # at a tenth of real time, a person's clicks land close together in the duck's time: Start toggles
    # its motors, so a second stand-up halfway through the first would let it fall
    w, base = live
    step(w, 100)
    assert json.loads(get(base, "/live/state?b=0&c=&z=0"))["stood"]
    assert post(base, "/live/stand", {})["ok"]          # stood already: this is A (sit / stand)
    assert post(base, "/live/stand", {})["busy"]        # while A is on its way: nothing more
    assert post(base, "/live/tap", {"button": "x"})["ok"]
    assert post(base, "/live/tap", {"button": "b"})["ok"]
    assert json.loads(get(base, "/live/state?b=0&c=&z=0"))["pressing"]
    t0 = w.bridge.sim.t_ns
    out = step(w, 2000)
    taps = [(o["t"] - t0, bytes.fromhex(o["data"]).decode()) for o in out
            if o.get("port") == "duck_console" and bytes.fromhex(o["data"]).startswith(b"T ")]
    assert [s for _, s in taps] == ["T 1\n", "T 4\n", "T 2\n"], "A, X, B: no second Start"
    gaps = [b[0] - a[0] for a, b in zip(taps, taps[1:])]
    assert all(g >= 700_000_000 for g in gaps), gaps
    assert not json.loads(get(base, "/live/state?b=0&c=&z=0"))["pressing"]


def test_only_the_pages_own_requests_drive_the_duck(live):
    """A line typed on the duck's console runs in its root shell: no other site's page may send one."""
    _, base = live

    def status(path: str, headers: dict, body: bytes | None = b'{"ly": 0, "lx": 0}') -> int:
        try:
            return urllib.request.urlopen(urllib.request.Request(base + path, body, headers), timeout=10).status
        except urllib.error.HTTPError as e:
            return e.code

    js = {"Content-Type": "application/json"}
    assert status("/live/pad", {"Content-Type": "text/plain"}) == 403          # another site's no-cors POST
    assert status("/live/pad", {**js, "Origin": "http://elsewhere.example"}) == 403
    assert status("/live/pad", {**js, "Host": "rebound.example:80"}) == 403    # a DNS name rebound onto this port
    assert status("/live/state?b=0&c=&z=0", {"Host": "rebound.example"}, None) == 403
    assert status("/live/pad", {**js, "Origin": base}) == 200
    assert status("/live/pad", {**js, "Host": "localhost"}) == 200
    # another site's <img> or no-cors fetch gets nothing; following a link to the page still works
    assert status("/live/state?b=0&c=&z=0", {"Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "no-cors"}, None) == 403
    assert status("/duck-console/", {"Sec-Fetch-Site": "same-site", "Sec-Fetch-Mode": "no-cors"}, None) == 403
    assert status("/live/state?b=0&c=&z=0", {"Sec-Fetch-Site": "cross-site", "Sec-Fetch-Mode": "navigate"}, None) == 200


def test_the_ducks_console_relay_takes_only_this_pages_websocket(live):
    w, base = live
    assert w.live.console is not None and w.live.console.page_port == int(base.rsplit(":", 1)[1])


def post_quiet(base: str, path: str, body: dict) -> bool:
    try:
        return post(base, path, body)["ok"]
    except urllib.error.HTTPError:
        return False


def test_a_push_shoves_the_duck_from_the_side_asked(live):
    w, base = live
    q = w.bridge.sim.data.qpos
    tq = w.duck.world.trunk_q
    assert post(base, "/live/push", {"robot": "duck", "side": "front"})["ok"]
    step(w, 2)
    f = w.bridge.sim.data.xfrc_applied[w.duck.world.trunk_body, :3].copy()
    assert w.duck.shoves == 1 and abs(f[2]) < 1e-9
    # the duck faces -y (yaw -pi/2): a push from the front points +y
    assert f[1] > 2 and abs(f[0]) < 1e-6
    step(w, 150)
    assert not w.bridge.sim.data.xfrc_applied[w.duck.world.trunk_body, :3].any()
    st = json.loads(get(base, "/live/state?b=0&c=&z=0"))
    assert any(m["label"] == "you push the duck from the front" for m in st["moments"])
    assert q[tq + 2] > 0                                       # still in the world


def test_the_ducks_camera_sensor_sees_the_world(live):
    """A board on the camera feed gets pictures of the room from the duck's head, 30 a second of virtual time."""
    import numpy as np
    w, _ = live
    board = socket.create_connection(("127.0.0.1", w.cam_port), timeout=10)
    for _ in range(100):                     # the world's side has the connection
        if w.live.eyes.conn is not None:
            break
        time.sleep(0.02)
    step(w, 80)                              # 80 ms: two or three pictures due
    buf = b""
    while len(buf) < 16:
        buf += board.recv(65536)
    magic, width, height, seq, n = struct.unpack_from("<4sHHII", buf)
    assert (magic, width, height, n) == (b"DKCF", 640, 360, 640 * 360 * 3) and seq >= 1
    while len(buf) < 16 + n:
        buf += board.recv(1 << 20)
    img = np.frombuffer(buf[16:16 + n], np.uint8).reshape(360, 640, 3)
    # the seated duck looks down at the floor at its feet: lit wood, not the black inside of its own head
    assert img.mean() > 60 and (img[..., 0].astype(int) - img[..., 2]).mean() > 15
    board.close()
