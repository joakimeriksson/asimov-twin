"""The fake emulator holds the standing pose over TCP: replies, tracking, release, determinism."""

import hashlib

import pytest

from bridge import standing
from bridge.cosim import Options
from bridge.robot import MOTORS

from .fake_emu import run_standing
from .model import needs_model

pytestmark = needs_model

BOOT_S = 1.0  # the guest boots ~1-2 s of virtual time before any CAN traffic
CONTROL_S = 2.5  # 0.5 s on the gantry after the legs are enabled, then ~2 s standing


@pytest.fixture(scope="module")
def run():
    return run_standing(Options(), boot_s=BOOT_S, control_s=CONTROL_S)


def test_every_command_gets_one_reply_at_or_after_t1(run):
    assert len(run.replies) == run.commands == 25 * int(CONTROL_S * 1000 / 5)
    for t1, _, f in run.replies:
        assert f["t"] >= t1
    # Each motor's replies come out in order, never two at once on a bus.
    per_bus: dict[str, list[int]] = {}
    for _, _, f in run.replies:
        per_bus.setdefault(f["bus"], []).append(f["t"])
    for ts in per_bus.values():
        assert all(b - a >= 111_000 for a, b in zip(ts, ts[1:]))  # 8-byte frame at 1 Mbit/s


def test_replies_decode_sensibly(run):
    assert set(run.last_feedback) == {m.joint for m in MOTORS}
    for joint, fb in run.last_feedback.items():
        assert fb.error == 0 and fb.motor_temp == 25.0 and fb.mos_temp == 25.0
        assert abs(fb.velocity) < 0.5, joint  # standing still at the end
        assert abs(fb.position) < 3.2, joint


def test_joints_track_setpoints(run):
    sim = run.bridge.sim
    for m in MOTORS:
        target = standing.POSE.get(m.joint, 0.0)
        tol = 0.05 if m.is_leg else 0.1
        assert sim.joint_q(m.joint) == pytest.approx(target, abs=tol), m.joint
        assert run.last_feedback[m.joint].position == pytest.approx(target, abs=tol), m.joint


def test_released_and_standing(run):
    s = run.bridge.summary()
    # Released at the first 1 ms boundary 0.5 s after the last leg motor's first
    # enabled command (sent at boot + 0.66 ms).
    assert s["released_ns"] == int((BOOT_S + 0.501) * 1e9)
    assert run.bridge.sim.pinned is False
    assert 0.58 < s["pelvis_z_min"] <= s["pelvis_z_max"] < 0.63
    assert s["pelvis_z_max"] - s["pelvis_z_min"] < 0.02  # phase 7's criterion
    assert s["frames_from_emu"] == run.commands and s["ignored_frames"] == 0


def test_gantry_holds_without_commands():
    # Boot only: no CAN traffic, zero torque, the base stays on the gantry.
    r = run_standing(Options(), boot_s=1.0, control_s=0.0)
    assert r.bridge.sim.pinned and r.bridge.summary()["released_ns"] is None
    assert r.bridge.sim.data.qpos[2] > 0.6


def test_deterministic(run):
    again = run_standing(Options(), boot_s=BOOT_S, control_s=CONTROL_S)
    assert again.bridge.sim.trace_hash.hexdigest() == run.bridge.sim.trace_hash.hexdigest()
    assert again.received_sha256 == run.received_sha256
    assert canlog_hash(again) == canlog_hash(run)


def test_deterministic_with_jitter():
    opts = Options(latency_ns=400_000, jitter_ns=1_600_000, seed=7)  # Menlo's 0.4-2 ms
    a = run_standing(opts, boot_s=0.1, control_s=0.3)
    b = run_standing(opts, boot_s=0.1, control_s=0.3)
    assert a.received_sha256 == b.received_sha256 and canlog_hash(a) == canlog_hash(b)
    c = run_standing(Options(latency_ns=400_000, jitter_ns=1_600_000, seed=8), boot_s=0.1, control_s=0.3)
    assert c.received_sha256 != a.received_sha256
    for t1, _, f in a.replies:
        assert f["t"] >= t1


def canlog_hash(r) -> str:
    return hashlib.sha256("\n".join(r.bridge.canlog).encode()).hexdigest()


def test_stands_10s_released():
    # The phase 7 target: 10 s of virtual time released, pelvis height within 2 cm.
    r = run_standing(Options(), boot_s=1.0, control_s=10.5)
    s = r.bridge.summary()
    assert s["released_ns"] == 1_501_000_000
    assert s["pelvis_z_max"] - s["pelvis_z_min"] < 0.02
    assert s["pelvis_z_end"] > 0.58
