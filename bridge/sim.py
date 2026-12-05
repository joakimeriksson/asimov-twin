"""MuJoCo side of the bridge: Menlo's 25-DoF model with torque actuators,
generic MIT-style motors, a gantry for the floating base, and the trace.

Menlo's XML is not edited: the actuators (one torque motor per hinge,
limited to the joint's `actuatorfrcrange`) are added at load time through
MjSpec, and the timestep is set to 1 ms to match the lock-step period.
Joint armature is the model's own; nothing else is added.
"""

from __future__ import annotations

import hashlib
import io
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from . import encos
from .robot import MOTORS, MotorSpec

REPO = Path(__file__).resolve().parent.parent
MODEL_XML = REPO / "external/asimov-1/sim-model/asimov_1_25dof/xml/asimov_1_25dof.xml"

TIMESTEP = 0.001  # s; the lock-step period (AS1-PLAN decision 5)
FOOT_CLEARANCE = 0.001  # m; how far above the floor the gantry sets the feet down
MOTOR_TEMP_C = 25.0  # reported coil and MOS temperature (no thermal model)


GANTRY = "gantry"  # the weld that holds the pelvis while on the gantry


def _lowest_foot_z(model: mujoco.MjModel, data: mujoco.MjData) -> float:
    foot = [g for g in range(model.ngeom) if "foot" in (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "")]
    return float(np.min(data.geom_xpos[foot, 2] - model.geom_size[foot, 0]))


def load_model(xml: Path = MODEL_XML, timestep: float = TIMESTEP) -> mujoco.MjModel:
    """Compile Menlo's model with one torque actuator per motor (in MOTORS order)
    and a gantry weld on the pelvis, the feet just above the floor at qpos0."""
    if not xml.exists():
        raise FileNotFoundError(f"{xml}: run `MESHES=1 sh scripts/fetch-asimov-1.sh` first")
    spec = mujoco.MjSpec.from_file(str(xml))
    spec.option.timestep = timestep
    joints = {j.name: j for j in spec.joints}
    for m in MOTORS:
        j = joints[m.joint]
        lo, hi = (float(x) for x in j.actfrcrange)
        a = spec.add_actuator()
        a.name = f"{m.joint.removesuffix('_joint')}_motor"
        a.target = m.joint
        a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.set_to_motor()
        a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
        a.ctrlrange = [lo, hi]
    # Put the feet on the floor at qpos0 (the pelvis is at 0.63 m in the XML).
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    pelvis = spec.body("pelvis_link")
    pelvis.pos = [pelvis.pos[0], pelvis.pos[1], pelvis.pos[2] + FOOT_CLEARANCE - _lowest_foot_z(model, data)]
    # The gantry: a stiff weld of the pelvis to the world at its qpos0 pose.
    eq = spec.add_equality()
    eq.name = GANTRY
    eq.type = mujoco.mjtEq.mjEQ_WELD
    eq.objtype = mujoco.mjtObj.mjOBJ_BODY
    eq.name1 = "pelvis_link"
    eq.solref = [0.004, 1.0]
    return spec.compile()


@dataclass
class Motor:
    """A generic motor: CAN node (bus, ID, poll/reply) around one joint's PD law."""

    spec: MotorSpec
    ranges: encos.ModelRanges
    index: int  # position in MOTORS / actuator id
    qadr: int
    dadr: int
    last_cmd_ns: int | None = None
    enabled_ns: int | None = None  # first command with non-zero gain or torque
    last_reply_ns: int = -1
    commands: int = 0


@dataclass
class TraceStats:
    pelvis_z_min: float = math.inf
    pelvis_z_max: float = -math.inf
    rows: int = 0


class Sim:
    def __init__(self, xml: Path = MODEL_XML, heartbeat_ns: int = encos.HEARTBEAT_TIMEOUT_NS, trace_every: int = 10):
        self.model = load_model(xml)
        self.data = mujoco.MjData(self.model)
        self.dt_ns = int(round(self.model.opt.timestep * 1e9))
        self.heartbeat_ns = heartbeat_ns
        self.t_ns = 0
        self.steps = 0
        mj = mujoco.mj_name2id
        self.motors: list[Motor] = []
        for i, s in enumerate(MOTORS):
            jid = mj(self.model, mujoco.mjtObj.mjOBJ_JOINT, s.joint)
            assert jid >= 0, s.joint
            assert mj(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{s.joint.removesuffix('_joint')}_motor") == i
            self.motors.append(
                Motor(s, encos.MODELS[s.model], i, int(self.model.jnt_qposadr[jid]), int(self.model.jnt_dofadr[jid]))
            )
        self.by_addr = {(m.spec.bus, m.spec.can_id): m for m in self.motors}
        n = len(self.motors)
        self.qadr = np.array([m.qadr for m in self.motors])
        self.dadr = np.array([m.dadr for m in self.motors])
        self.tau_lo = self.model.actuator_ctrlrange[:, 0].copy()
        self.tau_hi = self.model.actuator_ctrlrange[:, 1].copy()
        # MIT setpoints, one row per motor; `active` false = no command (zero torque).
        self.kp = np.zeros(n)
        self.kd = np.zeros(n)
        self.p_des = np.zeros(n)
        self.v_des = np.zeros(n)
        self.t_ff = np.zeros(n)
        self.active = np.zeros(n, dtype=bool)
        self.tau = np.zeros(n)
        self.zero = np.zeros(n)
        # The floating base: on the gantry (welded) until released.
        self.gantry = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_EQUALITY, GANTRY)
        self.data.eq_active[self.gantry] = 1
        mujoco.mj_forward(self.model, self.data)
        self.pinned = True
        self.released_ns: int | None = None
        # Trace
        self.trace_every = trace_every
        self.trace = io.StringIO()
        self.trace_hash = hashlib.sha256()
        self.stats = TraceStats()
        self._trace_header()

    # -- base / gantry --------------------------------------------------
    def release(self) -> None:
        """Lower the gantry until the feet are just above the floor, then let go."""
        if not self.pinned:
            return
        d = self.data
        d.qvel[:6] = 0
        mujoco.mj_kinematics(self.model, d)
        d.qpos[2] += FOOT_CLEARANCE - _lowest_foot_z(self.model, d)
        d.eq_active[self.gantry] = 0
        mujoco.mj_forward(self.model, d)
        self.pinned = False
        self.released_ns = self.t_ns

    # -- motors -----------------------------------------------------------
    def command(self, m: Motor, cmd: encos.MitCommand, t_ns: int) -> None:
        i = m.index
        self.kp[i], self.kd[i], self.p_des[i], self.v_des[i], self.t_ff[i] = cmd.kp, cmd.kd, cmd.p_des, cmd.v_des, cmd.t_ff
        self.active[i] = True
        m.last_cmd_ns = t_ns
        m.commands += 1
        if m.enabled_ns is None and (cmd.kp > 0 or cmd.kd > 0 or cmd.t_ff != 0):
            m.enabled_ns = t_ns

    def set_zero(self, m: Motor) -> None:
        """ENCOS "set zero" [M §7.2]: the current position becomes 0."""
        self.zero[m.index] = self.data.qpos[m.qadr]

    def feedback(self, m: Motor) -> encos.Feedback:
        i = m.index
        q = float(self.data.qpos[m.qadr] - self.zero[i])
        qd = float(self.data.qvel[m.dadr])
        cur = float(self.tau[i]) / m.ranges.kt
        return encos.Feedback(q, qd, cur, MOTOR_TEMP_C, MOTOR_TEMP_C, 0)

    def _heartbeat(self) -> None:
        if self.heartbeat_ns <= 0:
            return
        for m in self.motors:
            if self.active[m.index] and m.last_cmd_ns is not None and self.t_ns - m.last_cmd_ns > self.heartbeat_ns:
                self.active[m.index] = False  # [M §3.5]: no command for 500 ms -> the motor stops

    # -- stepping ---------------------------------------------------------
    def step(self) -> None:
        """One physics step of TIMESTEP: motor torques from the current state, then mj_step."""
        self._heartbeat()
        d = self.data
        q = d.qpos[self.qadr] - self.zero
        qd = d.qvel[self.dadr]
        tau = self.kp * (self.p_des - q) + self.kd * (self.v_des - qd) + self.t_ff
        tau = np.where(self.active, tau, 0.0)
        self.tau = np.clip(tau, self.tau_lo, self.tau_hi)
        d.ctrl[:] = self.tau
        mujoco.mj_step(self.model, d)
        self.steps += 1
        self.t_ns += self.dt_ns
        z = float(d.qpos[2])
        if not self.pinned:
            self.stats.pelvis_z_min = min(self.stats.pelvis_z_min, z)
            self.stats.pelvis_z_max = max(self.stats.pelvis_z_max, z)
        if self.steps % self.trace_every == 0:
            self._trace_row()

    def advance_to(self, t_ns: int) -> None:
        while self.t_ns + self.dt_ns <= t_ns:
            self.step()

    # -- trace ------------------------------------------------------------
    def _trace_header(self) -> None:
        cols = ["t_ns", "pinned", "base_x", "base_y", "base_z", "base_qw", "base_qx", "base_qy", "base_qz"]
        for m in MOTORS:
            j = m.joint.removesuffix("_joint")
            cols += [f"{j}.q", f"{j}.qd", f"{j}.tau"]
        self._emit(",".join(cols))

    def _trace_row(self) -> None:
        d = self.data
        vals = [str(self.t_ns), "1" if self.pinned else "0"]
        vals += [f"{x:.6f}" for x in d.qpos[:7]]
        for i in range(len(self.motors)):
            vals += [f"{d.qpos[self.qadr[i]]:.6f}", f"{d.qvel[self.dadr[i]]:.5f}", f"{self.tau[i]:.4f}"]
        self._emit(",".join(vals))
        self.stats.rows += 1

    def _emit(self, line: str) -> None:
        line += "\n"
        self.trace.write(line)
        self.trace_hash.update(line.encode())

    def joint_q(self, joint: str) -> float:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint)
        return float(self.data.qpos[self.model.jnt_qposadr[jid]])
