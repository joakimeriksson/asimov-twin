"""MuJoCo side of the bridge: Menlo's 25-DoF model with torque actuators,
generic MIT-style motors, a gantry for the floating base, and the trace.

Menlo's XML is not edited: the actuators (one torque motor per hinge,
limited to the joint's `actuatorfrcrange`) are added at load time through
MjSpec, and the timestep is set to 1 ms to match the lock-step period.
Joint armature is the model's own; nothing else is added.

IMU: the model's own sensors on site `imu_in_pelvis` (`imu_ang_vel` gyro,
`imu_lin_acc` accelerometer) stand in for the board's LSM6DSV. The sample
is taken in the site frame, which is assumed to be the chip's axes (the
real chip's mounting rotation is not known). The accelerometer reports
specific force, like a real one: about +9.81 m/s^2 on the up axis at rest.
mj_step evaluates sensors before it integrates, so its sensordata is one
step old; `imu()` re-runs mj_forward at the current time (with the torques
and push the next step will apply) so the sample is at exactly t_ns.
mj_forward changes no state and not the solver warm start, so the
trajectory is the same whether or not samples are taken.

Push: `Push` windows apply a world-frame force to `pelvis_link` (at its
centre of mass, through `xfrc_applied`) on every physics step that starts
inside [t_ns, t_ns + duration_ns), and nothing outside.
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
PUSH_BODY = "pelvis_link"
FELL_Z = 0.35  # m; pelvis below this after release counts as a fall
IMU_TEMP_C = 25.0  # reported IMU temperature (no thermal model)
PUSH_DIRS = {"x": (1.0, 0.0, 0.0), "-x": (-1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "-y": (0.0, -1.0, 0.0)}


@dataclass(frozen=True)
class Push:
    """A constant world-frame force on the pelvis for [t_ns, t_ns + duration_ns)."""

    t_ns: int
    force_n: float
    duration_ns: int = 60_000_000
    dir: str = "x"

    def force(self) -> np.ndarray:
        return self.force_n * np.array(PUSH_DIRS[self.dir])


def _r6(x: float) -> float:
    return round(float(x), 6) + 0.0  # 6 decimals; no -0.0


def _lowest_foot_z(model: mujoco.MjModel, data: mujoco.MjData) -> float:
    """The lowest point of Asimov's feet: its geoms named *foot*, in the pelvis's tree (another robot
    in the world, such as the duck with its foot_collision soles, is not Asimov)."""
    root = model.body_rootid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis_link")]
    foot = [g for g in range(model.ngeom) if "foot" in (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "")
            and model.body_rootid[model.geom_bodyid[g]] == root]
    return float(np.min(data.geom_xpos[foot, 2] - model.geom_size[foot, 0]))


def load_model(xml: Path = MODEL_XML, timestep: float = TIMESTEP, attach=None) -> mujoco.MjModel:
    """Compile Menlo's model with one torque actuator per motor (in MOTORS order)
    and a gantry weld on the pelvis, the feet just above the floor at qpos0.

    `attach(spec)`, when given, adds more to the world before the last compile (another robot:
    `bridge.duck`). It comes after everything of Asimov's, so Asimov's joints, actuators and
    sensors keep their indices: its 25 motors are still actuators 0..24."""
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
    if attach is not None:
        attach(spec)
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
    fell: bool = False  # pelvis below FELL_Z at any step after release


class Sim:
    def __init__(
        self,
        xml: Path = MODEL_XML,
        heartbeat_ns: int = encos.HEARTBEAT_TIMEOUT_NS,
        trace_every: int = 10,
        pushes: list[Push] | tuple[Push, ...] = (),
        attach=None,
    ):
        # attach: more in the world than Asimov (load_model); what drives it joins `riders`
        self.model = load_model(xml, attach=attach)
        self.data = mujoco.MjData(self.model)
        # others in the world (bridge.duck's Microduck): pre_step() before each mj_step, after
        # Asimov's torques are set, and post_step(dt_s) after it
        self.riders: list = []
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
        # Asimov's motors are actuators 0..n-1; another robot's come after (load_model's attach)
        self.tau_lo = self.model.actuator_ctrlrange[:n, 0].copy()
        self.tau_hi = self.model.actuator_ctrlrange[:n, 1].copy()
        # MIT setpoints, one row per motor; `active` false = no command (zero torque).
        self.kp = np.zeros(n)
        self.kd = np.zeros(n)
        self.p_des = np.zeros(n)
        self.v_des = np.zeros(n)
        self.t_ff = np.zeros(n)
        self.active = np.zeros(n, dtype=bool)
        self.tau = np.zeros(n)
        self.zero = np.zeros(n)
        # Motor angles from joint angles: identity, or a linear linkage (set_linkage) where
        # two motors drive two joints together (a parallel ankle). Motor torques act on the
        # joints through its transpose.
        self.T = np.eye(n)
        # The floating base: on the gantry (welded) until released.
        self.gantry = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_EQUALITY, GANTRY)
        self.data.eq_active[self.gantry] = 1
        mujoco.mj_forward(self.model, self.data)
        self.pinned = True
        self.released_ns: int | None = None
        # Push disturbances and the IMU sensors.
        self.pushes = sorted(pushes, key=lambda p: p.t_ns)
        self.push_body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, PUSH_BODY)
        assert self.push_body >= 0, PUSH_BODY
        self.push_n = 0.0  # force magnitude applied in the last physics step
        self.on_step = None  # called after every physics step (a live viewer)
        self.imu_gyro = self._sensor("imu_ang_vel")
        self.imu_accel = self._sensor("imu_lin_acc")
        self._imu_cache: tuple | None = None
        # Trace
        self.trace_every = trace_every
        self.trace = io.StringIO()
        self.trace_hash = hashlib.sha256()
        self.stats = TraceStats()
        self._trace_header()

    def _sensor(self, name: str) -> slice:
        sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, name)
        assert sid >= 0, name
        adr, dim = int(self.model.sensor_adr[sid]), int(self.model.sensor_dim[sid])
        assert dim == 3, name
        return slice(adr, adr + dim)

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
        self._imu_cache = None

    # -- motors -----------------------------------------------------------
    def command(self, m: Motor, cmd: encos.MitCommand, t_ns: int) -> None:
        i = m.index
        self.kp[i], self.kd[i], self.p_des[i], self.v_des[i], self.t_ff[i] = cmd.kp, cmd.kd, cmd.p_des, cmd.v_des, cmd.t_ff
        self.active[i] = True
        m.last_cmd_ns = t_ns
        m.commands += 1
        if m.enabled_ns is None and (cmd.kp > 0 or cmd.kd > 0 or cmd.t_ff != 0):
            m.enabled_ns = t_ns

    def set_linkage(self, a: Motor, b: Motor, k1: float, k2: float) -> None:
        """Motors a and b drive joints a and b (say ankle pitch and roll) together:
        joint_a = (A - B) / k1 and joint_b = (A + B) / k2, so A = (k1*ja + k2*jb) / 2 and
        B = (k2*jb - k1*ja) / 2 (angles from the motors' zeros)."""
        i, j = a.index, b.index
        self.T[[i, j], :] = 0.0
        self.T[i, i], self.T[i, j] = k1 / 2, k2 / 2
        self.T[j, i], self.T[j, j] = -k1 / 2, k2 / 2

    def _motor_angles(self) -> tuple[np.ndarray, np.ndarray]:
        d = self.data
        return self.T @ d.qpos[self.qadr] - self.zero, self.T @ d.qvel[self.dadr]

    def set_zero(self, m: Motor) -> None:
        """ENCOS "set zero" [M §7.2]: the current position becomes 0."""
        self.zero[m.index] = (self.T @ self.data.qpos[self.qadr])[m.index]

    def feedback(self, m: Motor) -> encos.Feedback:
        i = m.index
        qm, qdm = self._motor_angles()
        q, qd = float(qm[i]), float(qdm[i])
        cur = float(self.tau[i]) / m.ranges.kt
        return encos.Feedback(q, qd, cur, MOTOR_TEMP_C, MOTOR_TEMP_C, 0)

    def _heartbeat(self) -> None:
        if self.heartbeat_ns <= 0:
            return
        for m in self.motors:
            if self.active[m.index] and m.last_cmd_ns is not None and self.t_ns - m.last_cmd_ns > self.heartbeat_ns:
                self.active[m.index] = False  # [M §3.5]: no command for 500 ms -> the motor stops

    # -- stepping ---------------------------------------------------------
    def _inputs(self) -> tuple[np.ndarray, float]:
        """Set ctrl (motor torques from the state at t_ns) and xfrc_applied (the
        push active at t_ns) for a step starting now. Returns (tau, |push|)."""
        self._heartbeat()
        d = self.data
        q, qd = self._motor_angles()
        tau = self.kp * (self.p_des - q) + self.kd * (self.v_des - qd) + self.t_ff
        tau = np.clip(np.where(self.active, tau, 0.0), self.tau_lo, self.tau_hi)  # each motor's limit
        d.ctrl[: len(self.motors)] = np.clip(self.T.T @ tau, self.tau_lo, self.tau_hi)  # on the joints
        f = np.zeros(3)
        for p in self.pushes:
            if p.t_ns <= self.t_ns < p.t_ns + p.duration_ns:
                f += p.force()
        d.xfrc_applied[self.push_body, :3] = f
        return tau, float(np.linalg.norm(f))

    def step(self) -> None:
        """One physics step of TIMESTEP: motor torques from the current state, then mj_step."""
        d = self.data
        self.tau, self.push_n = self._inputs()
        for r in self.riders:
            r.pre_step()
        mujoco.mj_step(self.model, d)
        self.steps += 1
        self.t_ns += self.dt_ns
        for r in self.riders:
            r.post_step(self.dt_ns / 1e9)
        if self.on_step is not None:
            self.on_step()
        z = float(d.qpos[2])
        if not self.pinned:
            self.stats.pelvis_z_min = min(self.stats.pelvis_z_min, z)
            self.stats.pelvis_z_max = max(self.stats.pelvis_z_max, z)
            self.stats.fell = self.stats.fell or z < FELL_Z
        if self.steps % self.trace_every == 0:
            self._trace_row()

    def imu(self) -> tuple[list[float], list[float]]:
        """(gyro rad/s, accel m/s^2) at t_ns in the imu_in_pelvis site frame, 6 decimals."""
        key = (self.steps, self.pinned)
        if self._imu_cache is None or self._imu_cache[0] != key:
            self._inputs()  # what the next step will apply; it recomputes the same
            mujoco.mj_forward(self.model, self.data)
            sd = self.data.sensordata
            sample = ([_r6(x) for x in sd[self.imu_gyro]], [_r6(x) for x in sd[self.imu_accel]])
            self._imu_cache = (key, sample)
        return self._imu_cache[1]

    def advance_to(self, t_ns: int) -> None:
        while self.t_ns + self.dt_ns <= t_ns:
            self.step()

    # -- trace ------------------------------------------------------------
    def _trace_header(self) -> None:
        cols = ["t_ns", "pinned", "base_x", "base_y", "base_z", "base_qw", "base_qx", "base_qy", "base_qz"]
        for m in MOTORS:
            j = m.joint.removesuffix("_joint")
            cols += [f"{j}.q", f"{j}.qd", f"{j}.tau"]
        cols += ["push_n", "imu_gx", "imu_gy", "imu_gz", "imu_ax", "imu_ay", "imu_az"]
        self._emit(",".join(cols))

    def _trace_row(self) -> None:
        d = self.data
        vals = [str(self.t_ns), "1" if self.pinned else "0"]
        vals += [f"{x:.6f}" for x in d.qpos[:7]]
        for i in range(len(self.motors)):
            vals += [f"{d.qpos[self.qadr[i]]:.6f}", f"{d.qvel[self.dadr[i]]:.5f}", f"{self.tau[i]:.4f}"]
        gyro, accel = self.imu()
        vals += [f"{self.push_n:.3f}"] + [f"{x:.6f}" for x in gyro + accel]
        self._emit(",".join(vals))
        self.stats.rows += 1

    def _emit(self, line: str) -> None:
        line += "\n"
        self.trace.write(line)
        self.trace_hash.update(line.encode())

    def joint_q(self, joint: str) -> float:
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint)
        return float(self.data.qpos[self.model.jnt_qposadr[jid]])
