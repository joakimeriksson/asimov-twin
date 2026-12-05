"""A standing pose and MIT gains that hold the 25-DoF model upright.

Used by the self-test's fake emulator and as the reference for phase 7's
stand-still controller. Angles are MuJoCo joint coordinates, which the
bridge reports as motor positions (zero offset 0, same sign).

The model has no keyframe. The pose is a slight crouch: both legs bend
the same way about the pitch axes (left axes +y, right axes -y, so the
right side's numbers are negated), hip + ankle = -knee keeps the feet
flat. The arms hang at the model's reference pose (qpos0: elbows at their
`ref` of ±0.785 rad).
"""

from __future__ import annotations

from .encos import MitCommand
from .robot import MOTORS

CROUCH = 0.25  # rad of hip pitch; knee = 2*CROUCH, ankle pitch = -CROUCH

POSE: dict[str, float] = {
    "left_hip_pitch_joint": -CROUCH,
    "left_knee_joint": 2 * CROUCH,
    "left_ankle_pitch_joint": -CROUCH,
    "right_hip_pitch_joint": CROUCH,
    "right_knee_joint": -2 * CROUCH,
    "right_ankle_pitch_joint": CROUCH,
    "left_elbow_joint": 0.785398,
    "right_elbow_joint": -0.785398,
}

# (kp [N·m/rad], kd [N·m·s/rad]) by joint group. The ENCOS MIT command
# limits kp to 0..500 and kd to 0..5 for all five models (table 9-1).
#
# Found by search (2026-12-05, pure PD, no balance feedback): the legs need
# kp >= ~300 at hips and knees, and the ankles must be stiffer than the
# inverted pendulum's m*g*h (35.6 kg * 9.81 * ~0.6 m ~ 210 N·m/rad, shared
# by two ankles). With ankle pitch kp 80 or hip/knee kp 150 the model falls
# within seconds. With these gains it stands 10 s at crouches 0.15..0.35 rad
# (pelvis height range ~6 mm, tilt < 3 deg) and survives a 60 N, 0.1 s push
# on the pelvis.
GAINS: dict[str, tuple[float, float]] = {
    "hip_pitch": (300.0, 5.0),
    "hip_roll": (300.0, 5.0),
    "hip_yaw": (150.0, 3.0),
    "knee": (300.0, 5.0),
    "ankle_pitch": (200.0, 5.0),
    "ankle_roll": (100.0, 3.0),
    "waist_yaw": (150.0, 4.0),
    "shoulder_pitch": (40.0, 1.0),
    "shoulder_roll": (40.0, 1.0),
    "shoulder_yaw": (30.0, 1.0),
    "elbow": (30.0, 1.0),
    "wrist_yaw": (10.0, 0.5),
    "neck_yaw": (10.0, 0.5),
    "neck_pitch": (10.0, 0.5),
}


def group(joint: str) -> str:
    j = joint.removesuffix("_joint")
    for side in ("left_", "right_"):
        j = j.removeprefix(side)
    return j


def command(joint: str) -> MitCommand:
    kp, kd = GAINS[group(joint)]
    return MitCommand(p_des=POSE.get(joint, 0.0), v_des=0.0, kp=kp, kd=kd, t_ff=0.0)


def commands() -> dict[str, MitCommand]:
    return {m.joint: command(m.joint) for m in MOTORS}
