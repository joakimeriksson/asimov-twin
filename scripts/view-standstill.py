"""See a closed-loop run: replay the bridge's trace (out/standstill/trace.csv) on the MuJoCo model.

    uv run --project bridge mjpython scripts/view-standstill.py             # the interactive viewer
    uv run --project bridge python scripts/view-standstill.py --video out/standstill/standstill.mp4

The interactive viewer needs `mjpython` on macOS (`python` elsewhere); space pauses, and the
mouse orbits and zooms. The video is rendered offscreen at the run's own pace (real time,
`--speed` to change it) and encoded with ffmpeg. The trace has the base pose and every joint
angle, so the replay is exact at the trace's rate (every 10 ms by default).
"""
from __future__ import annotations

import argparse
import csv
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from bridge.sim import load_model  # noqa: E402


def frames(model: mujoco.MjModel, trace: Path):
    """(time s, qpos, pinned) per trace row."""
    rows = list(csv.DictReader(open(trace)))
    cols = []
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
        if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
            free = model.jnt_qposadr[j]
        else:
            cols.append((model.jnt_qposadr[j], f"{name.removesuffix('_joint')}.q"))
    base = ["base_x", "base_y", "base_z", "base_qw", "base_qx", "base_qy", "base_qz"]
    for r in rows:
        q = model.qpos0.copy()
        q[free:free + 7] = [float(r[c]) for c in base]
        for adr, c in cols:
            if c in r:
                q[adr] = float(r[c])
        yield int(r["t_ns"]) / 1e9, q, r.get("pinned") in ("1", "True", "true")


def camera(cam: mujoco.MjvCamera, data: mujoco.MjData, model: mujoco.MjModel) -> None:
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis_link")
    cam.distance, cam.azimuth, cam.elevation = 2.4, 135.0, -12.0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", type=Path, default=Path("out/standstill/trace.csv"))
    ap.add_argument("--video", type=Path, help="render to this file (mp4) instead of a window")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (1 = real time)")
    ap.add_argument("--size", default="960x720")
    a = ap.parse_args()
    model = load_model()
    data = mujoco.MjData(model)
    rows = list(frames(model, a.trace))
    if not rows:
        sys.exit(f"{a.trace}: no rows")
    dt = rows[1][0] - rows[0][0] if len(rows) > 1 else 0.01
    print(f"{a.trace}: {len(rows)} frames, {rows[0][0]:.2f}..{rows[-1][0]:.2f} s of virtual time", file=sys.stderr)

    if a.video:
        w, h = (int(x) for x in a.size.split("x"))
        model.vis.global_.offwidth, model.vis.global_.offheight = max(w, model.vis.global_.offwidth), max(h, model.vis.global_.offheight)
        r = mujoco.Renderer(model, h, w)
        cam = mujoco.MjvCamera()
        fps = round(1 / dt * a.speed)
        enc = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps),
                                "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", str(a.video)], stdin=subprocess.PIPE)
        for _, q, _ in rows:
            data.qpos[:] = q
            mujoco.mj_forward(model, data)
            camera(cam, data, model)
            r.update_scene(data, cam)
            enc.stdin.write(r.render().tobytes())
        enc.stdin.close()
        enc.wait()
        print(f"wrote {a.video} ({len(rows) / fps:.1f} s at {fps} fps)", file=sys.stderr)
        return

    with mujoco.viewer.launch_passive(model, data) as v:
        camera(v.cam, data, model)
        while v.is_running():
            for t, q, _ in rows:
                if not v.is_running():
                    break
                start = time.monotonic()
                data.qpos[:] = q
                data.time = t
                mujoco.mj_forward(model, data)
                v.sync()
                time.sleep(max(0.0, dt / a.speed - (time.monotonic() - start)))
            time.sleep(1.0)  # then from the start again


if __name__ == "__main__":
    main()
