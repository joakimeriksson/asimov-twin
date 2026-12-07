"""Videos of a built demo (build.py's DEST), rendered on the CPU (softrender.py): the third-person
view (DEST/third.mp4) and the head camera (DEST/headcam.mp4), at real time from virtual time 0.
The page shows them when three.js cannot load; film.py cuts them into the film.

    uv run --project bridge --with pillow python viz/demo/render.py DEST [--fps 30] [--jobs 8]
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from softrender import Scene, render, third_person  # noqa: E402

_scene = None
THIRD = (960, 540)
HEAD = (640, 360)


def _init(dest):
    global _scene
    _scene = Scene(Path(dest))


def _frame(t):
    eye, R = third_person(_scene, t)
    a = render(_scene, t, eye, R, 40, *THIRD).tobytes()
    eye, R, fovy = _scene.head_camera(t)
    b = render(_scene, t, eye, R, fovy, *HEAD).tobytes()
    return a, b


def encoder(path: Path, size, fps):
    return subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
                             "-r", str(fps), "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "21", "-g", str(fps),
                             "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dest", type=Path)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
    a = ap.parse_args()
    sc = Scene(a.dest)
    t_end = sc.data["run"]["t_end"]
    times = [i / a.fps for i in range(int(t_end * a.fps) + 1)]
    e1, e2 = encoder(a.dest / "third.mp4", THIRD, a.fps), encoder(a.dest / "headcam.mp4", HEAD, a.fps)
    with Pool(a.jobs, _init, (str(a.dest),)) as pool:
        for i, (x, y) in enumerate(pool.imap(_frame, times, chunksize=4)):
            e1.stdin.write(x)
            e2.stdin.write(y)
            if i % 150 == 0:
                print(f"  {times[i]:.1f} / {t_end:.1f} s", file=sys.stderr, flush=True)
    for e in (e1, e2):
        e.stdin.close()
        e.wait()
    print(f"{a.dest}/third.mp4, {a.dest}/headcam.mp4: {len(times)} frames at {a.fps} fps", file=sys.stderr)


if __name__ == "__main__":
    main()
