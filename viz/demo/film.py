"""The demo as a film: a title card, then the page itself filmed frame by frame in virtual time
(headless Chromium through Playwright, the page paused and stepped), encoded with ffmpeg.

    uv run --no-project --with playwright --with pillow python viz/demo/film.py URL OUT.mp4 [--fps 25] [--speed 1]
        [--from 0] [--to END] [--title TEXT] [--chromium PATH]

URL is a served demo (serve.py). --speed 2 films twice real time (a long run). The 3D view is
drawn by the page's three.js in software (SwiftShader), so a frame takes about a second.
"""
from __future__ import annotations

import argparse
import asyncio
import io
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

W, H = 1920, 1080
BG, INK, DIM, ACC = (15, 18, 22), (230, 233, 238), (138, 148, 163), (242, 165, 65)
ARGS = ["--no-sandbox", "--single-process", "--no-zygote", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
        "--ignore-gpu-blocklist", "--disable-features=MachPortRendezvous"]


def font(size, bold=False):
    for path, idx in (("/System/Library/Fonts/Menlo.ttc", 1 if bold else 0), ("DejaVuSansMono.ttf", 0)):
        try:
            return ImageFont.truetype(path, size, index=idx)
        except OSError:
            continue
    return ImageFont.load_default()


def card(title: str, lines: list[str]) -> Image.Image:
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle((160, 380, 170, 380 + 70 + 44 * len(lines)), fill=ACC)
    d.text((200, 372), title, font=font(54, True), fill=INK)
    for i, s in enumerate(lines):
        d.text((202, 462 + 44 * i), s, font=font(28), fill=DIM)
    return im


async def film(a, enc):
    from playwright.async_api import async_playwright
    async with async_playwright() as p:
        kw = {"executable_path": a.chromium} if a.chromium else {}
        b = await p.chromium.launch(args=ARGS, **kw)
        pg = await b.new_page(viewport={"width": W, "height": H})
        pg.on("pageerror", lambda e: print("page error:", e, file=sys.stderr))
        await pg.goto(a.url.split("?")[0] + "?paused", wait_until="load")
        await pg.wait_for_function("window.demo !== undefined", timeout=60000)
        await pg.wait_for_timeout(3000)
        data = await pg.evaluate("({title: demo.D.title, run: demo.D.run})")
        run = data["run"]
        t1 = a.to if a.to is not None else run["t_end"]
        lines = [f"{len(run['nodes'])} lock-step nodes: {', '.join(run['nodes'])} · {run['rounds']:,} rounds of {run['slice_us']} µs",
                 f"{run['sim_s']:.1f} s of virtual time took {run['wall_s']:.0f} s to compute ({run['slowdown']}× real time)",
                 f"replayed here at {'real time' if a.speed == 1 else f'{a.speed}× real time'}"]
        title = a.title or data["title"]
        head, _, rest = title.partition(" · ")
        im = card(head, ([rest] if rest else []) + lines)
        for _ in range(int(a.fps * 3.5)):
            enc.stdin.write(im.tobytes())
        n = int((t1 - a.from_) / a.speed * a.fps)
        for i in range(n + 1):
            t = a.from_ + i * a.speed / a.fps
            await pg.evaluate(f"demo.seek({t})")
            await pg.evaluate("new Promise(r => requestAnimationFrame(() => setTimeout(() => requestAnimationFrame(r), 70)))")
            png = await pg.screenshot(type="png")
            enc.stdin.write(Image.open(io.BytesIO(png)).convert("RGB").resize((W, H)).tobytes())
            if i % (a.fps * 5) == 0:
                print(f"  {t:.1f} / {t1:.1f} s", file=sys.stderr, flush=True)
        await b.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("url")
    ap.add_argument("out")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--from", dest="from_", type=float, default=0.0)
    ap.add_argument("--to", type=float, default=None)
    ap.add_argument("--title", default=None)
    ap.add_argument("--chromium", default=None, help="a Chromium or headless-shell binary (default: Playwright's own)")
    a = ap.parse_args()
    enc = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(a.fps),
                            "-i", "-", "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
    asyncio.run(film(a, enc))
    enc.stdin.close()
    enc.wait()
    print(f"wrote {a.out}", file=sys.stderr)


if __name__ == "__main__":
    main()
