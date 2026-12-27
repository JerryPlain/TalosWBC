"""Take the README film from the recordings of the demo page: an animated WebP, a still, and a portrait for the figures.

``--clip FILE.mp4`` takes the same scenes without the captions, 1472 x 920 at 30 frames a second. This needs ffmpeg.

Needs a Chromium: ``playwright install chromium``, or name one in the environment variable CHROMIUM.
"""

from __future__ import annotations

import argparse
import base64
import concurrent.futures
import functools
import http.server
import io
import os
import shutil
import subprocess
import tempfile
import threading
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from PIL import Image
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "docs" / "assets"
FLAGS = ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"]


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args) -> None:
        pass


@contextmanager
def studio(plain: bool = False):
    """The page with the scenes, open in a browser."""
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Quiet, directory=ROOT))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    with sync_playwright() as play:
        browser = play.chromium.launch(executable_path=os.environ.get("CHROMIUM"), args=FLAGS)
        page = browser.new_page(viewport={"width": 1480, "height": 930})
        page.on("pageerror", lambda error: print("page error:", error))
        page.goto(f"http://127.0.0.1:{server.server_port}/scripts/figures/film.html{'?plain' if plain else ''}")
        page.wait_for_function("window.ready", timeout=60_000)
        yield page
        browser.close()
    server.shutdown()


def image(data: str) -> Image.Image:
    return Image.open(io.BytesIO(base64.b64decode(data)))


def take(job: tuple[int, int, int, int, bool]) -> list[tuple[int, Image.Image]]:
    """Part ``part`` of ``parts`` of a scene."""
    scene, part, parts, fps, plain = job
    with studio(plain) as page:
        count = page.evaluate(f"scenes({fps})[{scene}].frames")
        page.evaluate(f"open_scene({scene}, {fps})")
        frames = np.array_split(np.arange(count), parts)[part]
        return [(int(i), image(page.evaluate(f"frame({i}, {fps})")).convert("RGB")) for i in frames]


def portraits(shots: list[dict]) -> list[Image.Image]:
    """Moments of the recordings on a transparent ground; film.html says what a shot can ask for."""
    with studio() as page:
        return [image(page.evaluate("(shot) => portrait(shot)", shot)).convert("RGBA") for shot in shots]


def portrait() -> None:
    shot = {"file": "walks", "name": "turn", "t": 1.42, "position": [3.3, -3.9, 1.5], "target": [0.1, 0, 0.85]}
    (picture,) = portraits([shot | {"marks": False, "arrow": False}])
    picture.crop(picture.getbbox()).save(ASSETS / "robot.png", optimize=True)


def film(fps: int, workers: int, plain: bool = False) -> list[Image.Image]:
    with studio(plain) as page:
        work = np.array([s["frames"] * (2 + s["robots"]) for s in page.evaluate(f"scenes({fps})")])
    parts = np.maximum(1, np.round(workers * work / work.sum())).astype(int).tolist()
    jobs = [(scene, part, count, fps, plain) for scene, count in enumerate(parts) for part in range(count)]
    with concurrent.futures.ProcessPoolExecutor(workers) as pool:
        return [frame for piece in pool.map(take, jobs) for _, frame in piece]


def clip(file: Path, workers: int, fps: int = 30) -> None:
    ffmpeg = os.environ.get("FFMPEG") or shutil.which("ffmpeg")
    if ffmpeg is None:
        raise SystemExit("--clip needs ffmpeg; install it, or name one in the environment variable FFMPEG")
    with tempfile.TemporaryDirectory() as folder:
        for i, frame in enumerate(film(fps, workers, plain=True)):
            frame.save(f"{folder}/{i:04d}.png", compress_level=1)
        codec = ["-c:v", "libx264", "-crf", "20", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart"]
        command = [ffmpeg, "-y", "-loglevel", "error", "-framerate", str(fps), "-i", f"{folder}/%04d.png", *codec]
        subprocess.run([*command, str(file)], check=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--quality", type=int, default=34)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--still", type=int, nargs=2, metavar=("SCENE", "FRAME"), help="only one frame, as film.png")
    parser.add_argument("--clip", type=Path, metavar="FILE.mp4", help="the scenes without captions, as a video")
    args = parser.parse_args()
    if args.clip:
        clip(args.clip, args.workers)
        return
    ASSETS.mkdir(parents=True, exist_ok=True)
    if args.still:
        with studio() as page:
            page.evaluate(f"open_scene({args.still[0]}, {args.fps})")
            still = image(page.evaluate(f"frame({args.still[1]}, {args.fps})"))
            still.convert("RGB").save(ASSETS / "film.png", optimize=True)
        return
    portrait()
    frames = film(args.fps, args.workers)
    file = ASSETS / "film.webp"
    frames[0].save(file, save_all=True, append_images=frames[1:], duration=round(1000 / args.fps), loop=0,
                   quality=args.quality, method=4)  # fmt: skip
    print(f"{file}: {len(frames) / args.fps:.1f} s, {file.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
