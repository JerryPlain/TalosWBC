"""Take the README film from the recordings of the demo page: an animated WebP, a still, and a portrait for the figures.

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
import threading
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from PIL import Image
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "docs" / "assets"
SCENES = 3
FLAGS = ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"]


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args) -> None:
        pass


@contextmanager
def studio():
    """The page with the scenes, open in a browser."""
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Quiet, directory=ROOT))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    with sync_playwright() as play:
        browser = play.chromium.launch(executable_path=os.environ.get("CHROMIUM"), args=FLAGS)
        page = browser.new_page(viewport={"width": 1200, "height": 700})
        page.on("pageerror", lambda error: print("page error:", error))
        page.goto(f"http://127.0.0.1:{server.server_port}/scripts/figures/film.html")
        page.wait_for_function("window.ready", timeout=60_000)
        yield page
        browser.close()
    server.shutdown()


def image(data: str) -> Image.Image:
    return Image.open(io.BytesIO(base64.b64decode(data)))


def take(job: tuple[int, int, int, int]) -> list[tuple[int, Image.Image]]:
    """Part ``part`` of ``parts`` of a scene."""
    scene, part, parts, fps = job
    with studio() as page:
        length = page.evaluate(f"open_scene({scene})")
        frames = np.array_split(np.arange(round(length * fps)), parts)[part]
        return [(int(i), image(page.evaluate(f"frame({i / fps})")).convert("RGB")) for i in frames]


def portrait() -> None:
    with studio() as page:
        call = "portrait('walks', 'turn', 1.42, [3.3, -3.9, 1.5], [0.1, 0, 0.85])"
        picture = image(page.evaluate(call))
    picture.crop(picture.getbbox()).save(ASSETS / "robot.png", optimize=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--quality", type=int, default=50)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--still", type=float, nargs=2, metavar=("SCENE", "SECOND"), help="only one frame, as film.png")
    args = parser.parse_args()
    ASSETS.mkdir(parents=True, exist_ok=True)
    if args.still:
        with studio() as page:
            page.evaluate(f"open_scene({int(args.still[0])})")
            image(page.evaluate(f"frame({args.still[1]})")).convert("RGB").save(ASSETS / "film.png", optimize=True)
        return
    parts = max(1, args.workers // SCENES)
    jobs = [(scene, part, parts, args.fps) for scene in range(SCENES) for part in range(parts)]
    with concurrent.futures.ProcessPoolExecutor(args.workers) as pool:
        portrait_done = pool.submit(portrait)
        frames = [frame for piece in pool.map(take, jobs) for _, frame in piece]
        portrait_done.result()
    file = ASSETS / "film.webp"
    frames[0].save(file, save_all=True, append_images=frames[1:], duration=round(1000 / args.fps), loop=0,
                   quality=args.quality, method=3)  # fmt: skip
    print(f"{file}: {len(frames) / args.fps:.1f} s, {file.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
