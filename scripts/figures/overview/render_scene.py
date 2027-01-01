"""Render the robots of the overview figure in soft light, on a transparent ground; needs a browser.

python scripts/figures/overview/render_scene.py             # everything, one picture after the other
python scripts/figures/overview/render_scene.py scene030    # only this one: the run 0.3 s after the push
python scripts/figures/overview/render_scene.py compose     # lay the three robots of the scene over each other
"""

from __future__ import annotations

import base64
import io
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

# the camera of the scene; the page keeps it within 6 m of what it looks at
EYE, AIM, FOV, SIZE = (2.972, -5.007, 2.987), (1.42, 0.30, 0.68), 20.0, (2000, 1500)
BOX = (40, 20, 1800, 1440)  # the part of the scene that the figure shows, in pixels
SCENE = {"position": EYE, "target": AIM, "fov": FOV, "width": SIZE[0], "height": SIZE[1], "shadow": 2.4}
SIDE = {"position": [1.6, -6.4, 1.5], "target": [0.12, 0, 0.8], "fov": 20, "width": 900, "height": 900, "rays": 72}
STANDING = {  # recordings of the demo page in which the robot does not fall
    "ankle": {"file": "push-ankle", "pick": {"angle": 0, "force": 200}, "t": 1.0},
    "hip": {"file": "push-hip", "pick": {"angle": 0, "force": 250}, "t": 0.6},
    "step": {"file": "push-step", "pick": {"angle": 0, "force": 500}, "t": 0.5},
}
WALKING = ("scenefall", "scene030", "scene240")  # from the back to the front
RED = np.array([0.80, 0.30, 0.34])


def project(points) -> np.ndarray:
    """Points in the room, in metres -> pixels of the scene."""
    eye, aim = np.array(EYE), np.array(AIM)
    forward = (aim - eye) / np.linalg.norm(aim - eye)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    d = np.asarray(points, float) - eye
    scale = SIZE[1] / 2 / np.tan(np.radians(FOV / 2)) / (d @ forward)
    return np.stack([SIZE[0] / 2 + scale * (d @ right), SIZE[1] / 2 - scale * (d @ up)], -1)


def crop_with_shadow(picture: Image.Image) -> Image.Image:
    """Cut a standing robot out, and let its shadow end softly before the edge."""
    left, top, right, low = picture.getchannel("A").point(lambda a: 255 if a > 250 else 0).getbbox()
    room = (low - top) // 7
    box = (max(0, left - room), top, min(picture.width, right + room), min(picture.height, low + room // 2))
    picture = picture.crop(box)
    a = np.asarray(picture.getchannel("A")).astype(float)
    y, x = np.mgrid[: a.shape[0], : a.shape[1]]
    near = np.minimum.reduce([x, a.shape[1] - 1 - x, 2 * (a.shape[0] - 1 - y)]) / room
    soft = np.clip(a - 9, 0, None) * 1.05 * np.clip(near, 0, 1) ** 1.5
    picture.putalpha(Image.fromarray(np.where(a > 250, a, np.minimum(soft, 255)).astype(np.uint8)))
    return picture


def blur(values: np.ndarray) -> np.ndarray:
    picture = Image.fromarray((values * 255).clip(0, 255).astype(np.uint8))
    return np.asarray(picture.filter(ImageFilter.GaussianBlur(0.9))).astype(float) / 255


def layer(name: str) -> tuple[np.ndarray, np.ndarray]:
    """Colour and opacity of one robot of the scene. The one that falls is tinted red and half transparent."""
    a = np.asarray(Image.open(HERE / f"pictures/raw_{name}.png")).astype(float) / 255
    colour, alpha, falls = a[..., :3], a[..., 3:], name == "scenefall"
    alpha = np.where(alpha > 250 / 255, alpha, np.clip(alpha - 9 / 255, 0, None))
    body = alpha > 0.98
    if falls:
        grey = colour.mean(-1, keepdims=True)
        colour = np.where(body, 0.38 * (0.35 + 0.65 * grey) + 0.62 * RED * (0.55 + 0.6 * grey), colour)
    y, x = np.mgrid[: a.shape[0], : a.shape[1]]
    rows, columns = np.nonzero(body[..., 0])
    low = rows.max()
    feet = columns[rows > low - 60].mean()  # the shadow fades with the distance from the feet
    near = np.exp(-(((x - feet) / 330) ** 2) - (((y - low + 40) / 170) ** 2))
    near = (near * np.clip(np.minimum(x - BOX[0], BOX[2] - x) / 160, 0, 1))[..., None]
    edge = blur(body[..., 0].astype(float))[..., None]  # smooth outlines
    inside = blur(np.where(body, colour, 0)) / np.maximum(edge, 1e-3)
    colour = np.where(~body & (edge > 0.02), inside, colour).clip(0, 1)
    return colour, edge * (0.62 if falls else 1) + (1 - edge) * alpha * near * (0.45 if falls else 0.75)


def compose() -> None:
    out, cover = 0, 0
    for name in WALKING:
        colour, alpha = layer(name)
        total = alpha + cover * (1 - alpha)
        out = (colour * alpha + out * cover * (1 - alpha)) / np.maximum(total, 1e-6)
        cover = total
    picture = Image.fromarray((np.concatenate([out, cover], -1) * 255).round().astype(np.uint8)).crop(BOX)
    picture.save(HERE / "pictures/scene.png")


def main() -> None:
    names = sys.argv[1:] or [*WALKING, *STANDING, "compose"]
    if set(names) - {"compose"}:
        from render_film import studio

        with studio() as page:
            for name in names:
                if name == "compose":
                    continue
                if name in STANDING:
                    shot = SIDE | STANDING[name]
                else:
                    shot = SCENE | {"q": json.loads((HERE / "push.json").read_text())["robots"][name]["q"]}
                data = page.evaluate((HERE / "portrait.js").read_text(), shot)
                picture = Image.open(io.BytesIO(base64.b64decode(data))).convert("RGBA")
                if name in STANDING:
                    crop_with_shadow(picture).save(HERE / f"pictures/{name}.png")
                else:
                    picture.save(HERE / f"pictures/raw_{name}.png")
    if "compose" in names:
        compose()


if __name__ == "__main__":
    main()
