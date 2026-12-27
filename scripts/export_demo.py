"""Everything the demo page needs, into docs/demo/data.

    python scripts/export_demo.py robot --menagerie path/to/mujoco_menagerie
    python scripts/export_demo.py pushes     # recordings of the standing robot: 12 directions, 10 forces, 3 strategies
                                             # and one robot that is pushed again and again
    python scripts/export_demo.py walks      # recordings of the walk, of the poses, and of the tour
    python scripts/export_demo.py shoves     # recordings of the walking robot: 12 directions, 7 forces, and what the
                                             # robot may do about its next step: nothing, move it, hurry it, both

The look of the robot comes from the TALOS model in MuJoCo Menagerie (Apache-2.0), its motion from this repository. The
links have the same names and frames in both, which the script checks.
"""

from __future__ import annotations

import os

os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
import gzip
import json
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pinocchio as pin

from taloswbc import experiments
from taloswbc.experiments import Push
from taloswbc.model import load_talos
from taloswbc.mpc import MPCConfig
from taloswbc.walk import WalkConfig

DATA = Path(__file__).resolve().parent.parent / "docs" / "demo" / "data"
COLOURS = {"white": "#e4e9ee", "black": "#2b323a", "orange": "#e8842c", None: "#8d99a5"}
SKIP = {"orbbec"}  # the camera: tiny, and a sixth of all triangles

STRATEGIES = {"ankle": ("ankle",), "hip": ("ankle", "hip"), "step": ("ankle", "hip", "step")}
ANGLES = list(range(0, 360, 30))
FORCES = [150, 200, 250, 300, 350, 400, 450, 500, 600, 700]
EVERY = 32  # milliseconds between two frames

SHOVES = [100, 150, 200, 250, 300, 350, 400]
REFLEXES = {"plan": (False, False), "move": (True, False), "hurry": (False, True), "both": (True, True)}


# --- the robot ---


def numbers(text: str | None, default) -> list[float]:
    return [float(x) for x in text.split()] if text else list(default)


def read_stl(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    count = int.from_bytes(raw[80:84], "little")
    kind = np.dtype([("normal", "<3f4"), ("corners", "<9f4"), ("extra", "<u2")])
    return np.frombuffer(raw, kind, count, 84)["corners"].reshape(-1, 3, 3).astype(float)


def smooth(triangles: np.ndarray, crease: float = 40.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vertices, normals and indices. Corners share a vertex unless the surface has an edge there."""
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    area = np.linalg.norm(normal, axis=1)
    triangles, normal, area = triangles[area > 1e-12], normal[area > 1e-12], area[area > 1e-12]
    unit = normal / area[:, None]
    corners = np.round(triangles.reshape(-1, 3), 5)
    _, place = np.unique(corners, axis=0, return_inverse=True)
    place = place.ravel()
    face = np.repeat(np.arange(len(triangles)), 3)
    order = np.argsort(place, kind="stable")
    result = np.empty_like(corners)
    for group in np.split(order, np.flatnonzero(np.diff(place[order])) + 1):
        faces = face[group]
        near = unit[faces] @ unit[faces].T > np.cos(np.radians(crease))
        result[group] = near @ normal[faces]
    result /= np.linalg.norm(result, axis=1, keepdims=True)
    key = np.hstack([corners, np.round(result, 2)])
    _, first, index = np.unique(key, axis=0, return_index=True, return_inverse=True)
    return corners[first], result[first], index.ravel()


def export_robot(menagerie: Path) -> None:
    folder = menagerie / "pal_talos"
    root = ET.parse(folder / "talos.xml").getroot()
    files = {m.get("name") or Path(m.get("file")).stem: m for m in root.iter("mesh") if m.get("file")}
    blob, meshes, links = bytearray(), {}, []

    def put(array: np.ndarray) -> int:
        blob.extend(b"\0" * (-len(blob) % 4))
        blob.extend(array.tobytes())
        return len(blob) - len(array.tobytes())

    def add_mesh(name: str) -> str:
        file = files[name].get("file")
        if file not in meshes:
            vertices, normals, index = smooth(read_stl(folder / "assets" / file))
            origin = (vertices.min(0) + vertices.max(0)) / 2
            scale = float(np.abs(vertices - origin).max())
            wide = len(vertices) > 65535
            meshes[file] = {
                "n": len(vertices),
                "f": len(index) // 3,
                "o": origin.tolist(),
                "s": scale,
                "p": put(np.round((vertices - origin) / scale * 32767).astype("<i2")),
                "k": put(np.round(normals * 127).astype("i1")),
                "w": 4 if wide else 2,
                "i": put(index.astype("<u4" if wide else "<u2")),
            }
        return file

    def walk(body, parent: int) -> None:
        joint = body.find("joint")
        w, x, y, z = numbers(body.get("quat"), (1, 0, 0, 0))
        quat = np.array([x, y, z, w]) / np.linalg.norm([x, y, z, w])
        link = {"name": body.get("name"), "parent": parent, "quat": quat.tolist(), "geoms": []}
        link["pos"] = numbers(body.get("pos"), (0, 0, 0)) if parent >= 0 else [0, 0, 0]
        if joint is not None and "gripper" not in joint.get("name"):
            link |= {"joint": joint.get("name"), "axis": numbers(joint.get("axis"), (0, 0, 1))}
        for geom in body.findall("geom"):
            name = geom.get("mesh")
            if geom.get("class") != "visual" or name is None or name in SKIP:
                continue
            mirrored = numbers(files[name].get("scale"), (1, 1, 1))[1] < 0
            link["geoms"].append({
                "mesh": add_mesh(name), "mirror": mirrored, "colour": COLOURS[geom.get("material")],
                "pos": numbers(geom.get("pos"), (0, 0, 0)),
            })  # fmt: skip
        links.append(link)
        me = len(links) - 1
        for child in body.findall("body"):
            walk(child, me)

    walk(root.find("worldbody/body"), -1)
    model, names = load_talos().model, load_talos().joint_names
    for link in links:
        if "joint" in link:
            link["q"] = names.index(link["joint"])
            # the forearms differ by 5 mm; the simulated robot counts
            link["pos"] = model.jointPlacements[model.getJointId(link["joint"])].translation.tolist()
    check_links(links)
    DATA.mkdir(parents=True, exist_ok=True)
    packed = gzip.compress(bytes(blob), 9, mtime=0)
    (DATA / "talos.bin.gz").write_bytes(packed)
    (DATA / "talos.json").write_text(json.dumps({"meshes": meshes, "links": links}, separators=(",", ":")))
    print(f"robot: {len(links)} links, {sum(m['f'] for m in meshes.values())} triangles, {len(packed) / 1e6:.2f} MB")


def check_links(links: list[dict]) -> None:
    """Put both models in the same random posture: every link has to be at the same place."""
    talos = load_talos()
    q = talos.q_home.copy()
    q[7:] += np.random.default_rng(0).normal(0, 0.3, len(q) - 7)
    data = talos.model.createData()
    pin.framesForwardKinematics(talos.model, data, q)
    placed, worst = [], 0.0
    for link in links:
        turn = pin.exp3(np.array(link["axis"]) * q[7 + link["q"]]) if "q" in link else np.eye(3)
        local = pin.SE3(pin.Quaternion(np.array(link["quat"])).matrix() @ turn, np.array(link["pos"]))
        base = pin.XYZQUATToSE3(q[:7]) if link["parent"] < 0 else placed[link["parent"]]
        placed.append(base * local)
        if talos.model.existFrame(link["name"]) and "gripper" not in link["name"]:
            other = data.oMf[talos.model.getFrameId(link["name"])]
            worst = max(worst, np.abs(placed[-1].homogeneous - other.homogeneous).max())
    assert worst < 1e-4, f"the two models of TALOS differ by {worst}"
    print(f"robot: link frames agree within {worst:.1e}")


# --- recordings ---


HELD = ("ahead", "hand_busy")  # what jumps: the page must not blend two frames of these


def pack(runs: list[tuple[dict, object]], file: str) -> None:
    """All runs in one file: 16-bit numbers, one row per frame, scaled per column."""
    blob, index = bytearray(), []
    for meta, run in runs:
        names = meta.pop("only", None) or ("q", "com", "dcm", "zmp", "load", *meta.pop("more", ()))
        columns = {k: run[k].reshape(len(run["t"]), -1) for k in names}
        table = np.nan_to_num(np.hstack(list(columns.values())))
        low, span = table.min(0), np.maximum(np.ptp(table, axis=0), 1e-6)
        rows = np.round((table - low) / span * 65535).astype("<u2")
        rows[:, 7:] &= meta.pop("mask", 0xFFFF)  # joints with fewer bits: nobody sees it, and it compresses better
        index.append(meta | {
            "at": len(blob), "frames": len(table), "fell": run.fell,
            "low": np.round(low, 5).tolist(), "span": np.round(span, 6).tolist(),
            "columns": {k: v.shape[1] for k, v in columns.items()},
        })  # fmt: skip
        blob.extend(rows.T.tobytes())  # column by column: this compresses better
    packed = gzip.compress(bytes(blob), 9, mtime=0)
    (DATA / f"{file}.bin.gz").write_bytes(packed)
    (DATA / f"{file}.json").write_text(json.dumps({"dt": EVERY / 1000, "runs": index}, separators=(",", ":")))
    print(f"{file}: {len(runs)} runs, {len(packed) / 1e6:.2f} MB")


def record_push(job):
    name, angle, force = job
    run = experiments.stand(Push(force, angle, at=0.2), STRATEGIES[name], 4.4, every=EVERY, after_fall=1.0)
    return {"angle": angle, "force": force}, run


def record_walk(job):
    name, options = job
    run = experiments.walking(every=EVERY, after_fall=1.2, **options)
    push = options.get("push")
    meta = {"name": name, "more": ("footsteps", "preview")}
    meta["feet"] = [[f.side == "left", *np.round(f.position, 4).tolist(), round(f.yaw, 4)] for f in run.footsteps]
    if push:
        meta["push"] = {"force": push.force, "angle": push.angle, "at": push.at}
    return meta, run


def record_shove(job):
    """A push in mid-stride, from a second before it to four and a half seconds after it."""
    name, angle, force = job
    move, hurry = REFLEXES[name]
    options = {"mpc": MPCConfig(move_steps=move), "config": WalkConfig(hurry=hurry)}
    meta, run = record_walk(("", {"push": Push(force, angle, at=1.95), "steps": 11, **options}))
    keep = (run["t"] > 0.94) & (run["t"] < 6.46)
    meta["push"]["at"] = round(meta["push"]["at"] - float(run["t"][keep][0]), 3)
    run.log = {k: v[keep] for k, v in run.log.items()}
    run.log["footsteps"] = np.round(run["footsteps"], 3)
    return {"angle": angle, "force": force, "only": ("q", "footsteps"), "mask": 0xFFF0} | {
        k: meta[k] for k in ("feet", "push")
    }, run


def record_pilot(name: str):
    """One of the runs with a pilot, together with the footprints it leaves: when, where, which way."""
    make = {"tour": experiments.tour, "one-leg": experiments.one_leg, "squat": experiments.squat}
    run = (make | {"barrage": experiments.barrage})[name](every=EVERY)
    run.log["ahead"][:, :, 0] = np.isfinite(run["ahead"][:, :, 0])
    pushed = np.any(run["push"], axis=1)
    push = np.flatnonzero(pushed & ~np.append(False, pushed[:-1]))
    meta = {"name": name, "more": ("hand", "hand_busy", "ahead", "preview"), "held": HELD, "prints": prints(run)}
    if len(push):
        meta["push"] = shove(run, push[0])
    if len(push) > 1:
        meta["pushes"] = [shove(run, k) for k in push]
    return meta, run


def shove(run, k: int) -> dict:
    x, y, _ = run["push"][k]
    at = round(float(run["t"][k]), 3)
    return {"force": round(float(np.hypot(x, y))), "angle": float(np.degrees(np.arctan2(y, x))), "at": at}


def prints(run) -> list[list[float]]:
    found = []
    for k in range(1, len(run["t"])):
        for side in range(2):
            if run["swing"][k - 1, side] and not run["swing"][k, side]:
                x, y, _ = run["foot"][k, side]
                found.append([float(run["t"][k]), x, y, run["yaw"][k, side]])
    return np.round(found, 4).tolist()


def export_pushes(pool) -> None:
    for name in STRATEGIES:
        jobs = [(name, a, f) for a in ANGLES for f in FORCES]
        pack(list(pool.map(record_push, jobs)), f"push-{name}")
    pack([record_pilot("barrage")], "barrage")


def export_shoves(pool) -> None:
    for name in REFLEXES:
        jobs = [(name, a, f) for a in ANGLES for f in SHOVES]
        pack(list(pool.map(record_shove, jobs)), f"walk-{name}")


def export_walks(pool) -> None:
    jobs = [("turn", {"steps": 22, "length": 0.3, "turn": 14.0})]
    walks, pilots = pool.map(record_walk, jobs), pool.map(record_pilot, ["tour", "one-leg", "squat"])
    pack(list(walks), "walks")
    tour, *poses = pilots
    pack(poses, "poses")
    pack([tour], "tour")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", nargs="+", choices=["robot", "pushes", "walks", "shoves"])
    parser.add_argument("--menagerie", type=Path, help="a clone of github.com/google-deepmind/mujoco_menagerie")
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    args = parser.parse_args()
    if "robot" in args.what:
        if args.menagerie is None:
            parser.error("robot needs --menagerie")
        export_robot(args.menagerie)
    with ProcessPoolExecutor(args.jobs) as pool:
        if "pushes" in args.what:
            export_pushes(pool)
        if "walks" in args.what:
            export_walks(pool)
        if "shoves" in args.what:
            export_shoves(pool)


if __name__ == "__main__":
    main()
