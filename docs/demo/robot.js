// The simulated robot, played back: its look, one recorded run, and the marks on the floor that
// show what the controller sees. The files come from scripts/export_demo.py.
import * as THREE from "three";
import { bytes, unpackMesh } from "./stage.js";

const DATA = new URL("./data/", import.meta.url);
const SOLE = { front: 0.1, back: 0.1, half: 0.06, height: 0.107 }; // as in src/taloswbc/model.py
const CORNERS = [
  [SOLE.front, SOLE.half],
  [-SOLE.back, SOLE.half],
  [-SOLE.back, -SOLE.half],
  [SOLE.front, -SOLE.half],
];
export const OURS = "#6fabec";
export const OTHER = "#f08394";
export const GOLD = "#ecba55";

export const json = async (file) => (await fetch(new URL(file, DATA))).json();

export async function loadLook() {
  const [look, buffer] = await Promise.all([json("talos.json"), bytes(new URL("talos.bin.gz", DATA))]);
  look.geometry = Object.fromEntries(Object.entries(look.meshes).map(([name, m]) => [name, unpackMesh(buffer, m)]));
  return look;
}

/** The runs in a file of recordings. */
export async function loadRuns(name) {
  const [index, buffer] = await Promise.all([json(`${name}.json`), bytes(new URL(`${name}.bin.gz`, DATA))]);
  return index.runs.map((meta) => new Recording(meta, buffer, index.dt));
}

/** One run: 16-bit numbers, stored column by column. `state(t)` gives everything at that second, between two frames too. */
export class Recording {
  constructor(meta, buffer, dt) {
    Object.assign(this, meta, { dt, duration: (meta.frames - 1) * dt });
    this.width = meta.low.length;
    this.table = new Uint16Array(buffer, meta.at, meta.frames * this.width);
    this.row = new Float32Array(this.width);
    this.view = {};
    this.jumps = new Uint8Array(this.width);
    let from = 0;
    for (const [name, n] of Object.entries(meta.columns)) {
      this.view[name] = this.row.subarray(from, from + n);
      if (meta.held?.includes(name)) this.jumps.fill(1, from, from + n);
      from += n;
    }
    this.push ??= meta.force ? { force: meta.force, angle: meta.angle, at: 0.2 } : null;
  }
  /** The push that is about to come at that second, or the last one there was. */
  pushAt(t) {
    return this.pushes?.findLast((p) => p.at <= t + 0.15) ?? this.push;
  }
  state(t) {
    const x = Math.min(this.frames - 1.001, Math.max(0, t / this.dt));
    const i = Math.floor(x);
    const { table, row, low, span, frames } = this;
    // a quaternion and its negative are the same turn: go the short way
    let same = 0;
    const value = (c, k) => low[c] + (table[c * frames + k] / 65535) * span[c];
    for (let c = 3; c < 7; c++) same += value(c, i) * value(c, i + 1);
    for (let c = 0; c < this.width; c++) {
      const a = value(c, i);
      const b = value(c, i + 1) * (c > 2 && c < 7 && same < 0 ? -1 : 1);
      row[c] = this.jumps[c] ? a : a + (b - a) * (x - i);
    }
    return this.view;
  }
}

/** TALOS, link by link. `accent` recolours its orange covers. */
export class Robot {
  constructor(look, parent, accent = null) {
    this.root = new THREE.Group();
    parent.add(this.root);
    const paint = {};
    const material = (colour, mirror) =>
      (paint[colour + mirror] ??= new THREE.MeshStandardMaterial({
        color: accent && colour === "#e8842c" ? accent : colour,
        roughness: colour === "#2b323a" ? 0.55 : 0.42,
        metalness: colour === "#8d99a5" ? 0.5 : 0.08,
        side: mirror ? THREE.BackSide : THREE.FrontSide,
      }));
    this.links = look.links.map((link) => {
      const group = new THREE.Group();
      group.position.fromArray(link.pos);
      group.quaternion.fromArray(link.quat);
      for (const g of link.geoms) {
        const mesh = new THREE.Mesh(look.geometry[g.mesh], material(g.colour, false));
        mesh.position.fromArray(g.pos);
        if (g.mirror) mesh.scale.y = -1; // three.js turns the faces round by itself
        mesh.castShadow = mesh.receiveShadow = true;
        group.add(mesh);
      }
      return { ...link, group, still: group.quaternion.clone(), axis: link.axis && new THREE.Vector3(...link.axis) };
    });
    for (const link of this.links) (link.parent < 0 ? this.root : this.links[link.parent].group).add(link.group);
    const named = (name) => this.links.find((l) => l.name === name).group;
    this.feet = [named("leg_left_6_link"), named("leg_right_6_link")];
    this.chest = named("torso_2_link");
    this.turn = new THREE.Quaternion();
  }
  pose(q) {
    this.root.position.set(q[0], q[1], q[2]);
    this.root.quaternion.set(q[3], q[4], q[5], q[6]).normalize();
    for (const link of this.links)
      if (link.axis) link.group.quaternion.copy(link.still).multiply(this.turn.setFromAxisAngle(link.axis, q[7 + link.q]));
    this.root.updateWorldMatrix(true, true);
  }
}

const flat = (colour, opacity = 1) => new THREE.MeshBasicMaterial({ color: colour, transparent: true, opacity, depthWrite: false, side: THREE.DoubleSide, toneMapped: false });

/** Points in the plane, counter-clockwise around them. */
function hull(points) {
  const p = [...points].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const half = (list) => {
    const out = [];
    for (const c of list) {
      while (out.length > 1) {
        const [a, b] = out.slice(-2);
        if ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 1e-9) break;
        out.pop();
      }
      out.push(c);
    }
    return out.slice(0, -1);
  };
  return p.length < 3 ? p : [...half(p), ...half(p.reverse())];
}

/** What the controller looks at: the area the soles span, where the robot is falling to, and where the floor holds it. */
export class Marks {
  constructor(parent) {
    this.area = new THREE.Mesh(new THREE.BufferGeometry(), flat("#ffffff", 0.13));
    this.edge = new THREE.LineLoop(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: "#ffffff", transparent: true, opacity: 0.75 }));
    this.dcm = new THREE.Group();
    this.dcm.add(new THREE.Mesh(new THREE.CircleGeometry(0.024, 40), flat(GOLD)), new THREE.Mesh(new THREE.RingGeometry(0.038, 0.047, 48), flat(GOLD)));
    this.zmp = new THREE.Mesh(new THREE.CircleGeometry(0.022, 40), flat(OURS));
    // the robot stands on them: draw them through its feet
    [this.area, this.edge, this.zmp, ...this.dcm.children].forEach((o, i) => ((o.renderOrder = 5 + i), (o.material.depthTest = false)));
    this.group = new THREE.Group();
    this.group.add(this.area, this.edge, this.dcm, this.zmp);
    this.group.position.z = 0.003;
    parent.add(this.group);
  }
  show(state, robot, origin) {
    const points = [];
    const p = new THREE.Vector3();
    robot.feet.forEach((foot, k) => {
      if (state.load[k] < 25) return;
      for (const [x, y] of CORNERS) {
        p.set(x, y, -SOLE.height).applyMatrix4(foot.matrixWorld);
        points.push([p.x - origin.x, p.y - origin.y]);
      }
    });
    const down = points.length < 3 || state.com[2] < 0.6;
    this.group.visible = !down;
    if (down) return;
    const outline = hull(points).map(([x, y]) => new THREE.Vector2(x, y));
    for (const o of [this.area, this.edge]) o.geometry.dispose();
    this.area.geometry = new THREE.ShapeGeometry(new THREE.Shape(outline));
    this.edge.geometry = new THREE.BufferGeometry().setFromPoints(outline);
    this.dcm.position.set(state.dcm[0], state.dcm[1], 0);
    this.zmp.position.set(state.zmp[0], state.zmp[1], 0);
  }
}

const soleShape = () => {
  const sole = new THREE.Shape();
  const [a, b, r] = [SOLE.front, SOLE.half, 0.025];
  sole.moveTo(-a + r, -b).lineTo(a - r, -b).quadraticCurveTo(a, -b, a, -b + r).lineTo(a, b - r).quadraticCurveTo(a, b, a - r, b);
  sole.lineTo(-a + r, b).quadraticCurveTo(-a, b, -a, b - r).lineTo(-a, -b + r).quadraticCurveTo(-a, -b, -a + r, -b);
  return sole;
};

/** A line on the floor, one centimetre wide or so: `points` is a list of [x, y]. */
class Ribbon {
  constructor(parent, count, width, material) {
    this.width = width;
    this.mesh = new THREE.Mesh(new THREE.BufferGeometry(), material);
    this.mesh.geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6 * count), 3));
    this.mesh.geometry.setIndex(Array.from({ length: count - 1 }, (_, i) => [2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 2, 2 * i + 1, 2 * i + 3]).flat());
    this.mesh.frustumCulled = false;
    parent.add(this.mesh);
  }
  set(points) {
    const at = this.mesh.geometry.attributes.position;
    points.forEach(([x, y], i) => {
      const [a, b] = [points[Math.max(0, i - 1)], points[Math.min(points.length - 1, i + 1)]];
      const [dx, dy] = [b[0] - a[0], b[1] - a[1]];
      const k = this.width / 2 / (Math.hypot(dx, dy) || 1);
      at.setXYZ(2 * i, x - dy * k, y + dx * k, 0);
      at.setXYZ(2 * i + 1, x + dy * k, y - dx * k, 0);
    });
    at.needsUpdate = true;
    this.mesh.geometry.setDrawRange(0, Math.max(0, 6 * (points.length - 1)));
  }
}

/** For a run in which the footsteps are planned on the way: the next ones, the path to them, and the prints behind. */
export class Way {
  constructor(parent, recording, colour) {
    this.recording = recording;
    this.group = new THREE.Group();
    this.group.position.z = 0.0015;
    parent.add(this.group);
    const plate = new THREE.ShapeGeometry(soleShape());
    const outline = new THREE.BufferGeometry().setFromPoints(soleShape().getPoints(6));
    this.next = Array.from({ length: recording.columns.ahead / 4 }, () => {
      const step = new THREE.Group();
      step.add(new THREE.Mesh(plate, flat(colour, 0.4)), new THREE.LineLoop(outline, new THREE.LineBasicMaterial({ color: colour, transparent: true })));
      this.group.add(step);
      return step;
    });
    this.prints = recording.prints.map(([at, x, y, yaw]) => {
      const print = new THREE.Mesh(plate, flat("#ffffff", 0));
      print.position.set(x, y, 0);
      print.rotation.z = yaw;
      this.group.add(print);
      return { at, print };
    });
    this.path = new Ribbon(this.group, recording.columns.preview / 2, 0.018, flat(GOLD, 0.95));
    this.path.mesh.position.z = 0.002;
  }
  show(state, t) {
    const walking = state.ahead[0] > 0.5;
    this.next.forEach((step, j) => {
      const [there, x, y, yaw] = state.ahead.subarray(4 * j, 4 * j + 4);
      step.visible = walking && there > 0.5 && j > 1; // the first two are under the robot
      step.position.set(x, y, 0);
      step.rotation.z = yaw;
      step.children[0].material.opacity = 0.42 - 0.07 * (j - 2);
      step.children[1].material.opacity = 0.9 - 0.15 * (j - 2);
    });
    for (const { at, print } of this.prints) {
      const age = t - at;
      print.material.opacity = age < 0 ? 0 : 0.2 * Math.max(0, 1 - age / 7);
      print.visible = print.material.opacity > 0.004;
    }
    const points = [];
    for (let n = 0; walking && n < state.preview.length; n += 2) points.push([state.preview[n], state.preview[n + 1]]);
    this.path.set(points);
  }
  dispose() {
    this.group.removeFromParent();
    this.group.traverse((o) => (o.geometry?.dispose(), o.material?.dispose()));
  }
}

/** What a hand has drawn in the air in the last seconds. */
export class Trail {
  constructor(parent, recording, { hand = 1, seconds = 2.45, colour = GOLD } = {}) {
    Object.assign(this, { recording, hand, seconds });
    this.colour = new THREE.Color(colour);
    this.mesh = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, toneMapped: false, depthWrite: false }));
    this.mesh.frustumCulled = false;
    parent.add(this.mesh);
  }
  show(t) {
    const points = [];
    for (let s = Math.max(0, t - this.seconds); s <= t + 1e-6; s += 0.032) {
      const { hand, hand_busy } = this.recording.state(s);
      if (hand_busy[this.hand] < 0.5) points.length = 0;
      else points.push(new THREE.Vector3().fromArray(hand, 3 * this.hand));
    }
    this.recording.state(t);
    this.mesh.visible = points.length > 3;
    if (!this.mesh.visible) return;
    this.mesh.geometry.dispose();
    const [along, around] = [2 * points.length, 8];
    const tube = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points), along, 0.0085, around);
    const colours = new Float32Array(4 * (along + 1) * (around + 1));
    for (let i = 0, k = 0; i <= along; i++)
      for (let j = 0; j <= around; j++, k += 4) {
        this.colour.toArray(colours, k);
        colours[k + 3] = Math.min(1, (1.6 * i) / along) * Math.min(1, points.length / 12);
      }
    tube.setAttribute("color", new THREE.BufferAttribute(colours, 4));
    this.mesh.geometry = tube;
  }
  dispose() {
    this.mesh.removeFromParent();
    this.mesh.geometry.dispose();
  }
}

/** The footsteps of a walk and, ahead of the robot, the path the controller plans over the next 1.5 s. */
export class Track {
  constructor(parent, recording, colour) {
    this.recording = recording;
    this.colour = new THREE.Color(colour);
    this.group = new THREE.Group();
    this.group.position.z = 0.0015;
    parent.add(this.group);
    const outline = new THREE.BufferGeometry().setFromPoints(soleShape().getPoints(6));
    const plate = new THREE.ShapeGeometry(soleShape());
    this.steps = recording.feet.map(([, x, y, yaw]) => {
      const planned = new THREE.LineLoop(outline, new THREE.LineBasicMaterial({ color: "#ffffff", transparent: true, opacity: 0.34 }));
      const now = new THREE.Mesh(plate, flat(colour, 0));
      for (const o of [planned, now]) {
        o.position.set(x, y, 0);
        o.rotation.z = yaw;
        this.group.add(o);
      }
      return { x, y, now };
    });
    if (!recording.columns.preview) return;
    this.path = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: GOLD, transparent: true, opacity: 0.95 }));
    this.path.geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * (recording.columns.preview / 2)), 3));
    this.path.frustumCulled = false;
    this.group.add(this.path);
  }
  show(state) {
    this.steps.forEach((s, j) => {
      const x = state.footsteps[2 * j];
      const y = state.footsteps[2 * j + 1];
      s.now.position.set(x, y, 0);
      const moved = Math.hypot(x - s.x, y - s.y); // a centimetre or two is the ordinary correction of every step
      s.now.material.opacity = 0.12 + 0.6 * Math.min(1, Math.max(0, (moved - 0.02) / 0.05));
    });
    if (!this.path) return;
    const p = this.path.geometry.attributes.position;
    let n = 0; // a plan that cannot hold runs off to nowhere: draw its first metre
    for (; n < p.count; n++) {
      const [x, y] = [state.preview[2 * n], state.preview[2 * n + 1]];
      if (Math.hypot(x - state.dcm[0], y - state.dcm[1]) > 1) break;
      p.setXYZ(n, x, y, 0.002);
    }
    this.path.geometry.setDrawRange(0, n);
    p.needsUpdate = true;
    this.path.visible = state.com[2] > 0.7;
  }
  dispose() {
    this.group.removeFromParent();
    this.group.traverse((o) => (o.geometry?.dispose(), o.material?.dispose()));
  }
}

/** The arrow of a push. It ends at the chest and is as long as the push is strong. */
export class Arrow {
  constructor(parent, colour = "#ffffff") {
    const material = new THREE.MeshStandardMaterial({ color: colour, emissive: colour, emissiveIntensity: 0.35, roughness: 0.5, transparent: true });
    this.material = material;
    this.group = new THREE.Group();
    this.shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.021, 0.021, 1, 24).rotateZ(-Math.PI / 2).translate(-0.5, 0, 0), material);
    this.head = new THREE.Mesh(new THREE.ConeGeometry(0.06, 0.14, 32).rotateZ(-Math.PI / 2).translate(-0.065, 0, 0), material);
    this.shaft.position.x = -0.12;
    this.group.add(this.shaft, this.head);
    parent.add(this.group);
  }
  /** Comes in 0.15 s before the push and fades after it. */
  show(push, t, chest, offset) {
    const s = push ? t - push.at : 9;
    const seen = s < 0 ? 1 + s / 0.15 : 1 - Math.max(0, s - 0.35) / 0.3;
    this.group.visible = seen > 0.01 && seen <= 1.001;
    if (!this.group.visible) return;
    const a = (push.angle * Math.PI) / 180;
    if (s <= 0.1 || !this.held) (this.held ??= new THREE.Vector3()).setFromMatrixPosition(chest.matrixWorld).sub(offset);
    const gap = 0.24 + 0.25 * Math.max(0, -s);
    this.group.position.set(this.held.x - gap * Math.cos(a), this.held.y - gap * Math.sin(a), this.held.z + 0.12);
    this.group.rotation.set(0, 0, a);
    this.shaft.scale.x = 0.12 + push.force / 800;
    this.material.opacity = Math.min(1, seen * 1.4);
  }
}

/** A robot with its marks, playing recordings at its own place on the floor. */
export class Actor {
  constructor(look, scene, { x = 0, y = 0, accent = null, marks = true } = {}) {
    this.place = new THREE.Group();
    this.place.position.set(x, y, 0);
    scene.add(this.place);
    this.accent = accent;
    this.robot = new Robot(look, this.place, accent);
    this.marks = marks ? new Marks(this.place) : null;
    this.arrow = new Arrow(this.place);
    this.from = null;
  }
  /** Take up a recording. The robot glides from where it is to its first posture. */
  play(recording) {
    this.from = this.last ? Float32Array.from(this.last) : null;
    this.recording = recording;
    this.track?.dispose();
    this.trail?.dispose();
    const colour = this.accent ?? OURS;
    const { footsteps, ahead, hand } = recording.columns;
    this.track = footsteps ? new Track(this.place, recording, colour) : ahead ? new Way(this.place, recording, colour) : null;
    this.trail = hand ? new Trail(this.place, recording) : null;
  }
  /** `t` seconds into the recording; `blend` from 0, the posture before, to 1. */
  show(t, blend = 1) {
    const state = this.recording.state(t);
    const q = Float32Array.from(state.q);
    if (this.from && blend < 1) {
      const k = blend * blend * (3 - 2 * blend);
      const same = [3, 4, 5, 6].reduce((s, c) => s + q[c] * this.from[c], 0) < 0 ? -1 : 1;
      for (let c = 0; c < q.length; c++) q[c] = this.from[c] * (c > 2 && c < 7 ? same : 1) * (1 - k) + q[c] * k;
    }
    this.last = q;
    this.robot.pose(q);
    this.marks?.show(state, this.robot, this.place.position);
    this.track?.show(state, t);
    this.trail?.show(t);
    this.arrow.show(this.recording.pushAt(t), t, this.robot.chest, this.place.position);
    return state;
  }
}
