import * as THREE from "three";
import { createStage, fail, fit, reduced } from "./stage.js";
import { Actor, GOLD, OTHER, OURS, loadLook, loadRuns } from "./robot.js";

const $ = (id) => document.getElementById(id);
const NAMES = { ankle: "ankle", hip: "ankle + hip", step: "ankle + hip + step" };
const WAYS = [
  [0, "from behind"],
  [90, "from the right"],
  [180, "from the front"],
  [270, "from the left"],
];
const FORCES = [150, 200, 250, 300, 350, 400, 450, 500, 600, 700];
const MAX = 760; // [N] at the rim of the dial
const nearest = (list, x) => list.reduce((a, b) => (Math.abs(b - x) < Math.abs(a - x) ? b : a));
const pushedFrom = (angle) => WAYS.filter(([a]) => Math.abs(((angle - a + 540) % 360) - 180) <= 60).map(([, words]) => words).join(" and ").replace(" and from", " and");

const look = loadLook();
stand().catch((e) => fail($("stage"), e));
race().catch((e) => fail($("race"), e));

// ================================================================ act one: push it
async function stand() {
  const files = {};
  const runs = (name) => (files[name] ??= loadRuns(name));
  const limits = fetch(new URL("../data/results.json", import.meta.url)).then((r) => r.json());
  const [body, , strength] = await Promise.all([look, runs("poses"), limits]);

  const stage = createStage($("stage"), { position: [3.1, -3.5, 1.75], target: [0, 0, 0.86], fov: 31, distance: [2, 8], shadow: 2.4, light: [1.6, -1.9, 4.2] });
  const { scene, camera, controls, key } = stage;
  key.shadow.normalBias = 0.02; // the covers are made of many small faces
  const square = 0.5;
  const floor = stage.floor({ square, radius: 7 });
  const actor = new Actor(body, scene);

  const want = { strategy: "ankle", angle: 0, force: 250 };
  let t = 0;
  let glide = 1;
  let mine = false; // until the visitor takes over, a tour runs
  let ended = 0;
  let turn = 0;
  const TOUR = [
    ["poses", "one-leg"],
    ["ankle", 0, 250],
    ["hip", 0, 250],
    ["hip", 180, 500],
    ["step", 180, 500],
    ["walks", "turn"],
    ["step", 60, 450],
    ["poses", "squat"],
  ];

  async function play(file, pick) {
    const mark = (play.latest = Symbol());
    const run = (await runs(file)).find(pick);
    if (play.latest !== mark) return; // something else was chosen while this one was loading
    actor.play(run);
    t = ended = 0;
    glide = actor.from ? 0 : 1;
  }
  function shove() {
    say(null);
    document.querySelectorAll("#ways button").forEach((b) => b.classList.toggle("is-on", b.dataset.way === want.strategy));
    return play(`push-${want.strategy}`, (r) => r.angle === want.angle && r.force === want.force);
  }
  const FILES = { "one-leg": "poses", squat: "poses", turn: "walks", tour: "tour" };
  function act(name) {
    say(name);
    return play(FILES[name], (r) => r.name === name);
  }
  function say(name) {
    const words = {
      "one-leg": "Two squats on one foot, while the hand draws circles",
      squat: "Down 30 cm and up, upright all the way",
      turn: "22 steps round a bend, planned again 50 times a second",
      tour: "Everything in one go, from one controller",
    };
    say.now = name ? words[name] : `${want.force} N ${pushedFrom(want.angle)}, for a tenth of a second`;
    $("speed").textContent = say.now;
    document.querySelectorAll("#moves button").forEach((b) => b.classList.toggle("is-on", b.dataset.move === name));
  }
  const tour = () => {
    const [what, a, force] = TOUR[turn++ % TOUR.length];
    if (what === "walks" || what === "poses") return act(a);
    Object.assign(want, { strategy: what, angle: a, force });
    return shove();
  };
  const take = () => {
    mine = true;
    $("hint").classList.add("is-done");
  };
  await tour();
  ["push-ankle", "push-hip", "push-step", "walks"].reduce((p, f) => p.then(() => runs(f)), Promise.resolve());

  $("ways").addEventListener("click", (e) => {
    if (!e.target.dataset.way) return;
    take();
    want.strategy = e.target.dataset.way;
    shove();
  });
  $("moves").addEventListener("click", (e) => {
    if (!e.target.dataset.move) return;
    take();
    act(e.target.dataset.move);
  });

  // ---------------------------------------------------------------- the dial: which way and how hard
  const dial = $("dial");
  const ahead = () => Math.atan2(controls.target.y - camera.position.y, controls.target.x - camera.position.x); // up on the dial is away from the camera
  let held = null;
  const aim = (e) => {
    const box = dial.getBoundingClientRect();
    const x = e.clientX - box.left - box.width / 2;
    const y = box.top + box.height / 2 - e.clientY;
    const angle = ((Math.atan2(y, x) - Math.PI / 2 + ahead()) * 180) / Math.PI;
    held = {
      angle: (Math.round(angle / 30) * 30 + 720) % 360,
      force: nearest(FORCES, (Math.hypot(x, y) / (box.width / 2 - 3)) * MAX),
    };
  };
  dial.addEventListener("pointerdown", (e) => {
    dial.setPointerCapture(e.pointerId);
    take();
    aim(e);
  });
  dial.addEventListener("pointermove", (e) => held && aim(e));
  dial.addEventListener("pointerup", () => {
    if (!held) return;
    Object.assign(want, held);
    held = null;
    shove();
  });
  dial.addEventListener("pointercancel", () => (held = null));
  dial.addEventListener("keydown", (e) => {
    const step = { ArrowLeft: [30, 0], ArrowRight: [-30, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key];
    if (!step) return;
    e.preventDefault();
    take();
    want.angle = (want.angle + step[0] + 360) % 360;
    want.force = FORCES[Math.min(FORCES.length - 1, Math.max(0, FORCES.indexOf(want.force) + step[1]))];
    shove();
  });
  function drawDial() {
    const { ctx, w } = fit(dial);
    const c = w / 2;
    const R = c - 3;
    const base = ahead();
    const at = (angle, force) => {
      const a = (angle * Math.PI) / 180 - base + Math.PI / 2;
      return [c + (Math.cos(a) * R * force) / MAX, c - (Math.sin(a) * R * force) / MAX];
    };
    ctx.strokeStyle = "rgb(255 255 255 / 0.1)";
    for (const f of [200, 400, 600]) {
      ctx.beginPath();
      ctx.arc(c, c, (R * f) / MAX, 0, 7);
      ctx.stroke();
    }
    const { angles, force } = strength.standing;
    const colours = { ankle: OTHER, hip: GOLD, step: OURS };
    for (const [way, name] of Object.entries(NAMES)) {
      const on = way === want.strategy;
      ctx.beginPath();
      angles.forEach((a, i) => ctx[i ? "lineTo" : "moveTo"](...at(a, force[name][i])));
      ctx.closePath();
      ctx.lineJoin = "round";
      ctx.strokeStyle = colours[way];
      ctx.fillStyle = colours[way];
      ctx.globalAlpha = on ? 0.2 : 0;
      ctx.fill();
      ctx.globalAlpha = on ? 1 : 0.4;
      ctx.lineWidth = on ? 2 : 1.2;
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
    // the two feet, seen from above
    ctx.save();
    ctx.translate(c, c);
    ctx.rotate(base - Math.PI / 2);
    ctx.fillStyle = "rgb(255 255 255 / 0.7)";
    for (const y of [-7, 7]) {
      ctx.beginPath();
      ctx.roundRect(-8, y - 3.5, 16, 7, 3);
      ctx.fill();
    }
    ctx.restore();
    if (say.now && !document.querySelector("#moves .is-on")) {
      const p = held ?? want;
      const [x, y] = at(p.angle, p.force);
      const [x0, y0] = at(p.angle, 90);
      ctx.strokeStyle = ctx.fillStyle = "#fff";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x, y);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(x, y, held ? 9 : 7, 0, 7);
      ctx.fill();
    }
  }

  // ---------------------------------------------------------------- the loop
  controls.addEventListener("start", () => $("hint").classList.add("is-done"));
  const was = new THREE.Vector3(0, 0, 0.86);
  window.demo = { play: (w) => (take(), Object.assign(want, w), shove()), act: (n) => (take(), act(n)), seek: (x) => ((t = x), (glide = 1)), get t() { return t; } };
  stage.run((dt) => {
    if (glide < 1) glide = Math.min(1, glide + dt / 0.5);
    else t += dt;
    const run = actor.recording;
    const state = actor.show(t, glide);
    if (t >= run.duration) {
      if (!ended && run.force) $("speed").textContent = `${say.now}: ${run.fell ? "down" : "still standing"}`;
      ended += dt;
      if (!mine && ended > 1.1 && !reduced) tour();
    } else if (run.fell && state.com[2] < 0.45) $("speed").textContent = `${say.now}: down`;

    // the camera follows a robot that walks off
    const k = Math.min(1, dt * 2.2);
    const dx = (state.com[0] * (glide < 1 ? glide : 1) - was.x) * k;
    const dy = (state.com[1] * (glide < 1 ? glide : 1) - was.y) * k;
    was.x += dx;
    was.y += dy;
    for (const p of [controls.target, camera.position, key.position, key.target.position]) {
      p.x += dx;
      p.y += dy;
    }
    floor.position.x = Math.round(was.x / (2 * square)) * 2 * square;
    floor.position.y = Math.round(was.y / (2 * square)) * 2 * square;
    drawDial();
  });
}

// ================================================================ act two: the same push while walking
async function race() {
  const box = $("race");
  const [body, runs] = await Promise.all([look, loadRuns("walks")]);
  // from the side on a wide screen; on a narrow one from ahead, down both lanes
  const narrow = box.clientWidth / box.clientHeight < 1.4;
  const view = narrow ? { position: [6.6, -2.4, 2.4], target: [0.2, 0, 0.72], fov: 27, aspect: 0.86 } : { position: [1.9, -6.6, 2.35], target: [0.35, 0, 0.74], fov: 24, aspect: 2.2 };
  const stage = createStage(box, { ...view, shadow: 3.4, distance: [3, 14], light: [1.2, -2.6, 5.2] });
  const { camera, controls, key } = stage;
  key.shadow.normalBias = 0.02;
  stage.floor({ square: 0.5, radius: 9, centre: [1.5, 0] });
  const pair = [
    { run: runs.find((r) => r.name === "fixed"), y: -0.8, accent: OTHER },
    { run: runs.find((r) => r.name === "free"), y: 0.8, accent: OURS },
  ];
  for (const p of pair) {
    p.actor = new Actor(body, stage.scene, { ...p, marks: false });
    p.actor.play(p.run);
  }
  const bar = $("race-time");
  const end = Math.max(...pair.map((p) => p.run.duration));
  let t = 0;
  let hold = 0;
  let playing = !reduced;
  if (reduced) t = 3.4;
  bar.max = end;
  let along = 0; // the camera walks with the robot that stays up
  bar.addEventListener("input", () => {
    t = +bar.value;
    playing = false;
  });
  bar.addEventListener("change", () => (playing = !reduced));
  window.race = { seek: (x) => ((t = x), (playing = false)) };
  stage.run((dt) => {
    if (playing) {
      if (t >= end) {
        hold += dt;
        if (hold > 1.6) t = hold = 0;
      } else t = Math.min(end, t + dt);
    }
    bar.value = t;
    bar.style.setProperty("--at", `${(100 * t) / end}%`);
    const [, free] = pair.map((p) => p.actor.show(Math.min(t, p.run.duration)));
    const step = 0.85 * free.com[0] - along;
    along += step;
    for (const p of [controls.target, camera.position, key.position, key.target.position]) p.x += step;
    $("race-s").textContent = `${t.toFixed(1)} s`;
  });
}
