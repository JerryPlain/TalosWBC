// A robot in soft light on a transparent ground: many weak lights one after the other, averaged.
// q is a posture; without it, the robot stands as in the recording `file` of the demo page at the time t.
async ({ file, pick, t, q, position, target, fov, width, height, rays = 60, shadow = 1.5 }) => {
  const THREE = await import("three");
  const { Actor, loadLook, loadRuns } = await import("/docs/demo/robot.js"), { createStage } = await import("/docs/demo/stage.js");
  window.look ??= await loadLook();
  const box = document.getElementById("stage");
  Object.assign(box.style, { width: `${width}px`, height: `${height}px` });
  box.replaceChildren();
  const stage = createStage(box, { position, target, fov, aspect: 0.5, shadow });
  stage.resize();
  const { scene, renderer, key, camera } = stage;
  const actor = new Actor(window.look, scene, { marks: false });
  if (q) { actor.robot.pose(Float32Array.from(q)); actor.arrow.group.visible = false; }
  else {
    actor.play((await loadRuns(file)).find((r) => Object.entries(pick).every(([k, v]) => r[k] === v)));
    actor.show(t);
    actor.arrow.group.visible = false;
    if (actor.track) actor.track.group.scale.setScalar(0);
    if (actor.trail) actor.trail.mesh.visible = false;
  }
  scene.children.filter((o) => o.isLight && o !== key).forEach((o) => scene.remove(o));
  scene.traverse((o) => { if (o.isMesh && o.material?.isMeshStandardMaterial) { o.material.roughness = Math.max(0.5, o.material.roughness); } });
  scene.environmentIntensity = 0.32;
  renderer.toneMapping = THREE.NoToneMapping;
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.radius = 2;
  key.shadow.normalBias = 0.012;
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.ShadowMaterial({ opacity: 0.5 }));
  ground.receiveShadow = true;
  scene.add(ground);
  const gl = renderer.getContext(), W = renderer.domElement.width, H = renderer.domElement.height, sum = new Float32Array(W * H * 4), one = new Uint8Array(W * H * 4);
  const golden = Math.PI * (3 - Math.sqrt(5)), at = new THREE.Vector3(...target), main = new THREE.Vector3(0.75, -1.3, 2.0).normalize();
  for (let i = 0; i < rays; i++) {
    const u = (i + 0.5) / rays, d = new THREE.Vector3(), a = i * golden;
    if (i % 3 === 0) { const s = 0.25 * Math.sqrt(u); d.copy(main).add(new THREE.Vector3(s * Math.cos(a), s * Math.sin(a), 0)).normalize(); key.intensity = 4.6; }
    else { const s = Math.sqrt(0.86 * u); d.set(s * Math.cos(a), s * Math.sin(a), Math.sqrt(1 - s * s)); key.intensity = 1.7; }
    key.position.copy(at).addScaledVector(d, 5);
    key.target.position.copy(at);
    key.target.updateMatrixWorld();
    renderer.render(scene, camera);
    gl.readPixels(0, 0, W, H, gl.RGBA, gl.UNSIGNED_BYTE, one);
    for (let k = 0; k < one.length; k++) sum[k] += one[k];
  }
  const canvas = document.createElement("canvas"), out = new ImageData(W, H);
  Object.assign(canvas, { width: W, height: H });
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const s = 4 * ((H - 1 - y) * W + x), t = 4 * (y * W + x), alpha = sum[s + 3] / rays;
    for (let c = 0; c < 3; c++) out.data[t + c] = alpha > 0 ? Math.min(255, (sum[s + c] / rays / alpha) * 255) : 0;
    out.data[t + 3] = alpha;
  }
  canvas.getContext("2d").putImageData(out, 0, 0);
  return canvas.toDataURL("image/png").split(",")[1];
}
