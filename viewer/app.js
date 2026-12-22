import * as THREE from './vendor/three.module.js';
import { OrbitControls } from './vendor/addons/OrbitControls.js';
import { GLTFLoader } from './vendor/addons/GLTFLoader.js';
import { toCreasedNormals } from './vendor/addons/utils/BufferGeometryUtils.js';
import { RoomEnvironment } from './vendor/addons/RoomEnvironment.js';
import { buildDemoCar } from './demo.js';

/* Conventions (glTF): +Y up, car faces +Z, left side = +X, bottom of car at y=0.
 * Part nodes are found by name; a node's origin is its hinge / axle:
 *   door_FL door_FR door_RL door_RR   hinge at front edge, swings about Y
 *   hood|bonnet                       hinge at rear edge, swings about X
 *   trunk|hatch|tailgate|boot         hinge at front edge, swings about X
 *   mirror_L mirror_R                 fold about Y
 *   wheel_FL wheel_FR wheel_RL wheel_RR   origin at wheel centre, axle along X
 *   light_head_* light_tail_* light_turn_* (also lamp_, headlight, taillight, indicator)
 * Override per node with glTF extras: {"anim":{"type":"hinge","axis":[0,1,0],"angle":-70}}
 * Materials named "paint"/"body" get the paint colour picker. */

const canvas = document.getElementById('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.outputColorSpace = THREE.SRGBColorSpace;

const FOG = 0x10131a;
const scene = new THREE.Scene();
scene.background = new THREE.Color(FOG);
scene.fog = new THREE.Fog(FOG, 12, 60);
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.6;

const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 400);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.maxPolarAngle = Math.PI / 2 - 0.02;
controls.screenSpacePanning = true;

const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.02;
scene.add(sun, sun.target);
const light = { az: 35, el: 50, dist: 1.5, base: 8, target: new THREE.Vector3() };
const sunHandle = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 12),
  new THREE.MeshBasicMaterial({ color: 0xffd23f, fog: false, depthTest: false }));
sunHandle.renderOrder = 999; sunHandle.visible = false; sunHandle.name = '__sun';
const sunLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineBasicMaterial({ color: 0xffd23f, fog: false, depthTest: false, transparent: true, opacity: 0.6 }));
sunLine.renderOrder = 998; sunLine.visible = false; sunLine.frustumCulled = false;
scene.add(sunHandle, sunLine);
function updateLight() {
  const az = THREE.MathUtils.degToRad(light.az), el = THREE.MathUtils.degToRad(light.el);
  const d = light.base * light.dist;
  sun.position.set(Math.cos(el) * Math.sin(az), Math.sin(el), Math.cos(el) * Math.cos(az)).multiplyScalar(d).add(light.target);
  sun.target.position.copy(light.target);
  sunHandle.position.copy(sun.position);
  sunHandle.scale.setScalar(light.base * 0.035);
  sunLine.geometry.setFromPoints([sun.position, light.target]);
  sun.shadow.camera.far = d * 3; sun.shadow.camera.updateProjectionMatrix();
}
scene.add(new THREE.HemisphereLight(0xaabbdd, 0x222222, 0.4));

// Ground: big flat disc that fades into the fog; faint rings for scale.
const ground = new THREE.Mesh(
  new THREE.CircleGeometry(200, 96).rotateX(-Math.PI / 2),
  new THREE.MeshStandardMaterial({ color: 0x2a2f3a, roughness: 0.95, metalness: 0 }));
ground.receiveShadow = true;
scene.add(ground);
const grid = new THREE.GridHelper(400, 200, 0x3a4152, 0x252a36);
grid.position.y = 0.002;
grid.material.transparent = true; grid.material.opacity = 0.5;
scene.add(grid);

const holder = new THREE.Group();
scene.add(holder);

const $ = (id) => document.getElementById(id);
const state = { smooth: 'auto', parts: [], wireMode: 'solid', lights: false, hazard: false, steer: 0, current: null, tris: 0 };

/* ---------- loading ---------- */
async function loadManifest() {
  try {
    const r = await fetch('library.json', { cache: 'no-store' });
    if (r.ok) return (await r.json()).vehicles || [];
  } catch (e) {}
  return [];
}

function clearModel() {
  holder.traverse((o) => {
    if (o.isMesh || o.isLineSegments) { o.geometry?.dispose(); Object.values(o.userData.geos || {}).forEach((g) => g.dispose()); }
  });
  holder.clear();
  state.parts = [];
}

async function showVehicle(entry) {
  clearModel();
  state.current = entry;
  let root;
  if (!entry || entry.demo) {
    root = buildDemoCar();
  } else {
    const gltf = await new GLTFLoader().loadAsync(entry.url);
    root = gltf.scene;
  }
  holder.add(root);
  root.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(root);
  root.position.y -= box.min.y;               // sit exactly on the plane
  root.position.x -= (box.min.x + box.max.x) / 2;
  root.position.z -= (box.min.z + box.max.z) / 2;
  root.updateMatrixWorld(true);
  prepare(root);
  frame(new THREE.Box3().setFromObject(root));
  setupPaint();
  applyNormals();
  applyShading();
  applyFinish();
  const known = (state.list || []).filter((v) => v.tris);
  const avg = known.length ? Math.round(known.reduce((t, v) => t + v.tris, 0) / known.length) : 0;
  $('info').textContent = `${entry.brand ? entry.brand + ' — ' : ''}${entry.name}\n${Math.round(state.tris).toLocaleString()} triangles` +
    (avg ? `\nLibrary: ${known.length} cars, average ${avg.toLocaleString()} triangles` : '') + `\n${state.parts.length} animated parts`;
  document.querySelectorAll('.veh').forEach((e) => e.classList.toggle('sel', e.dataset.id === entry.id));
}

function frame(box) {
  const size = box.getSize(new THREE.Vector3());
  const r = Math.max(size.x, size.y, size.z);
  controls.minDistance = r * 0.6;
  controls.maxDistance = r * 12;
  state.home = { pos: new THREE.Vector3(r * 1.1, r * 0.5, r * 1.4), target: new THREE.Vector3(0, size.y * 0.4, 0) };
  scene.fog.near = r * 3; scene.fog.far = r * 14;
  light.base = r * 2.2; light.target.set(0, size.y * 0.3, 0);
  const s = r * 1.6;
  Object.assign(sun.shadow.camera, { left: -s, right: s, top: s, bottom: -s, near: 0.1 });
  updateLight();
  resetView();
}
function resetView() {
  camera.position.copy(state.home.pos);
  controls.target.copy(state.home.target);
  controls.update();
}

/* ---------- part discovery ---------- */
const RULES = [
  { re: /^door/i, kind: 'hinge', axis: [0, 1, 0], angle: (n) => (side(n) > 0 ? -70 : 70), label: 'Door' },
  { re: /^(hood|bonnet)/i, kind: 'hinge', axis: [1, 0, 0], angle: () => -55, label: 'Hood' },
  { re: /^(trunk|boot|hatch|tailgate|liftgate)/i, kind: 'hinge', axis: [1, 0, 0], angle: () => 65, label: 'Trunk / hatch' },
  { re: /^(mirror|sidemirror)/i, kind: 'hinge', axis: [0, 1, 0], angle: (n) => (side(n) > 0 ? 70 : -70), label: 'Mirror' },
  { re: /^wheel(?!.*(_spin|_rot|_tire|_tyre|_rim|_hub|_brake))/i, kind: 'wheel', label: 'Wheel' },
  { re: /^(light|lamp|headl|taill|turn|indicator|signal|brake)/i, kind: 'light', label: 'Light' },
];
// Left = +X. Use name suffix (_L/_R/_FL/_RR...) first, else the node's position.
function side(node) {
  const m = /(?:^|_)(?:[FR]?)(L|R)(?:$|_)/i.exec(node.name);
  if (m) return m[1].toUpperCase() === 'L' ? 1 : -1;
  return node.position.x >= 0 ? 1 : -1;
}

function prepare(root) {
  state.tris = 0;
  const claimed = new Set();
  root.traverse((o) => {
    if (!o.name || claimed.has(o)) return;
    const extra = o.userData?.anim;
    const rule = RULES.find((r) => r.re.test(o.name));
    if (!rule && !extra) return;
    const part = { node: o, label: (rule?.label || 'Part') + ' ' + o.name, t: 0, target: 0, kind: rule?.kind || extra.type || 'hinge', baseQ: o.quaternion.clone() };
    if (part.kind === 'hinge') {
      const axis = extra?.axis || rule.axis;
      part.axis = new THREE.Vector3(...axis).normalize();
      part.angle = THREE.MathUtils.degToRad(extra?.angle ?? rule.angle(o));
    } else if (part.kind === 'wheel') {
      part.spin = 0; part.rolling = false;
      part.front = /(^|_)F/i.test(o.name) || (o.position.z > 0);
    } else if (part.kind === 'light') {
      part.type = /turn|signal|indicator/i.test(o.name) ? 'turn' : /tail|brake|rear/i.test(o.name) ? 'tail' : 'head';
      part.mats = [];
      o.traverse((m) => {
        if (!m.isMesh) return;
        m.material = Array.isArray(m.material) ? m.material.map((x) => x.clone()) : m.material.clone();
        (Array.isArray(m.material) ? m.material : [m.material]).forEach((mat) => {
          const glow = { turn: 0xff9a00, tail: 0xff1010, head: 0xfff2d0 }[part.type];
          mat.userData.glow = new THREE.Color(glow);
          part.mats.push(mat);
        });
      });
    }
    claimed.add(o);
    state.parts.push(part);
  });

  root.traverse((m) => {
    if (!m.isMesh) return;
    m.castShadow = true; m.receiveShadow = true;
    const g = m.geometry;
    state.tris += (g.index ? g.index.count : g.attributes.position.count) / 3;
    m.userData.partRef = null;
    const mats = Array.isArray(m.material) ? m.material : [m.material];
    mats.forEach((mat) => { mat.envMapIntensity = 1; });
  });
  // map every mesh to its nearest owning part
  const byNode = new Map(state.parts.map((p) => [p.node, p]));
  root.traverse((m) => {
    if (!m.isMesh) return;
    for (let n = m; n && n !== holder; n = n.parent) if (byNode.has(n)) { m.userData.partRef = byNode.get(n); break; }
  });
}

/* ---------- shading modes ---------- */
function applyShading() {
  const wireMat = new THREE.LineBasicMaterial({ color: 0x7fd0ff, transparent: true, opacity: 0.9, fog: true });
  holder.traverse((m) => {
    if (!m.isMesh) return;
    const mats = Array.isArray(m.material) ? m.material : [m.material];
    mats.forEach((mat) => { mat.wireframe = state.wireMode === 'wire'; });
    const old = m.getObjectByName('__wire');
    if (old) { m.remove(old); old.geometry.dispose(); }
    if (state.wireMode === 'overlay') {
      const w = new THREE.LineSegments(new THREE.WireframeGeometry(m.geometry), wireMat);
      w.name = '__wire'; w.raycast = () => {};
      m.add(w);
    }
  });
}

/* ---------- paint finishes ---------- */
const PAINT_RE = /^(paint|body|carpaint)$/i;
const FINISHES = {
  gloss:     { metalness: 0.05, roughness: 0.22, clearcoat: 1,   clearcoatRoughness: 0.03, iridescence: 0,   sheen: 0 },
  metallic:  { metalness: 0.85, roughness: 0.32, clearcoat: 1,   clearcoatRoughness: 0.05, iridescence: 0,   sheen: 0 },
  pearl:     { metalness: 0.35, roughness: 0.28, clearcoat: 1,   clearcoatRoughness: 0.03, iridescence: 0.9, sheen: 0.6 },
  candy:     { metalness: 0.75, roughness: 0.12, clearcoat: 1,   clearcoatRoughness: 0.02, iridescence: 0,   sheen: 0 },
  satin:     { metalness: 0.5,  roughness: 0.5,  clearcoat: 0.3, clearcoatRoughness: 0.35, iridescence: 0,   sheen: 0 },
  matte:     { metalness: 0.0,  roughness: 0.88, clearcoat: 0,   clearcoatRoughness: 0.5,  iridescence: 0,   sheen: 0 },
  chameleon: { metalness: 0.9,  roughness: 0.24, clearcoat: 1,   clearcoatRoughness: 0.03, iridescence: 0.25, sheen: 0 },
};
const paintMat = new THREE.MeshPhysicalMaterial({ name: 'paint', color: 0xb3202a });
paintMat.userData.colB = { value: new THREE.Color(0x1fb58f) };
paintMat.userData.cham = { value: 0 };
paintMat.onBeforeCompile = (sh) => {
  sh.uniforms.uColB = paintMat.userData.colB; sh.uniforms.uCham = paintMat.userData.cham;
  sh.fragmentShader = sh.fragmentShader
    .replace('#include <common>', '#include <common>\nuniform vec3 uColB; uniform float uCham;')
    .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
      float fr = 1.0 - abs(dot(normalize(normal), normalize(vViewPosition)));
      diffuseColor.rgb = mix(diffuseColor.rgb, mix(diffuseColor.rgb, uColB, smoothstep(0.08, 0.8, fr)), uCham);`);
};
const paint2Mat = new THREE.MeshPhysicalMaterial({ name: 'paint2', color: 0xffffff });
function setupPaint() {          // swap body materials for the shared, switchable paint materials
  let authored = null, authored2 = null;
  const swap = (x) => {
    if (PAINT_RE.test(x.name)) { authored ||= x.color.clone(); return paintMat; }
    if (/^paint2$/i.test(x.name)) { authored2 ||= x.color.clone(); return paint2Mat; }
    return x;
  };
  holder.traverse((m) => {
    if (!m.isMesh) return;
    m.material = Array.isArray(m.material) ? m.material.map(swap) : swap(m.material);
  });
  // start from the colours the model was built with
  if (authored) $('paint').value = '#' + authored.getHexString(THREE.SRGBColorSpace);
  if (authored2) $('accent').value = '#' + authored2.getHexString(THREE.SRGBColorSpace);
  $('accentCtl').style.display = authored2 ? '' : 'none';
  $('finish').value = 'metallic'; delete $('finish').dataset.keep;
}
function applyFinish() {
  let key = $('finish').value, a = $('paint').value, b = $('paint2').value;
  const cham = key.startsWith('cham:');
  if (cham) { [, a, b] = key.split(':'); a = '#' + a.replace('#', ''); b = '#' + b.replace('#', ''); key = 'chameleon'; }
  if (cham && !$('finish').dataset.keep) { $('paint').value = a; $('paint2').value = b; }
  Object.assign(paintMat, FINISHES[key]);
  paintMat.sheenColor.set(0xffffff); paintMat.sheenRoughness = 0.4;
  paintMat.iridescenceIOR = 1.6; paintMat.iridescenceThicknessRange = [180, 420];
  paintMat.color.set($('paint').value);
  paintMat.userData.colB.value.set($('paint2').value);
  paintMat.userData.cham.value = key === 'chameleon' ? 1 : 0;
  paintMat.needsUpdate = true;
  Object.assign(paint2Mat, FINISHES[key === 'chameleon' ? 'metallic' : key]);
  paint2Mat.color.set($('accent').value);
  paint2Mat.needsUpdate = true;
}
const applyPaint = applyFinish;

/* ---------- smooth / flat shading ---------- */
const SMOOTH = { flat: 0, auto: null, smooth: 60 };
function applyNormals() {
  holder.traverse((m) => {
    if (!m.isMesh || m.name === '__wire') return;
    const u = m.userData;
    u.geos ||= {}; u.orig ||= m.geometry;
    const mode = state.smooth;
    if (SMOOTH[mode] === null) m.geometry = u.orig;
    else {
      // lenses stay as authored; everything else is re-creased (position-welded, angle-limited)
      u.geos[mode] ||= mode === 'flat'
        ? (() => { const g = u.orig.index ? u.orig.toNonIndexed() : u.orig.clone(); g.computeVertexNormals(); return g; })()
        : toCreasedNormals(u.orig, THREE.MathUtils.degToRad(SMOOTH[mode]));
      m.geometry = u.geos[mode];
    }
  });
}

/* ---------- interaction ---------- */
const ray = new THREE.Raycaster();
const ndc = new THREE.Vector2();
let downAt = null;
function pick(ev) {
  ndc.set((ev.clientX / innerWidth) * 2 - 1, -(ev.clientY / innerHeight) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  const hits = ray.intersectObjects(holder.children, true);
  for (const h of hits) if (h.object.userData.partRef) return h.object.userData.partRef;
  return null;
}
canvas.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; });
canvas.addEventListener('pointerup', (e) => {
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  const p = pick(e);
  if (p) toggle(p);
});
canvas.addEventListener('pointermove', (e) => {
  const p = e.buttons ? null : pick(e);
  canvas.style.cursor = p ? 'pointer' : 'default';
  const tip = $('tip');
  if (p) { tip.style.display = 'block'; tip.style.left = e.clientX + 14 + 'px'; tip.style.top = e.clientY + 14 + 'px'; tip.textContent = p.label; }
  else tip.style.display = 'none';
});

function toggle(p) {
  if (p.kind === 'hinge') p.target = p.target ? 0 : 1;
  else if (p.kind === 'wheel') p.rolling = !p.rolling;
  else if (p.kind === 'light') p.on = !p.on;
}

/* ---------- animation ---------- */
const qa = new THREE.Quaternion(), qb = new THREE.Quaternion(), qc = new THREE.Quaternion();
const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0);
const clock = new THREE.Clock();
function animate() {
  const dt = Math.min(clock.getDelta(), 0.05);
  const now = clock.elapsedTime;
  const blink = Math.sin(now * 8) > 0;
  for (const p of state.parts) {
    if (p.kind === 'hinge') {
      p.t += (p.target - p.t) * Math.min(1, dt * 7);
      qa.setFromAxisAngle(p.axis, p.angle * p.t);
      p.node.quaternion.copy(p.baseQ).multiply(qa);
    } else if (p.kind === 'wheel') {
      if (p.rolling) p.spin -= dt * 9;
      qa.setFromAxisAngle(Y, p.front ? THREE.MathUtils.degToRad(state.steer) : 0);
      qb.setFromAxisAngle(X, p.spin);
      p.node.quaternion.copy(p.baseQ).multiply(qa).multiply(qb);
    } else if (p.kind === 'light') {
      let on = p.on || (p.type !== 'turn' && state.lights);
      if (p.type === 'turn') on = blink && (state.hazard || p.on);
      for (const mat of p.mats) {
        if (!mat.emissive) continue;
        mat.emissive.copy(mat.userData.glow);
        mat.emissiveIntensity = on ? 3 : 0;
      }
    }
  }
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(animate);
}

/* ---------- UI ---------- */
function resize() {
  renderer.setSize(innerWidth, innerHeight, false);
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
$('shading').addEventListener('click', (e) => {
  const m = e.target.dataset.m; if (!m) return;
  state.wireMode = m;
  document.querySelectorAll('#shading button').forEach((b) => b.classList.toggle('on', b === e.target));
  applyShading();
});
$('openAll').onclick = () => state.parts.forEach((p) => { if (p.kind === 'hinge') p.target = 1; });
$('closeAll').onclick = () => state.parts.forEach((p) => { if (p.kind === 'hinge') p.target = 0; if (p.kind === 'wheel') p.rolling = false; if (p.kind === 'light') p.on = false; state.lights = false; state.hazard = false; $('lights').classList.remove('on'); $('hazard').classList.remove('on'); });
$('lights').onclick = (e) => { state.lights = !state.lights; e.target.classList.toggle('on', state.lights); };
$('hazard').onclick = (e) => { state.hazard = !state.hazard; e.target.classList.toggle('on', state.hazard); };
$('steer').oninput = (e) => { state.steer = +e.target.value; };
$('paint').oninput = () => { $('finish').dataset.keep = '1'; applyFinish(); };
$('accent').oninput = () => applyFinish();
$('paint2').oninput = () => { $('finish').dataset.keep = '1'; applyFinish(); };
$('finish').onchange = () => { delete $('finish').dataset.keep; applyFinish(); };
$('smooth').addEventListener('click', (e) => {
  const m = e.target.dataset.s; if (!m) return;
  state.smooth = m;
  document.querySelectorAll('#smooth button').forEach((b) => b.classList.toggle('on', b === e.target));
  applyNormals(); applyShading();
});
$('lightBtn').onclick = (e) => {
  const on = $('lightPanel').style.display !== 'block';
  $('lightPanel').style.display = on ? 'block' : 'none';
  e.target.classList.toggle('on', on); sunHandle.visible = sunLine.visible = on;
};
for (const [id, key] of [['lAz', 'az'], ['lEl', 'el'], ['lDist', 'dist']]) $(id).oninput = (e) => { light[key] = +e.target.value; updateLight(); };
$('lInt').oninput = (e) => { sun.intensity = +e.target.value; };

// drag the sun handle over a sphere around the car
let dragSun = false;
canvas.addEventListener('pointerdown', (e) => {
  if (!sunHandle.visible) return;
  ndc.set((e.clientX / innerWidth) * 2 - 1, -(e.clientY / innerHeight) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  if (ray.intersectObject(sunHandle).length) { dragSun = true; controls.enabled = false; canvas.setPointerCapture(e.pointerId); e.stopImmediatePropagation(); }
}, true);
canvas.addEventListener('pointermove', (e) => {
  if (!dragSun) return;
  ndc.set((e.clientX / innerWidth) * 2 - 1, -(e.clientY / innerHeight) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  const sphere = new THREE.Sphere(light.target, light.base * light.dist);
  const p = ray.ray.intersectSphere(sphere, new THREE.Vector3()) || ray.ray.closestPointToPoint(light.target, new THREE.Vector3());
  const d = p.sub(light.target).normalize();
  light.el = THREE.MathUtils.clamp(THREE.MathUtils.radToDeg(Math.asin(d.y)), 3, 90);
  light.az = THREE.MathUtils.radToDeg(Math.atan2(d.x, d.z));
  $('lAz').value = light.az; $('lEl').value = light.el; updateLight();
}, true);
const endSun = () => { if (dragSun) { dragSun = false; controls.enabled = true; } };
canvas.addEventListener('pointerup', endSun, true);
canvas.addEventListener('pointercancel', endSun);
$('reset').onclick = resetView;
const toggleFull = () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen());
$('full').onclick = toggleFull;
addEventListener('keydown', (e) => { if (e.key === 'f' || e.key === 'F') toggleFull(); if (e.key === 'w' || e.key === 'W') $('shading').children[(['solid', 'overlay', 'wire'].indexOf(state.wireMode) + 1) % 3].click(); });

function buildList(list) {
  const box = $('list');
  box.innerHTML = '';
  const groups = new Map();
  for (const v of list) { const b = v.brand || 'Other'; if (!groups.has(b)) groups.set(b, []); groups.get(b).push(v); }
  const q = ($('search').value || '').trim().toLowerCase();
  for (const [brand, items] of groups) {
    const shown = items.filter((v) => !q || (brand + ' ' + v.name).toLowerCase().includes(q));
    if (!shown.length) continue;
    const det = document.createElement('details');
    det.className = 'brand'; det.dataset.brand = brand;
    det.open = !!q || (state.current && state.current.brand === brand) || groups.size <= 3;
    const sum = document.createElement('summary');
    sum.textContent = brand; const c = document.createElement('span'); c.textContent = shown.length; sum.appendChild(c);
    det.appendChild(sum);
    for (const v of shown) {
      const d = document.createElement('div');
      d.className = 'veh' + (state.current && state.current.id === v.id ? ' sel' : ''); d.dataset.id = v.id;
      d.innerHTML = '<b></b><span></span>';
      d.firstChild.textContent = v.name; d.lastChild.textContent = v.sub || '';
      if (!v.sub) d.lastChild.remove();
      d.onclick = () => showVehicle(v);
      det.appendChild(d);
    }
    box.appendChild(det);
  }
}
$('search').oninput = () => buildList(state.list);

async function main() {
  resize();
  renderer.debug.onShaderError = (gl, prog, vs, fs) => {
    $('hud').textContent = 'Shader error (paint finish): ' + (gl.getProgramInfoLog(prog) || '').slice(0, 200);
    console.error(gl.getProgramInfoLog(prog));
    paintMat.userData.cham.value = 0;
  };
  const gl = renderer.getContext();
  const dbg = gl.getExtension('WEBGL_debug_renderer_info');
  $('hud').textContent = 'viewer v4 · GPU: ' + (dbg ? gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) : 'unknown');
  let list = await loadManifest();
  $('empty').style.display = list.length ? 'none' : 'block';
  if (!list.length) list = [{ id: 'demo', name: 'Demo hatchback', demo: true, sub: 'built-in placeholder', brand: 'Demo' }];
  state.list = list;
  buildList(list);
  const want = new URLSearchParams(location.search).get('v');
  await showVehicle(list.find((v) => v.id === want) || list[0]);
  animate();
}
main();
window.__lib = { state, camera, controls, renderer, scene, toggle };
