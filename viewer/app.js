import * as THREE from './vendor/three.module.js';
import { OrbitControls } from './vendor/addons/OrbitControls.js';
import { GLTFLoader } from './vendor/addons/GLTFLoader.js';
import { toCreasedNormals } from './vendor/addons/utils/BufferGeometryUtils.js';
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
function studioEnv() {
  const W = 2048, H = 1024, c = document.createElement('canvas'); c.width = W; c.height = H;
  const g = c.getContext('2d');
  const sky = g.createLinearGradient(0, 0, 0, H);
  sky.addColorStop(0, '#9fb3d1'); sky.addColorStop(0.42, '#6e7d93'); sky.addColorStop(0.5, '#3a4252'); sky.addColorStop(0.52, '#14171d'); sky.addColorStop(1, '#0a0b0e');
  g.fillStyle = sky; g.fillRect(0, 0, W, H);
  const box = (x, y, w, h, a) => {   // soft rectangular light
    const gr = g.createRadialGradient(x + w / 2, y + h / 2, 0, x + w / 2, y + h / 2, Math.max(w, h) * 0.7);
    gr.addColorStop(0, `rgba(255,255,255,${a})`); gr.addColorStop(0.7, `rgba(255,255,255,${a * 0.9})`); gr.addColorStop(1, 'rgba(255,255,255,0)');
    g.fillStyle = gr; g.fillRect(x - 40, y - 40, w + 80, h + 80);
  };
  box(300, 90, 520, 170, 1);     // big key light
  box(1100, 60, 700, 120, 0.95); // overhead strip
  box(1500, 270, 160, 260, 0.9); // side strip
  box(60, 280, 140, 240, 0.8);
  box(820, 300, 160, 190, 0.7);  // rim light
  g.fillStyle = 'rgba(255,214,170,.55)'; g.fillRect(1750, 330, 120, 150);   // warm kicker
  const t = new THREE.CanvasTexture(c);
  t.mapping = THREE.EquirectangularReflectionMapping; t.colorSpace = THREE.SRGBColorSpace;
  const env = pmrem.fromEquirectangular(t).texture; t.dispose();
  return env;
}
scene.environment = studioEnv();
scene.environmentIntensity = 1.15;
renderer.toneMappingExposure = 1.0;

const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 400);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.maxPolarAngle = Math.PI / 2 - 0.02;
controls.screenSpacePanning = true;

const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.castShadow = true;
sun.shadow.mapSize.set(4096, 4096); sun.shadow.radius = 4;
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
const state = { quality: (() => { try { return localStorage.getItem('quality') || 'max'; } catch (e) { return 'max'; } })(), smooth: 'auto', parts: [], wireMode: 'solid', lights: false, hazard: false, steer: 0, current: null, tris: 0 };

/* ---------- loading ---------- */
async function loadManifest() {
  try {
    const r = await fetch('library.json', { cache: 'no-store' });
    if (r.ok) { const d = await r.json(); state.sig = d.sig; return d.vehicles || []; }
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

const QUALITIES = ['max', 'ultra', 'high', 'medium'];
function variantFor(entry, want = state.quality) {   // wanted level, else the nearest one this car has
  const v = entry.variants || {};
  const i = QUALITIES.indexOf(want);
  const order = QUALITIES.map((q, k) => [q, Math.abs(k - i), k]).sort((p, q) => p[1] - q[1] || p[2] - q[2]).map((p) => p[0]);
  const q = order.find((k) => v[k]) || 'max';
  return { q, url: v[q]?.url || entry.url, tris: v[q]?.tris ?? entry.tris };
}
function updateQualityUI(entry) {
  const v = variantFor(entry);
  document.querySelectorAll('#quality button').forEach((b) => {
    const has = !!(entry.variants && entry.variants[b.dataset.q]) || (b.dataset.q === 'max' && !entry.variants);
    b.disabled = !has; b.style.opacity = has ? '' : '0.35';
    b.classList.toggle('on', b.dataset.q === v.q);
    const t = entry.variants?.[b.dataset.q]?.tris; b.title = t ? t.toLocaleString() + ' triangles' : 'not available for this car';
  });
}
function snapshotParts() {
  const snap = new Map();
  for (const p of state.parts) snap.set(p.node.name, { target: p.target, rolling: p.rolling, on: p.on, spin: p.spin });
  return snap;
}
function restoreParts(snap) {
  for (const p of state.parts) {
    const s = snap.get(p.node.name); if (!s) continue;
    if (p.kind === 'hinge') { p.target = s.target; p.t = s.target; }
    if (p.kind === 'wheel') { p.rolling = s.rolling; p.spin = s.spin || 0; }
    if (p.kind === 'light') p.on = s.on;
  }
}

async function showVehicle(entry, keep = false) {
  const snap = keep ? snapshotParts() : null;
  const vsel = entry && !entry.demo ? variantFor(entry) : null;
  if (vsel) entry = { ...entry, url: vsel.url, tris: vsel.tris, quality: vsel.q, variants: entry.variants };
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
  upgradeMaterials(root);
  root.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(root);
  root.position.y -= box.min.y;               // sit exactly on the plane
  root.position.x -= (box.min.x + box.max.x) / 2;
  root.position.z -= (box.min.z + box.max.z) / 2;
  root.updateMatrixWorld(true);
  prepare(root);
  if (snap) restoreParts(snap);
  const keepCam = keep ? { p: camera.position.clone(), t: controls.target.clone() } : null;
  frame(new THREE.Box3().setFromObject(root));
  if (keepCam) { camera.position.copy(keepCam.p); controls.target.copy(keepCam.t); controls.update(); }
  setupPaint(keep);
  applyBlackBack();
  applyNormals();
  applyShading();
  applyFinish();
  showSketch(entry);
  showCard(entry, new THREE.Box3().setFromObject(root));
  updateQualityUI(entry);
  const tl = (state.list || []).map((v) => (v.variants ? variantFor(v).tris : v.tris)).filter(Boolean);
  const known = tl;
  const avg = known.length ? Math.round(known.reduce((t, v) => t + v, 0) / known.length) : 0;
  $('info').textContent = `${entry.brand ? entry.brand + ' — ' : ''}${entry.name}${entry.quality ? ' [' + entry.quality.toUpperCase() + ']' : ''}\n${Math.round(state.tris).toLocaleString()} triangles` +
    (avg ? `\nLibrary: ${known.length} cars, average ${avg.toLocaleString()} triangles` : '') + `\n${state.parts.length} animated parts`;
  document.querySelectorAll('.veh').forEach((e) => e.classList.toggle('sel', e.dataset.id === entry.id));
}

function showSketch(entry) {
  const img = $('sketchImg');
  if (entry.sketch) { img.src = entry.sketch; img.style.display = ''; $('sketchNone').style.display = 'none'; }
  else { img.removeAttribute('src'); img.style.display = 'none'; $('sketchNone').style.display = ''; }
}
function setSketch(on) {
  $('sketch').style.display = on ? 'block' : 'none';
  $('sketchBtn').classList.toggle('on', on);
  try { localStorage.setItem('sketch', on ? '1' : '0'); } catch (e) {}
}
function triBreakdown() {      // triangles in wheels, painted body panels, and everything else
  const out = { wheels: 0, body: 0, other: 0 };
  const count = (g) => (g.index ? g.index.count : g.attributes.position.count) / 3;
  holder.traverse((m) => {
    if (!m.isMesh) return;
    const g = m.userData.orig || m.geometry;
    const part = m.userData.partRef;
    const mats = Array.isArray(m.material) ? m.material : [m.material];
    const isBody = (mt) => /^(paint|paint2|body|carpaint)$/i.test(mt.name);
    if (part && part.kind === 'wheel') { out.wheels += count(g); return; }
    if (mats.length === 1) { out[isBody(mats[0]) ? 'body' : 'other'] += count(g); return; }
    for (const grp of g.groups) { const mt = mats[grp.materialIndex]; out[mt && isBody(mt) ? 'body' : 'other'] += grp.count / 3; }
  });
  return out;
}
function showCard(entry, box) {
  const size = box.getSize(new THREE.Vector3());
  let model = entry.name || '', year = '';
  const ym = /\b((?:19|20)\d\d)\b\s*$/.exec(model);
  if (ym) { year = ym[1]; model = model.slice(0, ym.index).trim(); }
  const brand = entry.brand || '';
  if (brand && model.toLowerCase().startsWith(brand.toLowerCase() + ' ')) model = model.slice(brand.length).trim();
  $('cBrand').textContent = brand;
  $('cModel').textContent = model || entry.name;
  $('cYear').textContent = year;
  const idx = (state.list || []).findIndex((v) => v.id === entry.id);
  $('cIdx').textContent = idx >= 0 ? `Model ${idx + 1} of ${state.list.length}` : '';
  const wf = state.parts.filter((p) => p.kind === 'wheel');
  const zs = wf.map((p) => p.node.getWorldPosition(new THREE.Vector3()).z);
  const wb = zs.length >= 2 ? Math.max(...zs) - Math.min(...zs) : 0;
  const m = (v) => v.toFixed(2) + ' m';
  const bd = triBreakdown();
  const n = (v) => Math.round(v).toLocaleString();
  const stats = [['Triangles', Math.round(state.tris).toLocaleString()], ['Wheels', n(bd.wheels)], ['Body panels', n(bd.body)], ['Other', n(bd.other)], ['Length', m(size.z)], ['Width', m(size.x)], ['Height', m(size.y)]];
  if (wb > 0.5) stats.push(['Wheelbase', m(wb)]);
  $('cStats').innerHTML = stats.map(([k, v]) => `<div><b>${v}</b><span>${k}</span></div>`).join('');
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

/* ---------- realistic material looks (by material name) ---------- */
const LOOK = {
  glass:         { color: 0x070d14, metalness: 0, roughness: 0.02, clearcoat: 1, clearcoatRoughness: 0, envMapIntensity: 1.9, ior: 1.52, specularIntensity: 1 },
  trim:          { metalness: 0, roughness: 0.62, clearcoat: 0.1, envMapIntensity: 0.8 },
  tire:          { color: 0x0e0e10, metalness: 0, roughness: 0.93, sheen: 0.35, sheenRoughness: 0.8, envMapIntensity: 0.4 },
  rim:           { metalness: 1, roughness: 0.2, envMapIntensity: 1.5 },
  rim_dark:      { metalness: 0.85, roughness: 0.42, envMapIntensity: 1.1 },
  chrome:        { color: 0xdfe3ea, metalness: 1, roughness: 0.06, envMapIntensity: 1.8 },
  bumper:        { metalness: 0, roughness: 0.48, clearcoat: 0.25, clearcoatRoughness: 0.3 },
  mirror:        { metalness: 0, roughness: 0.4, clearcoat: 0.3 },
  grille:        { metalness: 0.3, roughness: 0.4, clearcoat: 0.2 },
  slat:          { metalness: 0.6, roughness: 0.25 },
  plate:         { roughness: 0.38, clearcoat: 0.4 },
  underbody:     { metalness: 0, roughness: 1, envMapIntensity: 0.2 },
  reflector:     { color: 0xd8dde6, metalness: 1, roughness: 0.12, envMapIntensity: 1.8 },
  lens:          { roughness: 0.03, clearcoat: 1, clearcoatRoughness: 0, envMapIntensity: 2, depthWrite: false },
  headlight_lens:{ roughness: 0.04, clearcoat: 1, clearcoatRoughness: 0, envMapIntensity: 1.8 },
  indicator_lens:{ roughness: 0.1, clearcoat: 1, clearcoatRoughness: 0.02, envMapIntensity: 1.5 },
  taillight_lens:{ roughness: 0.1, clearcoat: 1, clearcoatRoughness: 0.02, envMapIntensity: 1.5 },
  reverse_lens:  { roughness: 0.08, clearcoat: 1, clearcoatRoughness: 0.02, envMapIntensity: 1.5 },
  beacon:        { roughness: 0.15, clearcoat: 1, envMapIntensity: 1.5 },
  canopy:        { roughness: 0.85, metalness: 0 },
  canvas:        { roughness: 0.95, metalness: 0 },
  wood:          { roughness: 0.6, metalness: 0, clearcoat: 0.2 },
};
function upgradeMaterials(root) {
  const cache = new Map();
  const up = (old) => {
    if (cache.has(old)) return cache.get(old);
    const look = LOOK[old.name?.toLowerCase()];
    if (!look || /^(paint|paint2|body)$/i.test(old.name) || !old.isMeshStandardMaterial) { cache.set(old, old); return old; }
    const m = new THREE.MeshPhysicalMaterial({ name: old.name, color: old.color, transparent: old.transparent, opacity: old.opacity, side: old.side });
    Object.assign(m, look);
    if (look.color !== undefined) m.color = new THREE.Color(look.color);
    cache.set(old, m); return m;
  };
  root.traverse((o) => { if (o.isMesh) o.material = Array.isArray(o.material) ? o.material.map(up) : up(o.material); });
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
function setupPaint(keep = false) {          // swap body materials for the shared, switchable paint materials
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
  if (keep) { $('accentCtl').style.display = authored2 ? '' : 'none'; return; }   // switching detail level: keep chosen colour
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

/* ---------- back faces drawn plain black (door openings, hood, trunk: no inner mesh needed) ---------- */
const backUniform = { value: 1 };
const SEE_THROUGH = /glass|lens|beacon|window|canopy/i;
function applyBlackBack() {
  const seen = new Set();
  holder.traverse((m) => {
    if (!m.isMesh) return;
    for (const mat of Array.isArray(m.material) ? m.material : [m.material]) {
      if (seen.has(mat)) continue; seen.add(mat);
      if (mat.userData.backPatched || SEE_THROUGH.test(mat.name) || mat.transparent) continue;
      mat.userData.backPatched = true;
      const prev = mat.onBeforeCompile;
      mat.side = THREE.DoubleSide;
      mat.onBeforeCompile = (sh, r) => {
        prev?.call(mat, sh, r);
        sh.uniforms.uBackBlack = backUniform;
        sh.fragmentShader = sh.fragmentShader
          .replace('#include <common>', '#include <common>\nuniform float uBackBlack;')
          .replace('#include <opaque_fragment>', '#include <opaque_fragment>\n  if (uBackBlack > 0.5 && !gl_FrontFacing) gl_FragColor.rgb = vec3(0.004);');
      };
      mat.needsUpdate = true;
    }
  });
}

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
$('sketchBtn').onclick = () => setSketch($('sketch').style.display !== 'block');
$('sketch').onclick = () => $('sketch').classList.toggle('big');
let sketchPref = '1'; try { sketchPref = localStorage.getItem('sketch') ?? '1'; } catch (e) {}
setSketch(sketchPref === '1');
$('quality').addEventListener('click', (e) => {
  const q = e.target.dataset.q; if (!q || e.target.disabled) return;
  state.quality = q; try { localStorage.setItem('quality', q); } catch (err) {}
  const cur = (state.list || []).find((v) => v.id === state.current?.id);
  if (cur) showVehicle(cur, true);
});
$('backBtn').onclick = (e) => { backUniform.value = backUniform.value ? 0 : 1; e.target.classList.toggle('on', !!backUniform.value); };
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

async function refreshLibrary() {     // pick up new models / packs without restarting
  try {
    const r = await fetch('library.json', { cache: 'no-store' });
    if (!r.ok) return;
    const d = await r.json();
    if (d.sig === state.sig || !(d.vehicles || []).length) return;
    state.sig = d.sig; state.list = d.vehicles;
    $('libCount').textContent = d.vehicles.length + (d.vehicles.length === 1 ? ' model' : ' models');
    buildList(d.vehicles);
    const cur = d.vehicles.find((v) => v.id === state.current?.id);
    if (cur) { state.current = { ...state.current, variants: cur.variants }; updateQualityUI(state.current); }
  } catch (e) {}
}

async function main() {
  resize();
  renderer.debug.onShaderError = (gl, prog, vs, fs) => {
    $('hud').textContent = 'Shader error (paint finish): ' + (gl.getProgramInfoLog(prog) || '').slice(0, 200);
    console.error(gl.getProgramInfoLog(prog));
    paintMat.userData.cham.value = 0;
  };
  const gl = renderer.getContext();
  const dbg = gl.getExtension('WEBGL_debug_renderer_info');
  const gpu = dbg ? gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) : 'unknown';
  let warn = '';
  if (/SwiftShader|Basic Render|llvmpipe|Software/i.test(gpu)) warn = '  ⚠ SOFTWARE rendering: turn on "Use graphics acceleration" in Chrome settings';
  else if (!/NVIDIA|GeForce|RTX|Radeon RX|Arc/i.test(gpu) && /Intel|UHD|Iris|Vega|Graphics/i.test(gpu)) warn = '  ⚠ integrated GPU: close ALL Chrome windows, then run start.bat again';
  $('hud').textContent = 'viewer v11 · GPU: ' + gpu + warn;
  let list = await loadManifest();
  $('empty').style.display = list.length ? 'none' : 'block';
  if (!list.length) list = [{ id: 'demo', name: 'Demo hatchback', demo: true, sub: 'built-in placeholder', brand: 'Demo' }];
  state.list = list;
  $('libCount').textContent = list.length + (list.length === 1 ? ' model' : ' models');
  buildList(list);
  const want = new URLSearchParams(location.search).get('v');
  await showVehicle(list.find((v) => v.id === want) || list[0]);
  animate();
  setInterval(refreshLibrary, 6000);
}
main();
window.__lib = { state, camera, controls, renderer, scene, toggle };
