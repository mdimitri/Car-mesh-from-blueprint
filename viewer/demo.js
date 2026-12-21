import * as THREE from './vendor/three.module.js';

// Placeholder hatchback that follows the same part-naming convention as real library models.
export function buildDemoCar() {
  const car = new THREE.Group();
  car.name = 'demo_car';
  const paint = new THREE.MeshPhysicalMaterial({ name: 'paint', color: 0xb3202a, metalness: 0.4, roughness: 0.3, clearcoat: 1 });
  const glass = new THREE.MeshPhysicalMaterial({ name: 'glass', color: 0x0b1018, metalness: 0, roughness: 0.05, transmission: 0 });
  const black = new THREE.MeshStandardMaterial({ name: 'trim', color: 0x15171b, roughness: 0.8 });
  const rim = new THREE.MeshStandardMaterial({ name: 'rim', color: 0xc8ccd4, metalness: 0.9, roughness: 0.25 });
  const lampMat = (c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.2, emissive: c, emissiveIntensity: 0 });

  // side profile (z forward, y up) extruded across the width
  const prof = [[-1.75, 0.22], [1.75, 0.22], [1.78, 0.5], [1.7, 0.85], [0.75, 0.95], [-1.2, 0.95], [-1.75, 0.9]];
  const shape = new THREE.Shape(prof.map(([z, y]) => new THREE.Vector2(z, y)));
  const g = new THREE.ExtrudeGeometry(shape, { depth: 1.56, bevelEnabled: false });
  g.translate(0, 0, -0.78); g.rotateY(-Math.PI / 2);
  car.add(new THREE.Mesh(g, paint));

  // cabin (glass greenhouse)
  const cs = new THREE.Shape([[-1.2, 0.95], [-1.0, 1.4], [0.35, 1.4], [0.75, 0.95]].map(([z, y]) => new THREE.Vector2(z, y)));
  const cg = new THREE.ExtrudeGeometry(cs, { depth: 1.4, bevelEnabled: false });
  cg.translate(0, 0, -0.7); cg.rotateY(-Math.PI / 2);
  car.add(new THREE.Mesh(cg, glass));

  const pivot = (name, x, y, z) => { const p = new THREE.Group(); p.name = name; p.position.set(x, y, z); car.add(p); return p; };
  const box = (w, h, d, mat, x, y, z) => { const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat); m.position.set(x, y, z); return m; };

  // doors: hinge at front edge
  for (const [n, sx] of [['L', 1], ['R', -1]]) {
    const d = pivot('door_F' + n, sx * 0.8, 0.3, 0.6);
    d.add(box(0.05, 0.65, 1.15, paint, 0, 0.32, -0.575));
    d.add(box(0.045, 0.43, 1.0, glass, -sx * 0.02, 0.85, -0.5));
    const m = pivot('mirror_' + n, sx * 0.84, 1.0, 0.62);
    m.parent.remove(m); d.add(m); m.position.set(0.04 * sx, 0.7, 0.02);
    m.add(box(0.2, 0.12, 0.08, black, sx * 0.1, 0, -0.04));
  }
  // hood hinged at windshield base, trunk lid hinged at front edge
  const hood = pivot('hood', 0, 0.95, 0.75);
  hood.add(box(1.5, 0.05, 1.0, paint, 0, 0, 0.5));
  const hatch = pivot('hatch', 0, 0.95, -1.2);
  hatch.add(box(1.4, 0.05, 0.55, paint, 0, 0, -0.27));

  // wheels: origin on axle, spin about X
  for (const [n, sx, z] of [['FL', 1, 1.1], ['FR', -1, 1.1], ['RL', 1, -1.1], ['RR', -1, -1.1]]) {
    const w = pivot('wheel_' + n, sx * 0.72, 0.3, z);
    const tire = new THREE.Mesh(new THREE.CylinderGeometry(0.3, 0.3, 0.2, 28).rotateZ(Math.PI / 2), black);
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.19, 0.19, 0.21, 12).rotateZ(Math.PI / 2), rim);
    w.add(tire, hub, box(0.215, 0.05, 0.3, rim, 0, 0, 0), box(0.215, 0.3, 0.05, rim, 0, 0, 0));
  }
  // lights
  for (const [n, sx] of [['L', 1], ['R', -1]]) {
    const hl = pivot('light_head_' + n, sx * 0.55, 0.6, 1.76); hl.add(box(0.4, 0.14, 0.04, lampMat(0xffffff), 0, 0, 0));
    const tl = pivot('light_tail_' + n, sx * 0.62, 0.65, -1.76); tl.add(box(0.3, 0.14, 0.04, lampMat(0xff2020), 0, 0, 0));
    const ts = pivot('light_turn_F' + n, sx * 0.76, 0.6, 1.74); ts.add(box(0.1, 0.08, 0.04, lampMat(0xff9a00), 0, 0, 0));
    const tr = pivot('light_turn_R' + n, sx * 0.76, 0.6, -1.74); tr.add(box(0.1, 0.08, 0.04, lampMat(0xff9a00), 0, 0, 0));
  }
  return car;
}
