/**
 * Overlays.js — визуелни додатоци во сцената:
 *  - TargetMarker: целна позиција за IK (магента сфера + оски за ориентацијата),
 *    повлекувачка со TransformControls (гизмо);
 *  - WorkspaceView: облак од достижни точки + обвивка на работниот простор;
 *  - EllipsoidView: елипсоид на манипулабилност во TCP;
 *  - TrailView: траг на TCP при движење.
 * Сите се во роботски координати (mm, Z нагоре) под sceneMgr.robotRoot.
 */
import * as THREE from 'three';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { makeFrameHelper, toMatrix4 } from './RobotView.js';
import { RfromRPY, rpyFromR } from '../kinematics/transforms.js';

/* ------------------------------------------------------------------ */
export class TargetMarker {
  constructor(sm, bus, ik, getQ) {
    this.sm = sm; this.bus = bus; this.ik = ik; this.getQ = getQ;
    this.group = new THREE.Group();
    this.group.name = 'ik-target';
    this.okMat = new THREE.MeshStandardMaterial({ color: '#d1366b', emissive: '#5a0f27', transparent: true, opacity: 0.85 });
    this.badMat = new THREE.MeshStandardMaterial({ color: '#7b8592', emissive: '#222', transparent: true, opacity: 0.6 });
    this.sphere = new THREE.Mesh(new THREE.SphereGeometry(7, 24, 18), this.okMat);
    this.ring = new THREE.Mesh(new THREE.TorusGeometry(11, 0.9, 8, 40), new THREE.MeshBasicMaterial({ color: '#d1366b' }));
    this.axes = makeFrameHelper(30, 'цел', true);
    this.axes.matrixAutoUpdate = true;
    this.group.add(this.sphere, this.ring, this.axes);
    sm.robotRoot.add(this.group);

    // гизмото работи во светски координати; затоа го закачуваме на посебен „proxy“ објект
    this.proxy = new THREE.Object3D();
    sm.scene.add(this.proxy);
    this.controls = new TransformControls(sm.camera, sm.renderer.domElement);
    this.controls.setSize(0.6);
    this.controls.attach(this.proxy);
    this.helper = this.controls.getHelper ? this.controls.getHelper() : this.controls;
    sm.scene.add(this.helper);
    this.controls.addEventListener('dragging-changed', (e) => {
      sm.controls.enabled = !e.value;
      if (!e.value) this.bus.emit('target:dragend', this.value());
    });
    this.controls.addEventListener('objectChange', () => this.fromProxy());
    this.rpy = [0, 0, 0];
    this.positionOnly = false;
    window.addEventListener('keydown', (e) => {
      if (e.target.closest('input, select, textarea')) return;
      if (e.key === 'r' || e.key === 'R') this.controls.setMode(this.controls.mode === 'rotate' ? 'translate' : 'rotate');
    });
    bus.on('target:changed', (e) => { if (e.source !== 'gizmo') this.set(e.p, e.rpy); });
    bus.on('target:mode', (e) => { this.positionOnly = e.positionOnly; this.axes.visible = !e.positionOnly; });
  }

  set(p, rpy) {
    this.group.position.set(...p);
    if (rpy) { this.rpy = rpy.slice(); this.group.quaternion.setFromRotationMatrix(toMatrix4([...RfromRPY(...rpy).map((r) => [...r, 0]), [0, 0, 0, 1]])); }
    this.syncProxy();
    this.updateReach();
  }

  syncProxy() {
    this.sm.robotRoot.updateMatrixWorld(true);
    this.group.updateMatrixWorld(true);
    this.group.matrixWorld.decompose(this.proxy.position, this.proxy.quaternion, new THREE.Vector3());
  }

  fromProxy() {
    // светски -> роботски
    const inv = this.sm.robotRoot.matrixWorld.clone().invert();
    const M = new THREE.Matrix4().compose(this.proxy.position, this.proxy.quaternion, new THREE.Vector3(1, 1, 1)).premultiply(inv);
    const p = new THREE.Vector3(), q = new THREE.Quaternion();
    M.decompose(p, q, new THREE.Vector3());
    this.group.position.copy(p);
    this.group.quaternion.copy(q);
    const m = new THREE.Matrix4().makeRotationFromQuaternion(q).elements;
    const R = [[m[0], m[4], m[8]], [m[1], m[5], m[9]], [m[2], m[6], m[10]]];
    this.rpy = rpyFromR(R);
    this.bus.emit('target:changed', { ...this.value(), source: 'gizmo' });
    const now = performance.now();
    if (now - (this.lastReach || 0) > 80) { this.lastReach = now; this.updateReach(); }
  }

  value() { return { p: [this.group.position.x, this.group.position.y, this.group.position.z], rpy: this.rpy.slice() }; }

  /** Боја на маркерот: магента = достижна позиција, сива = недостижна. */
  updateReach() {
    const { p } = this.value();
    const ok = this.ik.quickReachable(p, this.getQ());
    this.sphere.material = ok ? this.okMat : this.badMat;
    this.reachable = ok;
  }

  setVisible(v) { this.group.visible = v; this.helper.visible = v; this.controls.enabled = v; }
}

/* ------------------------------------------------------------------ */
export class WorkspaceView {
  constructor(sm, model) {
    this.sm = sm; this.model = model;
    this.points = null; this.shell = null; this.data = null;
  }

  build(ws) {
    this.data = ws;
    // облак: боја според манипулабилност. Забелешка: големината на точката е во светски
    // единици (метри) — скалирањето 0.001 на robotRoot не важи за PointsMaterial.size
    const n = ws.count;
    const col = new Float32Array(n * 3);
    let mmax = 0;
    for (let i = 0; i < n; i++) mmax = Math.max(mmax, ws.manip[i]);
    const c = new THREE.Color();
    for (let i = 0; i < n; i++) {
      const t = Math.sqrt(ws.manip[i] / (mmax || 1));
      c.setHSL(0.72 - 0.62 * t, 0.85, 0.34 + 0.12 * t); // виолетова = мала, портокалова = голема манипулабилност
      col.set([c.r, c.g, c.b], 3 * i);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(ws.points, 3));
    g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    this.points = new THREE.Points(g, new THREE.PointsMaterial({ size: 0.0062, vertexColors: true, sizeAttenuation: true, transparent: true, opacity: 0.6, depthWrite: false }));
    this.points.visible = false;
    this.sm.robotRoot.add(this.points);

    // обвивка: ротационо тело од профилот (rMax(z)) во опсегот на зглобот 1
    const rows = ws.profile.rows;
    const outline = [];
    outline.push(new THREE.Vector2(0.01, rows[0].z));
    rows.forEach((r) => outline.push(new THREE.Vector2(r.rMax, r.z)));
    outline.push(new THREE.Vector2(0.01, rows[rows.length - 1].z));
    const j1 = this.model.joints[0];
    const span = j1.max - j1.min;
    const lathe = new THREE.LatheGeometry(outline, 48, 0, Math.min(2 * Math.PI, span + 2 * Math.atan2(30, 200)));
    // Lathe се врти околу Y -> го ротираме Y во Z (роботски систем)
    lathe.rotateX(Math.PI / 2);
    // по rotateX аголот φ од Lathe одговара на роботски азимут φ − 90°
    lathe.rotateZ(j1.min + Math.PI / 2 - Math.atan2(30, 200));
    this.shell = new THREE.Group();
    this.shell.add(new THREE.Mesh(lathe, new THREE.MeshStandardMaterial({ color: '#0b6e73', transparent: true, opacity: 0.12, side: THREE.DoubleSide, depthWrite: false })));
    this.shell.add(new THREE.LineSegments(new THREE.EdgesGeometry(lathe, 1), new THREE.LineBasicMaterial({ color: '#0b6e73', transparent: true, opacity: 0.22 })));
    this.shell.visible = false;
    this.sm.robotRoot.add(this.shell);
  }

  setPoints(v) { if (this.points) this.points.visible = v; }
  setShell(v) { if (this.shell) this.shell.visible = v; }
}

/* ------------------------------------------------------------------ */
export class EllipsoidView {
  constructor(sm) {
    this.mesh = new THREE.Mesh(new THREE.SphereGeometry(1, 32, 20), new THREE.MeshStandardMaterial({ color: '#0b6e73', transparent: true, opacity: 0.25, depthWrite: false }));
    this.wire = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.SphereGeometry(1, 16, 10)), new THREE.LineBasicMaterial({ color: '#0b6e73', transparent: true, opacity: 0.4 }));
    this.group = new THREE.Group();
    this.group.add(this.mesh, this.wire);
    this.group.matrixAutoUpdate = false;
    this.group.visible = false;
    sm.robotRoot.add(this.group);
  }

  /** axes: редици = сопствени вектори на Jᵥ·Jᵥᵀ; radii: сингуларни вредности (mm/rad). */
  update(ell) {
    if (!this.group.visible) return;
    const s = 0.15; // визуелна скала: 1 rad/s на зглобовите -> 0.25 * брзина (mm/s)
    const [a, b, c] = ell.axes;
    const r = ell.radii.map((v) => Math.max(0.5, v * s));
    const m = new THREE.Matrix4().set(
      a[0] * r[0], b[0] * r[1], c[0] * r[2], ell.center[0],
      a[1] * r[0], b[1] * r[1], c[1] * r[2], ell.center[1],
      a[2] * r[0], b[2] * r[1], c[2] * r[2], ell.center[2],
      0, 0, 0, 1);
    this.group.matrix.copy(m);
  }

  setVisible(v) { this.group.visible = v; }
}

/* ------------------------------------------------------------------ */
export class TrailView {
  constructor(sm, max = 4000) {
    this.max = max;
    this.pos = new Float32Array(max * 3);
    this.count = 0;
    this.geom = new THREE.BufferGeometry();
    this.geom.setAttribute('position', new THREE.BufferAttribute(this.pos, 3));
    this.geom.setDrawRange(0, 0);
    this.line = new THREE.Line(this.geom, new THREE.LineBasicMaterial({ color: '#d1366b', transparent: true, opacity: 0.85 }));
    this.line.frustumCulled = false;
    sm.robotRoot.add(this.line);
    this.enabled = true;
  }

  clear() { this.count = 0; this.geom.setDrawRange(0, 0); }

  push(p) {
    if (!this.enabled) return;
    if (this.count > 0) {
      const i = 3 * (this.count - 1);
      if (Math.hypot(p[0] - this.pos[i], p[1] - this.pos[i + 1], p[2] - this.pos[i + 2]) < 0.5) return;
    }
    if (this.count >= this.max) { this.pos.copyWithin(0, 3); this.count--; }
    this.pos.set(p, 3 * this.count);
    this.count++;
    this.geom.attributes.position.needsUpdate = true;
    this.geom.setDrawRange(0, this.count);
  }

  setVisible(v) { this.enabled = v; this.line.visible = v; if (!v) this.clear(); }
}


/* ------------------------------------------------------------------ */
/**
 * DemoProps — предмети за демо програмата: две постолја и коцка што хватачот
 * ја пренесува. Додека хватачот е затворен, коцката е закачена на последниот
 * линк (Object3D.attach го чува светскиот положај), па се движи со раката.
 */
export class DemoProps {
  constructor(sm, robotView, scene) {
    this.sm = sm;
    this.robot = robotView;
    this.S = scene;
    this.group = new THREE.Group();
    const pedMat = new THREE.MeshStandardMaterial({ color: '#8d99a6', roughness: 0.8 });
    const ped = (p) => {
      const m = new THREE.Mesh(new THREE.BoxGeometry(34, 34, scene.pedestal), pedMat);
      m.position.set(p[0], p[1], scene.pedestal / 2);
      m.castShadow = m.receiveShadow = true;
      return m;
    };
    this.group.add(ped(scene.pick), ped(scene.place));
    this.cube = new THREE.Mesh(new THREE.BoxGeometry(scene.cube, scene.cube, scene.cube),
      new THREE.MeshStandardMaterial({ color: '#0b6e73', roughness: 0.45 }));
    this.cube.castShadow = true;
    this.group.visible = false;
    sm.robotRoot.add(this.group);
    sm.robotRoot.add(this.cube);
    this.cube.visible = false;
    this.reset();
  }

  reset() {
    const { pick, pedestal, cube } = this.S;
    this.sm.robotRoot.attach(this.cube);
    this.cube.rotation.set(0, 0, Math.atan2(pick[1], pick[0]));
    this.cube.position.set(pick[0], pick[1], pedestal + cube / 2);
  }

  show(v) { this.group.visible = v; this.cube.visible = v; }

  grip(attach) {
    if (attach) {
      this.robot.linkGroups[this.robot.model.n].attach(this.cube);
    } else {
      this.sm.robotRoot.attach(this.cube);
      // коцката „паѓа“ точно на постолето
      const { place, pedestal, cube } = this.S;
      this.cube.position.z = pedestal + cube / 2;
      this.cube.rotation.x = 0; this.cube.rotation.y = 0;
      this.cube.position.x = this.cube.position.x * 0.5 + place[0] * 0.5;
      this.cube.position.y = this.cube.position.y * 0.5 + place[1] * 0.5;
    }
  }
}
