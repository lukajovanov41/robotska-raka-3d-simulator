/**
 * RobotView.js — 3Д модел на роботската рака од оригиналните STL делови.
 *
 * Хиерархија на сцената (scene graph) ја следи физичката кинематска верига од
 * robot-config.json: за секој зглоб има група поставена во точката на оската и
 * внатрешна група што ротира околу измерената оска. Деловите (STL) се закачени
 * на соодветниот линк со фиксна матрица (измерена со tools/measure_stl.py).
 *
 * Над ова се закачени и DH координатните системи {0}…{5} и системот на алатот {T}.
 * Бидејќи сцената НЕ користи DH формули, споредбата „DH FK ↔ scene graph“
 * (verifyAgainstModel) е независна проверка на кинематичкиот модел.
 */
import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import { RAD } from '../kinematics/transforms.js';

const PART_GROUP = {
  base_link: 'graphite', base_link_upper: 'part', arm_link_1: 'part', arm_link_2: 'part',
  arm_link_3: 'part', gripper_base: 'graphite',
};
const GRIPPER_FILES = ['gripper_gear_left', 'gripper_gear_right', 'gripper_part_left', 'gripper_part_right', 'gripper_link', 'gripper_sleeve'];

export class RobotView {
  constructor(sceneMgr, model, config, bus) {
    this.sm = sceneMgr;
    this.model = model;
    this.config = config;
    this.bus = bus;
    this.loader = new STLLoader();
    this.cache = new Map(); // variant -> Map(file -> geometry)
    this.meshes = new Map(); // file -> [mesh]
    this.edges = [];
    this.materials = {
      part: new THREE.MeshStandardMaterial({ color: '#f0b323', roughness: 0.55, metalness: 0.02 }),
      graphite: new THREE.MeshStandardMaterial({ color: '#363c45', roughness: 0.6, metalness: 0.1 }),
      steel: new THREE.MeshStandardMaterial({ color: '#a7b0ba', roughness: 0.4, metalness: 0.35 }),
      edge: new THREE.LineBasicMaterial({ color: '#2b2310', transparent: true, opacity: 0.28 }),
    };
    this.showEdges = true;
    this.buildHierarchy();
  }

  /* ------------------------------------------------------------------ */
  /*  Кинематска хиерархија                                              */
  /* ------------------------------------------------------------------ */
  buildHierarchy() {
    const root = this.sm.robotRoot;
    this.joints = [];
    let parent = root;
    let prev = [0, 0, 0];
    for (const j of this.model.joints) {
      const fixed = new THREE.Group();
      fixed.position.set(j.point[0] - prev[0], j.point[1] - prev[1], j.point[2] - prev[2]);
      const moving = new THREE.Group();
      moving.name = `link_${j.id}`;
      fixed.add(moving);
      parent.add(fixed);
      this.joints.push({ fixed, moving, axis: new THREE.Vector3(...j.axis).normalize() });
      parent = moving;
      prev = j.point;
    }
    this.linkGroups = [root, ...this.joints.map((j) => j.moving)];

    // DH рамки {0}..{n} и рамка на алатот {T}
    this.frameGroup = [];
    const addFrame = (parentObj, matrix4x4, label, isTool = false) => {
      const helper = makeFrameHelper(isTool ? 26 : 34, label, isTool);
      helper.matrixAutoUpdate = false;
      helper.matrix.copy(matrix4x4);
      parentObj.add(helper);
      this.frameGroup.push(helper);
      return helper;
    };
    addFrame(root, new THREE.Matrix4(), '{0}');
    this.model.dh.homeFrames.forEach((F, i) => {
      const p = this.model.joints[i].point;
      const M = toMatrix4(F);
      M.premultiply(new THREE.Matrix4().makeTranslation(-p[0], -p[1], -p[2]));
      addFrame(this.joints[i].moving, M, `{${i + 1}}`);
    });
    const last = this.model.joints[this.model.n - 1].point;
    const Mt = new THREE.Matrix4().makeTranslation(...this.model.tcpHome.map((v, k) => v - last[k]));
    this.toolHelper = addFrame(this.joints[this.model.n - 1].moving, Mt, '{T}', true);
  }

  /* ------------------------------------------------------------------ */
  /*  Вчитување на STL                                                   */
  /* ------------------------------------------------------------------ */
  async loadVariant(variantId, onProgress) {
    const v = this.config.variants.find((x) => x.id === variantId) || this.config.variants[0];
    if (!this.cache.has(v.id)) {
      const files = [...this.config.meshes.map((m) => m.file.replace('.stl', '')), ...GRIPPER_FILES];
      const geoms = new Map();
      let done = 0;
      await Promise.all(files.map(async (name) => {
        // онлајн демото ги чува STL деловите како base64 текст (хостингот не сервира .stl)
        const demo = import.meta.env.VITE_DEMO === '1';
        const url = `${import.meta.env.BASE_URL}${v.path}${name}.stl${demo ? '.txt' : ''}`;
        const res = await fetch(url);
        if (!res.ok) throw new Error(`Не може да се вчита ${url} (${res.status})`);
        const buf = demo ? Uint8Array.from(atob(await res.text()), (c) => c.charCodeAt(0)).buffer : await res.arrayBuffer();
        const geom = this.loader.parse(buf);
        geom.computeBoundingSphere();
        geoms.set(name, geom);
        done++;
        onProgress?.(done / files.length, name);
      }));
      this.cache.set(v.id, geoms);
    }
    this.applyGeometries(this.cache.get(v.id));
    this.variant = v.id;
    return v;
  }

  applyGeometries(geoms) {
    const firstTime = this.meshes.size === 0;
    if (firstTime) {
      // главни делови
      for (const m of this.config.meshes) {
        const name = m.file.replace('.stl', '');
        const mesh = this.makeMesh(geoms.get(name), this.materials[PART_GROUP[name] || 'part']);
        mesh.matrix.fromArray(m.matrix);
        mesh.name = name;
        this.linkGroups[m.link + 1].add(mesh);
        this.register(name, mesh);
      }
      // механизам на хватачот (во координати на gripper_base)
      this.gripperGroup = new THREE.Group();
      this.gripperGroup.matrixAutoUpdate = false;
      this.gripperGroup.matrix.fromArray(this.config.gripperBaseMatrix);
      this.linkGroups[this.model.n].add(this.gripperGroup);
      this.gripperParts = {};
      const add = (key, file, mat) => {
        const mesh = this.makeMesh(geoms.get(file), mat);
        mesh.name = key;
        this.gripperGroup.add(mesh);
        this.gripperParts[key] = mesh;
        this.register(file, mesh);
      };
      add('gearR', 'gripper_gear_right', this.materials.graphite);
      add('gearL', 'gripper_gear_left', this.materials.graphite);
      add('fingerR', 'gripper_part_right', this.materials.steel);
      add('fingerL', 'gripper_part_left', this.materials.steel);
      add('linkR', 'gripper_link', this.materials.steel);
      add('linkL', 'gripper_link', this.materials.steel);
      for (let i = 0; i < 4; i++) add(`sleeve${i}`, 'gripper_sleeve', this.materials.graphite);
      this.setGripper(this.config.gripper.home ?? 50);
    } else {
      for (const [file, list] of this.meshes) {
        for (const mesh of list) {
          mesh.geometry = geoms.get(file);
          const e = mesh.userData.edges;
          if (e) { e.geometry.dispose(); e.geometry = new THREE.EdgesGeometry(mesh.geometry, 28); }
        }
      }
    }
  }

  makeMesh(geom, material) {
    const mesh = new THREE.Mesh(geom, material);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = false;
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geom, 28), this.materials.edge);
    edges.raycast = () => {};
    edges.visible = this.showEdges;
    mesh.add(edges);
    mesh.userData.edges = edges;
    this.edges.push(edges);
    return mesh;
  }

  register(file, mesh) {
    if (!this.meshes.has(file)) this.meshes.set(file, []);
    this.meshes.get(file).push(mesh);
  }

  /* ------------------------------------------------------------------ */
  /*  Состојба                                                           */
  /* ------------------------------------------------------------------ */
  /** Ги поставува аглите на зглобовите (rad) во scene graph. */
  setJoints(q) {
    this.joints.forEach((j, i) => j.moving.quaternion.setFromAxisAngle(j.axis, q[i]));
  }

  /**
   * Хватач: процент на отвореност -> агол на крилцето на запчаникот φ.
   * Десниот запчаник го врти серво моторот; левиот е огледален (φL = π − φR),
   * прстите се паралелограми (ориентацијата им е константна).
   */
  setGripper(pct) {
    const g = this.config.gripper.mechanism;
    if (!this.gripperParts) return;
    const t = Math.min(100, Math.max(0, pct)) / 100;
    const phiR = (g.armAngleClosed + (g.armAngleOpen - g.armAngleClosed) * t) / RAD;
    const phiL = Math.PI - phiR;
    const Cg = g.gearCenter, Hg = g.gearArmHole;
    const alpha = Math.atan2(Hg[1] - Cg[1], Hg[0] - Cg[0]);
    const Lg = Math.hypot(Hg[0] - Cg[0], Hg[1] - Cg[1]);
    const zP = g.plateTop;
    const A = g.fingerPinA, B = g.fingerPinB;
    const M = (...ms) => ms.reduce((acc, m) => acc.multiply(m), new THREE.Matrix4());
    const T = (x, y, z = 0) => new THREE.Matrix4().makeTranslation(x, y, z);
    const Rz = (a) => new THREE.Matrix4().makeRotationZ(a);
    const Rx = (a) => new THREE.Matrix4().makeRotationX(a);
    const ang = (v) => Math.atan2(v[1], v[0]);
    const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
    const P = this.gripperParts;

    const sides = [
      { s: 'R', Pg: g.gearPivotR, Pl: g.linkPivotR, phi: phiR, flip: false },
      { s: 'L', Pg: g.gearPivotL, Pl: g.linkPivotL, phi: phiL, flip: true },
    ];
    let k = 0;
    for (const sd of sides) {
      const Fg = [sd.Pg[0] + Lg * Math.cos(sd.phi), sd.Pg[1] + Lg * Math.sin(sd.phi)];
      // запчаник: десниот е како во STL, левиот е превртен околу X
      const gear = sd.flip
        ? M(T(sd.Pg[0], sd.Pg[1], zP + 4), Rz(sd.phi + alpha), Rx(Math.PI), T(-Cg[0], -Cg[1], 0))
        : M(T(sd.Pg[0], sd.Pg[1], zP), Rz(sd.phi - alpha), T(-Cg[0], -Cg[1], 0));
      P[`gear${sd.s}`].matrix.copy(gear);
      // прст: пинот A на крилцето на запчаникот; ориентација паралелна на (Pl − Pg)
      const AB = sd.flip ? [B[0] - A[0], -(B[1] - A[1])] : sub(B, A);
      const rho = ang(sub(sd.Pl, sd.Pg)) - ang(AB);
      const finger = sd.flip
        ? M(T(Fg[0], Fg[1], g.fingerZ + 5.5), Rz(rho), Rx(Math.PI), T(-A[0], -A[1], 0))
        : M(T(Fg[0], Fg[1], g.fingerZ), Rz(rho), T(-A[0], -A[1], 0));
      P[`finger${sd.s}`].matrix.copy(finger);
      // спојница: од пивотот на основата до пинот B на прстот
      const Fl = [Fg[0] + Math.cos(rho + ang(AB)) * Math.hypot(...AB), Fg[1] + Math.sin(rho + ang(AB)) * Math.hypot(...AB)];
      const H1 = g.linkHole1;
      P[`link${sd.s}`].matrix.copy(M(T(sd.Pl[0], sd.Pl[1], g.fingerZ - 3.5), Rz(ang(sub(Fl, sd.Pl))), T(-H1[0], -H1[1], 0)));
      // чаури
      P[`sleeve${k++}`].matrix.copy(T(Fg[0], Fg[1], zP + 4));
      P[`sleeve${k++}`].matrix.copy(T(sd.Pl[0], sd.Pl[1], zP));
    }
    this.gripperPct = pct;
    const opening = 2 * Math.max(0, this.jawGap(phiR));
    this.gripperOpening = opening;
  }

  /** Приближно растојание од вилицата до средината (mm) — за приказ. */
  jawGap(phiR) {
    const g = this.config.gripper.mechanism;
    const tClosed = g.armAngleClosed / RAD, tOpen = g.armAngleOpen / RAD;
    const f = (phiR - tClosed) / (tOpen - tClosed);
    return (g.maxOpening_mm / 2) * Math.sin((f * Math.PI) / 2);
  }

  /* ------------------------------------------------------------------ */
  /*  Приказ                                                             */
  /* ------------------------------------------------------------------ */
  setFramesVisible(v) { this.frameGroup.forEach((f) => { f.visible = v; }); }
  setEdgesVisible(v) { this.showEdges = v; this.edges.forEach((e) => { e.visible = v; }); }
  setGhost(v) {
    for (const m of Object.values(this.materials)) {
      if (!m.isMeshStandardMaterial) continue;
      m.transparent = v; m.opacity = v ? 0.35 : 1; m.depthWrite = !v; m.needsUpdate = true;
    }
  }

  /** Светска (Three.js) позиција на TCP. */
  toolWorldPosition() {
    return new THREE.Vector3().setFromMatrixPosition(this.toolHelper.matrixWorld);
  }

  /**
   * Самопроверка: DH директна кинематика наспроти Three.js scene graph на N случајни пози.
   * @returns {{n, maxPos, maxRot, ms}}  максимална разлика во mm и во степени
   */
  verifyAgainstModel(N = 500, restoreQ) {
    const t0 = performance.now();
    const inv = new THREE.Matrix4();
    let maxPos = 0, maxRot = 0;
    for (let k = 0; k < N; k++) {
      const q = this.model.joints.map((j) => j.min + Math.random() * (j.max - j.min));
      this.setJoints(q);
      this.sm.robotRoot.updateMatrixWorld(true);
      inv.copy(this.sm.robotRoot.matrixWorld).invert();
      const Ms = new THREE.Matrix4().multiplyMatrices(inv, this.toolHelper.matrixWorld).toArray(); // колонски
      const T = this.model.fk(q).T;
      for (let i = 0; i < 3; i++) {
        maxPos = Math.max(maxPos, Math.abs(Ms[12 + i] - T[i][3]));
        for (let j = 0; j < 3; j++) maxRot = Math.max(maxRot, Math.abs(Ms[j * 4 + i] - T[i][j]));
      }
    }
    if (restoreQ) this.setJoints(restoreQ);
    this.sm.robotRoot.updateMatrixWorld(true);
    return { n: N, maxPos, maxRot: Math.asin(Math.min(1, maxRot)) * RAD, ms: performance.now() - t0 };
  }
}

/* ------------------------------------------------------------------ */
/*  Помошни функции                                                    */
/* ------------------------------------------------------------------ */
export function toMatrix4(T) {
  const M = new THREE.Matrix4();
  M.set(
    T[0][0], T[0][1], T[0][2], T[0][3],
    T[1][0], T[1][1], T[1][2], T[1][3],
    T[2][0], T[2][1], T[2][2], T[2][3],
    0, 0, 0, 1,
  );
  return M;
}

/** Координатен систем: X црвена, Y зелена, Z сина (секогаш видливи, над моделот). */
export function makeFrameHelper(len, label, isTool = false) {
  const g = new THREE.Group();
  const colors = ['#d23b3b', '#2e9e4f', '#2f6fe0'];
  const dirs = [new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1)];
  const r = isTool ? 0.9 : 1.1;
  dirs.forEach((d, i) => {
    const mat = new THREE.MeshBasicMaterial({ color: colors[i], depthTest: false, transparent: true, opacity: 0.95 });
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len * 0.8, 10), mat);
    const head = new THREE.Mesh(new THREE.ConeGeometry(r * 2.6, len * 0.2, 14), mat);
    shaft.position.y = len * 0.4; head.position.y = len * 0.9;
    const axis = new THREE.Group();
    axis.add(shaft, head);
    axis.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d);
    shaft.renderOrder = head.renderOrder = 10;
    g.add(axis);
  });
  const dot = new THREE.Mesh(new THREE.SphereGeometry(r * 2.2, 12, 10), new THREE.MeshBasicMaterial({ color: isTool ? '#d1366b' : '#17202a', depthTest: false }));
  dot.renderOrder = 11;
  g.add(dot);
  const div = document.createElement('div');
  div.className = 'frame-label' + (isTool ? ' tool' : '');
  div.textContent = label;
  const lab = new CSS2DObject(div);
  lab.position.set(-6, -6, 6);
  g.add(lab);
  g.userData.label = lab;
  return g;
}
