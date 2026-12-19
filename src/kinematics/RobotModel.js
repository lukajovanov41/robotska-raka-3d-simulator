/**
 * RobotModel.js — математички модел на роботската рака (без Three.js).
 *
 * Содржи:
 *  - физичка кинематска верига (оски на зглобовите измерени од STL, URDF-стил),
 *  - модифицирана DH табела (Craig) изведена од физичката верига,
 *  - директна кинематика (FK) → позиција и ориентација (Roll-Pitch-Yaw) на алатот,
 *  - ограничувања на зглобовите и проверка за судир со подлогата.
 *
 * Сите должини се во милиметри (mm), аглите внатрешно во радијани.
 */
import { DEG, RAD, identity4, mul4, trans, rotAxis, getP, getR, rpyFromR, applyPoint, col, invRigid } from './transforms.js';
import { deriveModifiedDH, fkDH } from './dh.js';

export class RobotModel {
  /** @param {object} config  содржина на robot-config.json */
  constructor(config) {
    this.config = config;
    this.name = config.name;
    this.joints = config.joints.map((j) => ({
      ...j,
      axis: j.axis.slice(),
      point: j.point.slice(),
      min: j.limits[0] * DEG,
      max: j.limits[1] * DEG,
      home: (j.home ?? 0) * DEG,
    }));
    this.n = this.joints.length;
    this.names = this.joints.map((j) => j.name);
    this.tcpHome = config.tcpHome.slice();
    // поза на алатот во почетна поза: позиција = TCP, ориентација = I (X = насока на приод)
    this.T0toolHome = trans(...this.tcpHome);
    const derived = deriveModifiedDH(this.joints, this.T0toolHome);
    this.dh = { rows: derived.rows, tool: derived.tool, homeFrames: derived.frames };
    this.floorZ = config.floor?.z ?? 0;
    this.home = this.joints.map((j) => j.home);
  }

  /* ---------------------------- директна кинематика ---------------------------- */

  /**
   * FK преку DH табелата.
   * @returns {{frames, T, p, R, rpy}}  frames[i] = ^0T_{i+1}; T = ^0T_tool
   */
  fk(q) {
    const { frames, tool } = fkDH(this.dh.rows, q, this.dh.tool);
    const R = getR(tool);
    return { frames, T: tool, p: getP(tool), R, rpy: rpyFromR(R) };
  }

  /**
   * FK преку физичката верига (URDF-стил): T = Π Trans(p_i − p_{i−1}) · Rot(оска_i, q_i).
   * Независна од DH — служи за проверка дека DH табелата е точно изведена.
   * @returns {{links: number[][][], T: number[][]}}
   */
  fkPhysical(q) {
    let T = identity4();
    let prev = [0, 0, 0];
    const links = [];
    this.joints.forEach((j, i) => {
      const d = j.point.map((v, k) => v - prev[k]);
      T = mul4(mul4(T, trans(...d)), rotAxis(j.axis, q[i]));
      links.push(T);
      prev = j.point;
    });
    const last = this.joints[this.n - 1].point;
    const Ttool = mul4(T, trans(...this.tcpHome.map((v, k) => v - last[k])));
    return { links, T: Ttool };
  }

  /* ---------------------------- ограничувања ---------------------------- */

  withinLimits(q, tol = 1e-6) {
    return this.joints.every((j, i) => q[i] >= j.min - tol && q[i] <= j.max + tol);
  }

  clamp(q) {
    return q.map((v, i) => Math.min(this.joints[i].max, Math.max(this.joints[i].min, v)));
  }

  /** Список на зглобови надвор од ограничувањата (за пораки за грешка). */
  limitViolations(q) {
    const out = [];
    this.joints.forEach((j, i) => {
      if (q[i] < j.min - 1e-6 || q[i] > j.max + 1e-6) {
        out.push({ index: i, name: j.name, value: q[i] * RAD, min: j.limits[0], max: j.limits[1] });
      }
    });
    return out;
  }

  /**
   * Карактеристични точки на раката (за проверка на судир со подлогата):
   * потеклата на DH рамките, TCP и приближни крајни точки на прстите/хватачот.
   */
  keyPoints(q) {
    const { frames, T } = this.fk(q);
    const pts = frames.map((F) => getP(F));
    const g = this.config.gripperEnvelope || [];
    for (const local of g) pts.push(applyPoint(T, local));
    pts.push(getP(T));
    return pts;
  }

  /** Најниска точка (mm) и дали раката влегува во подлогата. */
  floorCheck(q, margin = 0) {
    const pts = this.keyPoints(q);
    const minZ = Math.min(...pts.slice(1).map((p) => p[2]));
    return { minZ, collides: minZ < this.floorZ + margin };
  }

  /** Почетна (home) поза во степени, за приказ. */
  get homeDeg() { return this.home.map((v) => v * RAD); }

  /** Помошни: позиција на рамото (оска 2) во базен систем за дадено q1. */
  shoulderPoint(q1 = 0) {
    const { frames } = fkDH(this.dh.rows, [q1, 0, 0, 0, 0], this.dh.tool);
    return getP(frames[1]);
  }

  /** Тековна алатка (TCP) изразена во рамката на последниот линк. */
  get toolOffset() { return getP(this.dh.tool); }

  /** Насока на приод (X оска на алатот) во базен систем. */
  approach(q) { return col(this.fk(q).T, 0); }

  /** Inverse of tool transform (корисно во IK). */
  get toolInv() { return invRigid(this.dh.tool); }
}
