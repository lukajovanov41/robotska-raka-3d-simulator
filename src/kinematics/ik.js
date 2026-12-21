/**
 * ik.js — инверзна кинематика: аналитичко решение + нумеричко доправање (DLS).
 *
 * Архитектура на раката (5 ротациски зглоба): основа (Z) – рамо (∥) – лакт (∥) –
 * ролна (по подлактицата) – наклон (⊥ на ролната). Оските 4 и 5 се сечат во
 * „центарот на зглобот“ W, па проблемот се дели (Pieper, Craig §4.6):
 *
 *  1) Позиција: од целната поза T_d се пресметува W = p_d − R_d·c, каде c е
 *     поместувањето на TCP од W изразено во системот на алатот.
 *     q1, q2, q3 се добиваат во затворена форма (Craig §4.7, PUMA-тип решение со
 *     страничен офсет d3): 2 решенија за основа/рамо × 2 за лакт.
 *  2) Ориентација: R_35 = Ry(θ4)·Rz(θ5); со приоритет на насоката на приод
 *     θ5 = ±acos(a_y), θ4 = atan2(a_z, −a_x) → 2 решенија (превртување на зглобот).
 *
 * Бидејќи раката има 5 СС, произволна 6D ориентација генерално не е остварлива
 * (Craig §4.3 — „manipulator subspace when n < 6“). Затоа секое аналитичко
 * решение се доправа нумерички со пригушени најмали квадрати (DLS, Park & Lynch §6.2,
 * Correll §3.5) со ПРИОРИТЕТ НА ПОЗИЦИЈАТА: позицијата се постигнува точно, а
 * ориентацијата се приближува колку што дозволува преостанатиот нул-простор
 * (task-priority, проекција во нул-просторот на позицискиот Јакобијан).
 */
import { matVec, transpose, matMul, solve, eye, norm, vecAdd } from './linalg.js';
import { getP, getR, mul3, transpose3, mulVec3, rotationError, wrapPi, DEG, RfromRPY } from './transforms.js';
import { geometricJacobian } from './jacobian.js';

const TOL_POS = 0.05;      // mm — толеранција за позиција
const TOL_ORI = 0.5 * DEG; // за „точна“ ориентација

export class IKSolver {
  constructor(model) {
    this.model = model;
    const r = model.dh.rows;
    // Проверка дали архитектурата одговара на аналитичкото решение
    const near = (a, b) => Math.abs(a - b) < 1e-6;
    this.analytic = model.n === 5 && near(r[0].alpha, 0) && near(r[0].a, 0) && near(r[1].alpha, -Math.PI / 2)
      && near(r[1].d, 0) && near(r[2].alpha, 0) && near(r[3].alpha, -Math.PI / 2) && near(r[3].a, 0)
      && near(r[4].alpha, Math.PI / 2) && near(r[4].a, 0) && near(r[4].d, 0);
    this.p = {
      d1: r[0].d, a1: r[1].a, a2: r[2].a, d3: r[2].d, d4: r[3].d,
      off: r.map((x) => x.offset),
    };
    // поместување на TCP од центарот на зглобот W, во систем на алатот: c = R_5Tᵀ p_5T
    const T5 = model.dh.tool;
    this.R5T = getR(T5);
    this.c = mulVec3(transpose3(this.R5T), getP(T5));
    // насоката на приод (X на алатот) изразена во рамката 5
    this.a5 = [this.R5T[0][0], this.R5T[1][0], this.R5T[2][0]];
    this.approachIsY5 = Math.abs(this.a5[1] - 1) < 1e-6;
  }

  /* ------------------------------------------------------------------ */
  /*  1) Аналитички дел                                                  */
  /* ------------------------------------------------------------------ */

  /** Центар на зглобот за целна поза. */
  wristCenter(p, R) {
    const Rc = mulVec3(R, this.c);
    return [p[0] - Rc[0], p[1] - Rc[1], p[2] - Rc[2]];
  }

  /**
   * Затворена форма за q1..q3 за даден центар на зглоб W.
   * @returns {{sols: Array<{th:number[], shoulder, elbow}>, reason?: string, info?: object}}
   */
  solveArm(W) {
    const { d1, a1, a2, d3, d4 } = this.p;
    const r2 = W[0] * W[0] + W[1] * W[1];
    const sols = [];
    if (r2 < d3 * d3 - 1e-9) {
      return { sols, reason: 'axis', info: { r: Math.sqrt(r2), d3 } };
    }
    let reason = null;
    let info = null;
    for (const s of [1, -1]) {
      const X = s * Math.sqrt(Math.max(0, r2 - d3 * d3));
      const th1 = Math.atan2(W[1], W[0]) - Math.atan2(d3, X);
      const A = X - a1, B = -(W[2] - d1);
      const D2 = A * A + B * B;
      const k = (a2 * a2 + d4 * d4 - D2) / (2 * a2 * d4); // = sin θ3
      if (k < -1 - 1e-9) { reason = reason || 'far'; info = { dist: Math.sqrt(D2), max: a2 + d4 }; continue; }
      if (k > 1 + 1e-9) { reason = reason || 'near'; info = { dist: Math.sqrt(D2), min: Math.abs(a2 - d4) }; continue; }
      const kk = Math.max(-1, Math.min(1, k));
      for (const e of [1, -1]) {
        const th3 = e === 1 ? Math.asin(kk) : Math.PI - Math.asin(kk);
        const u = a2 - d4 * Math.sin(th3), v = d4 * Math.cos(th3);
        const th2 = Math.atan2(B, A) - Math.atan2(v, u);
        sols.push({ th: [th1, th2, th3], shoulder: s, elbowSeed: e });
      }
    }
    return { sols, reason: sols.length ? null : reason, info };
  }

  /**
   * Аналитички семиња (сите комбинации на гранки) за целна поза (p, R).
   * Враќа зглобни вектори q (со одземени DH офсети), без проверка на ограничувања.
   */
  analyticSeeds(p, R) {
    if (!this.analytic) return { seeds: [], reason: null };
    const W = this.wristCenter(p, R);
    const arm = this.solveArm(W);
    const off = this.p.off;
    const seeds = [];
    for (const s of arm.sols) {
      const q123 = s.th.map((t, i) => wrapPi(t - off[i]));
      // R_03 од првите три зглоба
      const F = this.model.fk([...q123, 0, 0]).frames;
      const R03 = getR(F[2]);
      const a3 = mulVec3(transpose3(R03), [R[0][0], R[1][0], R[2][0]]); // посакуван приод во рамката 3
      const wrist = this.solveWrist(a3, R03, R);
      for (const w of wrist) {
        seeds.push([...q123, wrapPi(w[0] - off[3]), wrapPi(w[1] - off[4])]);
      }
    }
    return { seeds, reason: arm.reason, info: arm.info, W };
  }

  /**
   * θ4, θ5 со приоритет на насоката на приод (a3 = посакуваниот приод во рамката 3).
   * R_35 = Ry(θ4)·Rz(θ5)  ⇒  R_35·(0,1,0) = (−s5·c4, c5, s5·s4).
   */
  solveWrist(a3, R03, Rd) {
    if (!this.approachIsY5) return [[0, 0]];
    const c5 = Math.max(-1, Math.min(1, a3[1]));
    const t5 = Math.acos(c5);
    if (Math.sin(t5) < 1e-6) {
      // сингуларност на зглобот: θ4 произволно -> го избираме од целосната ориентација
      const M = mul3(transpose3(R03), mul3(Rd, transpose3(this.R5T)));
      return [[Math.atan2(M[0][2], M[2][2]), 0]];
    }
    const out = [];
    for (const sgn of [1, -1]) {
      const th5 = sgn * t5;
      const s5 = Math.sin(th5);
      const th4 = Math.atan2(a3[2] / s5, -a3[0] / s5);
      out.push([th4, th5]);
    }
    return out;
  }

  /* ------------------------------------------------------------------ */
  /*  2) Нумеричко доправање (DLS со приоритет на позицијата)            */
  /* ------------------------------------------------------------------ */

  /**
   * @param {number[]} q0  почетна вредност
   * @param {{p:number[], R?:number[][]}} target
   * @param {'pose'|'position'} mode
   */
  refine(q0, target, mode = 'pose', opts = {}) {
    const model = this.model;
    const maxIt = opts.maxIt ?? 150;
    let q = model.clamp(q0);
    let posErr = Infinity, oriErr = Infinity, it = 0, stall = 0, prevCost = Infinity;
    const n = model.n;
    for (it = 0; it < maxIt; it++) {
      const { J, fk } = geometricJacobian(model, q);
      const ep = target.p.map((v, i) => v - fk.p[i]);
      posErr = norm(ep);
      const R = getR(fk.T);
      const eo = target.R ? rotationError(target.R, R) : [0, 0, 0];
      oriErr = norm(eo);
      // Зглоб што е на граница и чекорот го турка надвор се „заклучува“ (неговата колона
      // во Јакобијанот станува 0) и чекорот се пресметува повторно со останатите зглобови.
      // Без ова, ориентацијата може да турка кон граница и да ја расипе позицијата.
      const locked = new Array(n).fill(false);
      let dq;
      for (let pass = 0; pass <= n; pass++) {
        dq = this.priorityStep(J, locked, ep, posErr, eo, mode === 'pose' && !!target.R);
        const hit = dq.findIndex((v, i) => !locked[i]
          && ((v > 0 && q[i] >= model.joints[i].max - 1e-9) || (v < 0 && q[i] <= model.joints[i].min + 1e-9)));
        if (hit < 0) break;
        locked[hit] = true;
      }
      // ограничување на чекорот
      const m = Math.max(...dq.map(Math.abs));
      const maxStep = 0.2;
      if (m > maxStep) dq = dq.map((v) => (v * maxStep) / m);
      const qn = model.clamp(q.map((v, i) => v + dq[i]));
      const stepNorm = norm(qn.map((v, i) => v - q[i]));
      q = qn;
      const cost = posErr + (mode === 'pose' ? 20 * oriErr : 0);
      if (posErr < TOL_POS && (mode !== 'pose' || oriErr < 1e-6 || stepNorm < 1e-7)) break;
      if (Math.abs(prevCost - cost) < 1e-9 && stepNorm < 1e-8) { stall++; if (stall > 5) break; } else stall = 0;
      prevCost = cost;
    }
    const fk = model.fk(q);
    posErr = norm(target.p.map((v, i) => v - fk.p[i]));
    oriErr = target.R ? norm(rotationError(target.R, fk.R)) : 0;
    return { q, posErr, oriErr, iterations: it };
  }

  /** Еден DLS чекор: позицијата е примарна, ориентацијата само во нул-просторот на позицијата. */
  priorityStep(J, locked, ep, posErr, eo, useOri) {
    const n = this.model.n;
    const free = (row) => row.map((v, j) => (locked[j] ? 0 : v));
    const Jp = J.slice(0, 3).map(free), Jo = J.slice(3, 6).map(free);
    // пригушување: поголемо кога целта е далеку (Nakamura & Hanafusa)
    const lamP = 0.5 + (posErr > 50 ? 5 : 0);
    const JpT = transpose(Jp);
    const Ap = matMul(Jp, JpT); for (let i = 0; i < 3; i++) Ap[i][i] += lamP * lamP;
    let dq = matVec(JpT, solve(Ap, ep));
    if (useOri) {
      // N = I − Jp⁺Jp (проектор во нул-просторот на позицискиот Јакобијан)
      const Ap0 = matMul(Jp, JpT); for (let i = 0; i < 3; i++) Ap0[i][i] += 1e-6;
      const P = matMul(JpT, matMul(solve(Ap0, eye(3)), Jp));
      const N = eye(n).map((row, i) => row.map((v, j) => v - P[i][j]));
      const Jt = matMul(Jo, N);
      const r = vecAdd(eo, matVec(Jo, dq), -1);
      const lamO = 0.03;
      const JtT = transpose(Jt);
      const Ao = matMul(Jt, JtT); for (let i = 0; i < 3; i++) Ao[i][i] += lamO * lamO;
      dq = vecAdd(dq, matVec(JtT, solve(Ao, r)));
    }
    return dq;
  }

  /* ------------------------------------------------------------------ */
  /*  3) Главна функција                                                 */
  /* ------------------------------------------------------------------ */

  /**
   * Решава IK и ги враќа сите различни валидни решенија.
   * @param {{p:number[], R?:number[][]}} target  позиција (mm) и ориентација (3×3)
   * @param {object} opts { mode: 'pose'|'position', current: q, orientationForSeeds: R }
   */
  solve(target, opts = {}) {
    const model = this.model;
    const mode = opts.mode || (target.R ? 'pose' : 'position');
    const current = opts.current || model.home;
    const Rseed = target.R || opts.orientationForSeeds || model.fk(current).R;
    const t0 = (typeof performance !== 'undefined' ? performance : Date).now();

    const { seeds, reason: armReason, info: armInfo, W } = this.analyticSeeds(target.p, Rseed);
    // семиња: сите аналитички гранки + тековната поза (за решение „најблиску до сегашното“)
    const allSeeds = [...seeds, current.slice()];
    // Типични насоки на приод (хоризонтално кон целта, под 45° и вертикално надолу) за да ги
    // најдеме сите гранки. Потребни се и во режим „поза“: со 5 СС бараната ориентација често
    // не е остварлива, па центарот на зглобот од неа е недостижен иако самата точка е достижна.
    const yaw = Math.atan2(target.p[1], target.p[0]);
    for (const pitch of [0, 45 * DEG, 90 * DEG, -45 * DEG]) {
      allSeeds.push(...this.analyticSeeds(target.p, RfromRPY(0, pitch, yaw)).seeds);
    }

    const raw = [];
    for (const s of allSeeds) {
      const r = this.refine(s, mode === 'pose' ? target : { p: target.p }, mode);
      raw.push(r);
      // резерва: ако со ориентацијата нема валидно решение од ова семе, важи само позицијата
      if (mode === 'pose' && (r.posErr > 0.5 || model.floorCheck(r.q).collides)) raw.push(this.refine(s, { p: target.p }, 'position'));
    }
    if (target.R) for (const r of raw) r.oriErr = norm(rotationError(target.R, model.fk(r.q).R));
    // валидност
    const valid = [];
    const rejected = { limits: 0, floor: 0, pos: 0 };
    for (const r of raw) {
      if (r.posErr > 0.5) { rejected.pos++; continue; }
      if (!model.withinLimits(r.q)) { rejected.limits++; continue; }
      if (model.floorCheck(r.q).collides) { rejected.floor++; continue; }
      valid.push(r);
    }
    // отстранување дупликати (растојание во зглобен простор < 1°)
    const uniq = [];
    for (const r of valid.sort((a, b) => a.oriErr - b.oriErr)) {
      if (!uniq.some((u) => Math.max(...u.q.map((v, i) => Math.abs(wrapPi(v - r.q[i])))) < 1 * DEG)) uniq.push(r);
    }
    let sols = uniq.map((r) => ({
      ...r,
      ...this.branchLabel(r.q),
      distance: Math.sqrt(r.q.reduce((s, v, i) => s + (v - current[i]) ** 2, 0)),
    }));
    // По едно решение за секоја гранка (рамо/лакт/зглоб). „Поза“: она со најмала грешка во
    // ориентација. „Само позиција“ (бесконечно многу решенија, 2 слободни СС): најблиското до тековната поза.
    const better = mode === 'position'
      ? (a, b) => a.distance < b.distance
      : (a, b) => a.oriErr < b.oriErr - 1e-6;
    const byBranch = new Map();
    for (const s of sols) {
      const b = byBranch.get(s.label);
      if (!b || better(s, b)) byBranch.set(s.label, s);
    }
    sols = [...byBranch.values()];
    // подредување: прво најмала грешка во ориентација (заокружено на 0.5°), потоа најблиско до тековното
    sols.sort((a, b) => (Math.round(a.oriErr / (0.5 * DEG)) - Math.round(b.oriErr / (0.5 * DEG))) || (a.distance - b.distance));
    sols.forEach((s, i) => { s.id = i; });
    const elapsed = (typeof performance !== 'undefined' ? performance : Date).now() - t0;

    if (!sols.length) {
      // најблиска (неуспешна) точка за дијагностика
      const best = raw.slice().sort((a, b) => a.posErr - b.posErr)[0];
      return {
        ok: false, mode, solutions: [], W, elapsed,
        error: this.diagnose(target, { armReason, armInfo, rejected, best, mode }),
        closest: best,
      };
    }
    return { ok: true, mode, solutions: sols, best: sols[0], W, elapsed, exactOrientation: sols[0].oriErr < TOL_ORI };
  }

  /** Ознаки за гранката на решението (рамо напред/назад, лакт горе/долу, зглоб). */
  branchLabel(q) {
    const { frames } = this.model.fk(q);
    const W = getP(frames[3]);
    const S = getP(frames[1]);
    const E = getP(frames[2]);
    const c1 = Math.cos(q[0] + this.p.off[0]), s1 = Math.sin(q[0] + this.p.off[0]);
    const toPlane = (P) => [c1 * P[0] + s1 * P[1], P[2]];
    const [sx, sz] = toPlane(S), [ex, ez] = toPlane(E), [wx, wz] = toPlane(W);
    const front = wx >= 0;
    const cr = (wx - sx) * (ez - sz) - (wz - sz) * (ex - sx);
    const elbowUp = front ? cr > 0 : cr < 0;
    const wristSign = q[4] >= 0;
    return {
      shoulder: front ? 'напред' : 'назад',
      elbow: elbowUp ? 'горе' : 'долу',
      wrist: wristSign ? 'q5 ≥ 0' : 'q5 < 0',
      label: `Рамо ${front ? 'напред' : 'назад'}, лакт ${elbowUp ? 'горе' : 'долу'}, зглоб ${wristSign ? '+' : '−'}`,
    };
  }

  /** Човечки разбирлива порака зошто целта не е достижна. */
  diagnose(target, { armReason, armInfo, rejected, best, mode }) {
    const msgs = [];
    const z = target.p[2];
    if (z < this.model.floorZ) msgs.push(`Целта е под подлогата (Z = ${(z / 1000).toFixed(3)} m).`);
    if (armReason === 'far') {
      msgs.push(`Целта е предалеку: центарот на зглобот би требало да е ${(armInfo.dist / 1000).toFixed(3)} m од рамото, а надлактицата и подлактицата заедно досегаат најмногу ${(armInfo.max / 1000).toFixed(3)} m.`);
    } else if (armReason === 'near') {
      msgs.push(`Целта е преблиску до рамото: центарот на зглобот би бил ${(armInfo.dist / 1000).toFixed(3)} m од рамото, а најмалку може ${(armInfo.min / 1000).toFixed(3)} m.`);
    } else if (armReason === 'axis') {
      msgs.push(`Центарот на зглобот е преблиску до оската на основата (r = ${(armInfo.r / 1000).toFixed(3)} m < d₃ = ${(armInfo.d3 / 1000).toFixed(4)} m).`);
    }
    if (rejected.limits && !msgs.length) msgs.push('Геометриско решение постои, но е надвор од ограничувањата на зглобовите.');
    if (rejected.floor && !msgs.length) msgs.push('Решенијата постојат, но раката би удрила во подлогата.');
    if (best && best.posErr > 0.5) {
      msgs.push(`Најблиската достижна точка е на ${(best.posErr / 1000).toFixed(3)} m од целта.`);
      const v = this.model.limitViolations(best.q);
      if (v.length) msgs.push('Зглобови на граница: ' + v.map((x) => x.name).join(', '));
    }
    if (!msgs.length) msgs.push('Раката не може да стигне до оваа точка.');
    return { title: 'Недостижна цел — надвор од работниот простор', details: msgs, reason: armReason || (rejected.limits ? 'limits' : rejected.floor ? 'floor' : 'unreachable') };
  }

  /** Брза проверка на достижност (за боење на маркерот при влечење). */
  quickReachable(p, current) {
    const r = this.refine(current, { p }, 'position', { maxIt: 40 });
    return r.posErr < 1 && !this.model.floorCheck(r.q).collides;
  }
}
