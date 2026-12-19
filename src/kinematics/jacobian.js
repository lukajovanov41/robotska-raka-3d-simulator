/**
 * jacobian.js — геометриски Јакобијан и анализа на сингуларности.
 *
 * Литература:
 *  - Craig, Introduction to Robotics, §5.7 „Jacobians“ и §5.8 „Singularities“.
 *  - Park & Lynch, Modern Robotics, §5.1 (Јакобијан), §5.3 (сингуларности), §5.4 (манипулабилност).
 *
 * За ротациски зглоб i (оска z_i низ точка o_i), колоната на Јакобијанот е:
 *     J_v,i = z_i × (p_TCP − o_i),     J_ω,i = z_i
 * така што [v; ω] = J(q) · q̇   (J е 6×5 за оваа рака со 5 зглобови).
 *
 * Бидејќи J не е квадратна, наместо det(J) ги користиме:
 *  - сингуларните вредности σ₁ ≥ … ≥ σ₅ (SVD) на нормализираниот Јакобијан,
 *  - условниот број κ = σmax / σmin и манипулабилноста w = √det(JᵀJ) = Π σᵢ (Yoshikawa),
 *  - det на квадратниот 5×5 „задачен“ Јакобијан: позиција (3) + насока на приод (2) —
 *    тоа е природниот простор на задачи за рака со 5 степени на слобода (Craig §4.3).
 */
import { cross, svd, det, transpose, matMul } from './linalg.js';
import { getP, col, RAD } from './transforms.js';

/** Геометриски Јакобијан 6×n во базниот систем (позициски редови во mm/rad). */
export function geometricJacobian(model, q) {
  const { frames, T } = model.fk(q);
  const p = getP(T);
  const J = Array.from({ length: 6 }, () => new Array(model.n).fill(0));
  frames.forEach((F, i) => {
    const z = col(F, 2);
    const o = getP(F);
    const r = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
    const v = cross(z, r);
    for (let k = 0; k < 3; k++) {
      J[k][i] = v[k];
      J[k + 3][i] = z[k];
    }
  });
  return { J, fk: { frames, T, p } };
}

/** Нумерички Јакобијан (централни разлики) — само за тестирање на аналитичкиот. */
export function numericJacobian(model, q, h = 1e-6) {
  const J = Array.from({ length: 6 }, () => new Array(model.n).fill(0));
  const T0 = model.fk(q).T;
  for (let i = 0; i < model.n; i++) {
    const qp = q.slice(); qp[i] += h;
    const qm = q.slice(); qm[i] -= h;
    const Tp = model.fk(qp).T, Tm = model.fk(qm).T;
    for (let k = 0; k < 3; k++) J[k][i] = (Tp[k][3] - Tm[k][3]) / (2 * h);
    // ω од dR/dq · Rᵀ (скью-симетрична)
    const dR = [0, 1, 2].map((a) => [0, 1, 2].map((b) => (Tp[a][b] - Tm[a][b]) / (2 * h)));
    const S = matMul(dR, transpose([0, 1, 2].map((a) => [0, 1, 2].map((b) => T0[a][b]))));
    J[3][i] = S[2][1]; J[4][i] = S[0][2]; J[5][i] = S[1][0];
  }
  return J;
}

/**
 * Целосна анализа на Јакобијанот за приказ во UI.
 * @param {RobotModel} model
 * @param {number[]} q
 * @param {object} opts  { L: карактеристична должина во mm за нормализација }
 */
export function analyzeJacobian(model, q, opts = {}) {
  const L = opts.L ?? 250; // mm ≈ досег на раката
  const { J, fk } = geometricJacobian(model, q);
  const n = model.n;
  // нормализиран Јакобијан: позициските редови / L -> бездимензионални
  const Jn = J.map((row, k) => row.map((v) => (k < 3 ? v / L : v)));
  const { S: sigma, U, V } = svd(Jn);
  const smax = sigma[0], smin = sigma[sigma.length - 1];
  const cond = smin > 1e-12 ? smax / smin : Infinity;
  const manip = sigma.reduce((a, s) => a * s, 1);

  // 5×5 задачен Јакобијан: [J_v/L ; y_Tᵀ J_ω ; z_Tᵀ J_ω]
  const yT = col(fk.T, 1), zT = col(fk.T, 2);
  const Jtask = [
    Jn[0], Jn[1], Jn[2],
    Array.from({ length: n }, (_, i) => yT[0] * J[3][i] + yT[1] * J[4][i] + yT[2] * J[5][i]),
    Array.from({ length: n }, (_, i) => zT[0] * J[3][i] + zT[1] * J[4][i] + zT[2] * J[5][i]),
  ];
  const detTask = n === 5 ? det(Jtask) : NaN;
  const sTask = svd(Jtask).S;
  const sminTask = sTask[sTask.length - 1];

  // позициски дел (3×5) -> елипсоид на манипулабилност (Park & Lynch §5.4)
  const Jv = J.slice(0, 3);
  const { U: Uv, S: Sv } = svd(Jv);

  // класификација на типот на сингуларност (геометриски услови за оваа рака)
  const types = classifySingularity(model, q, fk);
  const minS = Math.min(smin, sminTask);
  let level = 'ok';
  if (minS < (opts.singular ?? 0.02)) level = 'singular';
  else if (minS < (opts.near ?? 0.08)) level = 'near';

  return {
    J, Jn, Jtask, sigma, U, V, cond, manip, detTask, sigmaTask: sTask, sminTask,
    ellipsoid: { axes: transpose(Uv), radii: Sv, center: fk.p },
    level, types, L,
  };
}

/**
 * Геометриски услови за класичните сингуларности на оваа архитектура
 * (основа–рамо–лакт–ролна–наклон), Craig §5.8:
 *  - лакт: подлактицата е во линија со надлактицата (cos θ₃ ≈ 0) — испружена/свиткана рака;
 *  - зглоб: насоката на приод е паралелна со ролната оска (sin q₅ ≈ 0) —
 *    ротацијата q₄ веќе не ја менува насоката на приод;
 *  - рамо: центарот на зглобот лежи на цилиндарот r = d₃ околу оската на основата
 *    (X' ≈ 0) — двете решенија за основата се спојуваат.
 */
export function classifySingularity(model, q, fk) {
  const rows = model.dh.rows;
  const out = [];
  const th3 = q[2] + rows[2].offset;
  if (Math.abs(Math.cos(th3)) < 0.06) out.push({ id: 'elbow', name: 'Лакт (испружена/свиткана рака)', value: Math.abs(Math.cos(th3)) });
  if (Math.abs(Math.sin(q[4] + rows[4].offset)) < 0.06) out.push({ id: 'wrist', name: 'Зглоб (приодот ∥ ролната оска)', value: Math.abs(Math.sin(q[4])) });
  const W = getP(fk.frames[3]);
  const r2 = W[0] * W[0] + W[1] * W[1];
  const d3 = rows[2].d;
  const Xp = Math.sqrt(Math.max(0, r2 - d3 * d3));
  if (Xp < 8) out.push({ id: 'shoulder', name: 'Рамо (центарот на зглобот над оската на основата)', value: Xp });
  return out;
}

/** Форматирање на агол (за дебагирање). */
export const fmtDeg = (r) => (r * RAD).toFixed(2);
