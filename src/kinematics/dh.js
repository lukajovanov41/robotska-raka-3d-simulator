/**
 * dh.js — Денавит–Хартенберг параметри во МОДИФИЦИРАНА (Craig) конвенција.
 *
 * Литература: J. J. Craig, Introduction to Robotics, 3rd ed.,
 *   §3.4 „Convention for affixing frames to links“ и §3.5, равенка (3.6):
 *
 *     ^{i-1}T_i = Rx(α_{i-1}) · Dx(a_{i-1}) · Rz(θ_i) · Dz(d_i)
 *
 *   a_{i-1} – растојание од Z_{i-1} до Z_i мерено по X_{i-1}
 *   α_{i-1} – агол од Z_{i-1} до Z_i околу X_{i-1}
 *   d_i     – растојание од X_{i-1} до X_i мерено по Z_i
 *   θ_i     – агол од X_{i-1} до X_i околу Z_i   (θ_i = q_i + офсет_i)
 *
 * Табелата НЕ е рачно внесена: се изведува автоматски од оските на зглобовите
 * измерени од STL моделот (функција deriveModifiedDH), а потоа се проверува
 * дека дава иста поза како физичкиот модел (тестови + „Самопроверка“ во апликацијата).
 */
import { cross, dot, norm, normalize, vecAdd, vecScale } from './linalg.js';
import { rotX, rotZ, trans, chain, mul4, invRigid, identity4, fromRp, signedAngle } from './transforms.js';

/** Трансформација на еден линк според равенка (3.6) кај Craig. */
export function linkTransform(alphaPrev, aPrev, d, theta) {
  return chain(rotX(alphaPrev), trans(aPrev, 0, 0), rotZ(theta), trans(0, 0, d));
}

/**
 * Директна кинематика од DH табела.
 * @param {Array} rows  [{alpha, a, d, offset}] (агли во радијани, должини во mm)
 * @param {number[]} q  зглобни агли (rad)
 * @param {number[][]} tool  ^nT_tool (4×4)
 * @returns {{frames: number[][][], tool: number[][]}} frames[i] = ^0T_{i+1}
 */
export function fkDH(rows, q, tool = identity4()) {
  const frames = [];
  let T = identity4();
  rows.forEach((r, i) => {
    T = mul4(T, linkTransform(r.alpha, r.a, r.d, q[i] + r.offset));
    frames.push(T);
  });
  return { frames, tool: mul4(T, tool) };
}

/* ------------------------------------------------------------------ */
/*  Автоматско изведување на DH параметри од оските на зглобовите      */
/* ------------------------------------------------------------------ */

const EPS = 1e-7;

/** Најблиски точки меѓу две прави (p1 + s·u, p2 + t·v). */
function closestPoints(p1, u, p2, v) {
  const w0 = vecAdd(p1, p2, -1);
  const a = dot(u, u), b = dot(u, v), c = dot(v, v), d = dot(u, w0), e = dot(v, w0);
  const den = a * c - b * b;
  if (Math.abs(den) < EPS) return null; // паралелни
  const s = (b * e - c * d) / den, t = (a * e - b * d) / den;
  return [vecAdd(p1, vecScale(u, s)), vecAdd(p2, vecScale(v, t))];
}

/** Проекција на точка на права. */
function projectOnLine(x, p, u) {
  return vecAdd(p, vecScale(u, dot(vecAdd(x, p, -1), u)));
}

/**
 * Изведување на модифицирана DH табела (Craig §3.4) од физичките оски.
 * @param {Array<{point:number[], axis:number[]}>} joints  оски на ротациските зглобови
 *        во почетна поза (q = 0), изразени во базниот систем {0}.
 *        Се претпоставува дека оската 1 е Z-оската на {0} и минува низ координатниот почеток.
 * @param {number[][]} T0tool  поза на алатот (TCP) во почетна поза, 4×4.
 * @returns {{rows, tool, frames}}  DH редици, ^nT_tool и DH рамки во почетна поза.
 */
export function deriveModifiedDH(joints, T0tool) {
  const n = joints.length;
  const z = joints.map((j) => normalize(j.axis));
  const p = joints.map((j) => j.point);
  // рамка {0}: светскиот систем; x0 = X
  let xPrev = [1, 0, 0];
  let oPrev = [0, 0, 0];
  let zPrev = [0, 0, 1];
  let aPrevLen = 0; // a_{i-1}
  let alphaPrev = 0; // α_{i-1}
  const rows = [];
  const frames = [];
  if (Math.abs(dot(z[0], [0, 0, 1]) - 1) > 1e-6 || norm(cross(p[0], [0, 0, 1])) > 1e-6) {
    throw new Error('Оската 1 мора да биде Z-оската на базниот систем.');
  }
  for (let i = 0; i < n; i++) {
    const zi = z[i];
    // точка каде правата X_{i-1} ја сече оската i
    const footPrev = vecAdd(oPrev, vecScale(xPrev, aPrevLen));
    const footOnAxis = projectOnLine(footPrev, p[i], zi);
    let oi, xi, ai = 0, alphai = 0;
    if (i < n - 1) {
      const zn = z[i + 1];
      const cp = cross(zi, zn);
      if (norm(cp) < 1e-6) {
        // паралелни (или колинеарни) оски: потеклото го избираме така што d_i = 0
        oi = footOnAxis;
        const onNext = projectOnLine(oi, p[i + 1], zn);
        const v = vecAdd(onNext, oi, -1);
        ai = norm(v);
        xi = ai > 1e-6 ? normalize(v) : xPrev.slice();
      } else {
        const cl = closestPoints(p[i], zi, p[i + 1], zn);
        const v = vecAdd(cl[1], cl[0], -1);
        ai = norm(v);
        oi = cl[0];
        if (ai > 1e-6) {
          xi = normalize(v);
        } else {
          // оските се сечат: X_i = ±(Z_i × Z_{i+1}); знакот така што θ офсетот е најмал
          xi = normalize(cp);
          if (dot(xi, xPrev) < 0) xi = vecScale(xi, -1);
        }
      }
      alphai = signedAngle(zi, zn, xi);
    } else {
      // последна рамка: X_n = X_{n-1} во почетна поза, d_n = 0 (Craig §3.4)
      oi = footOnAxis;
      xi = vecAdd(xPrev, vecScale(zi, -dot(xPrev, zi)));
      xi = norm(xi) > 1e-6 ? normalize(xi) : xPrev.slice();
    }
    const d = dot(vecAdd(oi, footOnAxis, -1), zi) + dot(vecAdd(footOnAxis, footPrev, -1), zi);
    const offset = signedAngle(xPrev, xi, zi);
    rows.push({ alpha: alphaPrev, a: aPrevLen, d, offset });
    const yi = cross(zi, xi);
    frames.push(fromRp([[xi[0], yi[0], zi[0]], [xi[1], yi[1], zi[1]], [xi[2], yi[2], zi[2]]], oi));
    xPrev = xi; oPrev = oi; zPrev = zi; aPrevLen = ai; alphaPrev = alphai;
  }
  const tool = mul4(invRigid(frames[n - 1]), T0tool);
  // чистење на нумерички шум (≈0 -> 0)
  const clean = (v) => (Math.abs(v) < 1e-9 ? 0 : v);
  rows.forEach((r) => { for (const k of Object.keys(r)) r[k] = clean(r[k]); });
  return { rows, tool: tool.map((r) => r.map(clean)), frames };
}
