/**
 * workspace.js — пресметка на работниот простор (workspace).
 *
 * Метод: Монте Карло примероци во зглобниот простор (рамномерно во рамките на
 * ограничувањата) → директна кинематика → облак од достижни точки на TCP.
 * Се отфрлаат пози во кои раката удира во подлогата. За секоја точка се
 * пресметува и манипулабилноста (Park & Lynch §5.4) за боење.
 *
 * Обвивката (граница) се добива од облакот: во цилиндрични координати (r, z)
 * за секој појас по висина се зема максималниот и минималниот радиус, а потоа
 * профилот се ротира околу оската на основата во опсегот на зглобот 1
 * (Craig §4.2 — „workspace“ и „reachable workspace“).
 */
import { geometricJacobian } from './jacobian.js';
import { svd } from './linalg.js';

/** Детерминистички генератор на псевдо-случајни броеви (Mulberry32). */
export function mulberry32(seed) {
  let a = seed >>> 0;
  return function () {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * @returns {{points: Float32Array, manip: Float32Array, count, bounds, profile}}
 */
export function sampleWorkspace(model, opts = {}) {
  const N = opts.samples ?? 20000;
  const rnd = mulberry32(opts.seed ?? 1);
  const pts = new Float32Array(N * 3);
  const man = new Float32Array(N);
  let k = 0;
  const L = opts.L ?? 250;
  const bounds = { min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity] };
  for (let s = 0; s < N * 3 && k < N; s++) {
    const q = model.joints.map((j) => j.min + rnd() * (j.max - j.min));
    if (model.floorCheck(q).collides) continue;
    const { J, fk } = geometricJacobian(model, q);
    const p = fk.p;
    pts[3 * k] = p[0]; pts[3 * k + 1] = p[1]; pts[3 * k + 2] = p[2];
    // манипулабилност на позицискиот дел (нормализиран), брза мерка за боја
    const S = svd(J.slice(0, 3).map((r) => r.map((v) => v / L))).S;
    man[k] = S[0] * S[1] * S[2];
    for (let i = 0; i < 3; i++) {
      bounds.min[i] = Math.min(bounds.min[i], p[i]);
      bounds.max[i] = Math.max(bounds.max[i], p[i]);
    }
    k++;
  }
  const points = pts.subarray(0, 3 * k);
  const manip = man.subarray(0, k);
  return { points, manip, count: k, bounds, profile: envelopeProfile(points, opts.bins ?? 40) };
}

/**
 * Профил на обвивката во рамнината (r, z): за секој појас по z -> [rMin, rMax].
 * Се користи за ротационо тело (LatheGeometry) во сцената.
 */
export function envelopeProfile(points, bins = 40) {
  let zmin = Infinity, zmax = -Infinity;
  const n = points.length / 3;
  for (let i = 0; i < n; i++) { const z = points[3 * i + 2]; zmin = Math.min(zmin, z); zmax = Math.max(zmax, z); }
  const h = (zmax - zmin) / bins || 1;
  const rmax = new Array(bins).fill(-Infinity), rmin = new Array(bins).fill(Infinity);
  for (let i = 0; i < n; i++) {
    const x = points[3 * i], y = points[3 * i + 1], z = points[3 * i + 2];
    const b = Math.min(bins - 1, Math.floor((z - zmin) / h));
    const r = Math.hypot(x, y);
    rmax[b] = Math.max(rmax[b], r); rmin[b] = Math.min(rmin[b], r);
  }
  const prof = [];
  for (let b = 0; b < bins; b++) {
    if (!isFinite(rmax[b])) continue;
    prof.push({ z: zmin + (b + 0.5) * h, rMin: rmin[b], rMax: rmax[b] });
  }
  return { zmin, zmax, rows: prof };
}

/** Максимален досег на TCP мерен од оската на основата (од профилот). */
export function maxReach(profile) {
  return Math.max(...profile.rows.map((r) => r.rMax));
}
