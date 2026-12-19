/**
 * transforms.js — хомогени трансформации 4×4, ротации и ориентација (Roll-Pitch-Yaw).
 *
 * Конвенции (Craig, Introduction to Robotics, 3rd ed., гл. 2):
 *  - 4×4 матрица T = [R p; 0 1], R е 3×3 ротација, p е позиција.
 *  - Ориентацијата се прикажува како Roll-Pitch-Yaw (ZYX Ојлерови агли, Craig §2.8):
 *        R = Rz(yaw) · Ry(pitch) · Rx(roll)
 *    Roll е ротација околу X-оската на алатот (насоката на приод на хватачот),
 *    Pitch околу Y, Yaw околу Z. Во почетна поза R = I, па Roll = Pitch = Yaw = 0.
 */
import { cross, dot, norm } from './linalg.js';

export const DEG = Math.PI / 180;
export const RAD = 180 / Math.PI;

export function identity4() {
  return [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
}

export function mul4(A, B) {
  const C = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 1]];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 4; j++) {
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] + (j === 3 ? A[i][3] : 0);
    }
  }
  return C;
}

/** Множење на повеќе трансформации одлево надесно. */
export function chain(...Ts) {
  return Ts.reduce((acc, T) => mul4(acc, T), identity4());
}

export function rotX(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]];
}
export function rotY(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]];
}
export function rotZ(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
}
export function trans(x, y, z) {
  return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]];
}

/** Ротација за агол a околу единечна оска k (Родригесова формула, Craig §2.8). */
export function rotAxis(k, a) {
  const [x, y, z] = k;
  const c = Math.cos(a), s = Math.sin(a), v = 1 - c;
  return [
    [x * x * v + c, x * y * v - z * s, x * z * v + y * s, 0],
    [x * y * v + z * s, y * y * v + c, y * z * v - x * s, 0],
    [x * z * v - y * s, y * z * v + x * s, z * z * v + c, 0],
    [0, 0, 0, 1],
  ];
}

export function fromRp(R, p) {
  return [
    [R[0][0], R[0][1], R[0][2], p[0]],
    [R[1][0], R[1][1], R[1][2], p[1]],
    [R[2][0], R[2][1], R[2][2], p[2]],
    [0, 0, 0, 1],
  ];
}
export function getR(T) { return [T[0].slice(0, 3), T[1].slice(0, 3), T[2].slice(0, 3)]; }
export function getP(T) { return [T[0][3], T[1][3], T[2][3]]; }
export function col(T, j) { return [T[0][j], T[1][j], T[2][j]]; }

/** Инверз на крута трансформација: [Rᵀ, -Rᵀp]. */
export function invRigid(T) {
  const R = getR(T), p = getP(T);
  const Rt = [[R[0][0], R[1][0], R[2][0]], [R[0][1], R[1][1], R[2][1]], [R[0][2], R[1][2], R[2][2]]];
  const q = Rt.map((r) => -(r[0] * p[0] + r[1] * p[1] + r[2] * p[2]));
  return fromRp(Rt, q);
}

export function applyPoint(T, p) {
  return [0, 1, 2].map((i) => T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2] + T[i][3]);
}
export function applyDir(T, v) {
  return [0, 1, 2].map((i) => T[i][0] * v[0] + T[i][1] * v[1] + T[i][2] * v[2]);
}

export function mul3(A, B) {
  return [0, 1, 2].map((i) => [0, 1, 2].map((j) => A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j]));
}
export function transpose3(R) { return [0, 1, 2].map((i) => [R[0][i], R[1][i], R[2][i]]); }
export function mulVec3(R, v) { return [0, 1, 2].map((i) => R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2]); }

/**
 * Roll-Pitch-Yaw (ZYX) од ротациона матрица (Craig, eq. 2.66).
 * Враќа [roll, pitch, yaw] во радијани. Кај gimbal lock (pitch = ±90°) се зема yaw = 0.
 */
export function rpyFromR(R) {
  const cp = Math.hypot(R[0][0], R[1][0]);
  const pitch = Math.atan2(-R[2][0], cp);
  let roll, yaw;
  if (cp > 1e-9) {
    yaw = Math.atan2(R[1][0], R[0][0]);
    roll = Math.atan2(R[2][1], R[2][2]);
  } else {
    yaw = 0;
    roll = Math.sign(pitch) * Math.atan2(R[0][1], R[1][1]);
  }
  return [roll, pitch, yaw];
}

/** Ротациона матрица од Roll-Pitch-Yaw: R = Rz(yaw) Ry(pitch) Rx(roll). */
export function RfromRPY(roll, pitch, yaw) {
  return getR(chain(rotZ(yaw), rotY(pitch), rotX(roll)));
}

/**
 * Грешка во ориентација како вектор оска·агол (во базен систем):
 *   e_o = θ·k, каде R_err = R_d · Rᵀ е ротацијата што ја носи R во R_d.
 * Тоа е компатибилно со аголната брзина ω од геометрискиот Јакобијан.
 */
export function rotationError(Rd, R) {
  const E = mul3(Rd, transpose3(R));
  const tr = E[0][0] + E[1][1] + E[2][2];
  const cosA = Math.min(1, Math.max(-1, (tr - 1) / 2));
  const angle = Math.acos(cosA);
  const v = [E[2][1] - E[1][2], E[0][2] - E[2][0], E[1][0] - E[0][1]];
  if (angle < 1e-9) return [0, 0, 0];
  if (Math.PI - angle < 1e-6) {
    // околу 180°: оската од дијагоналата
    const k = [Math.sqrt(Math.max(0, (E[0][0] + 1) / 2)), Math.sqrt(Math.max(0, (E[1][1] + 1) / 2)), Math.sqrt(Math.max(0, (E[2][2] + 1) / 2))];
    if (E[0][1] < 0) k[1] = -k[1];
    if (E[0][2] < 0) k[2] = -k[2];
    return k.map((x) => x * angle);
  }
  const s = angle / (2 * Math.sin(angle));
  return v.map((x) => x * s);
}

/** Агол (рад) помеѓу две ориентации. */
export function angleBetween(R1, R2) {
  return norm(rotationError(R1, R2));
}

/** Кватернион [w,x,y,z] од ротациона матрица. */
export function quatFromR(R) {
  const tr = R[0][0] + R[1][1] + R[2][2];
  let w, x, y, z;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    w = s / 4; x = (R[2][1] - R[1][2]) / s; y = (R[0][2] - R[2][0]) / s; z = (R[1][0] - R[0][1]) / s;
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    const s = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2;
    w = (R[2][1] - R[1][2]) / s; x = s / 4; y = (R[0][1] + R[1][0]) / s; z = (R[0][2] + R[2][0]) / s;
  } else if (R[1][1] > R[2][2]) {
    const s = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2;
    w = (R[0][2] - R[2][0]) / s; x = (R[0][1] + R[1][0]) / s; y = s / 4; z = (R[1][2] + R[2][1]) / s;
  } else {
    const s = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2;
    w = (R[1][0] - R[0][1]) / s; x = (R[0][2] + R[2][0]) / s; y = (R[1][2] + R[2][1]) / s; z = s / 4;
  }
  return [w, x, y, z];
}

export function RfromQuat([w, x, y, z]) {
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
}

/** Сферна линеарна интерполација на кватерниони (Shoemake). */
export function slerp(q0, q1, t) {
  let d = dot(q0, q1);
  let b = q1;
  if (d < 0) { d = -d; b = q1.map((v) => -v); }
  if (d > 0.9995) {
    const r = q0.map((v, i) => v + t * (b[i] - v));
    const n = norm(r);
    return r.map((v) => v / n);
  }
  const th = Math.acos(d), s = Math.sin(th);
  const w0 = Math.sin((1 - t) * th) / s, w1 = Math.sin(t * th) / s;
  return q0.map((v, i) => w0 * v + w1 * b[i]);
}

/** Агол со знак од вектор a до вектор b околу оската n (сите во ℝ³). */
export function signedAngle(a, b, n) {
  return Math.atan2(dot(cross(a, b), n), dot(a, b));
}

/** Сведување на агол во интервалот (-π, π]. */
export function wrapPi(a) {
  let x = (a + Math.PI) % (2 * Math.PI);
  if (x < 0) x += 2 * Math.PI;
  return x - Math.PI;
}
