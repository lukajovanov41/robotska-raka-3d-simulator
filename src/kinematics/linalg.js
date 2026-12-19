/**
 * linalg.js — мала библиотека за линеарна алгебра (без надворешни зависности).
 *
 * Матриците се претставени како низи од редици: A[i][j].
 * Димензиите во овој проект се мали (до 6×6), па едноставните алгоритми
 * (Гаусова елиминација, еднострана Јакоби SVD) се сосема доволни и брзи.
 */

/** Нова m×n матрица исполнета со v. */
export function zeros(m, n, v = 0) {
  return Array.from({ length: m }, () => new Array(n).fill(v));
}

/** Единечна n×n матрица. */
export function eye(n) {
  const I = zeros(n, n);
  for (let i = 0; i < n; i++) I[i][i] = 1;
  return I;
}

export function transpose(A) {
  const m = A.length, n = A[0].length;
  const T = zeros(n, m);
  for (let i = 0; i < m; i++) for (let j = 0; j < n; j++) T[j][i] = A[i][j];
  return T;
}

export function matMul(A, B) {
  const m = A.length, k = B.length, n = B[0].length;
  const C = zeros(m, n);
  for (let i = 0; i < m; i++) {
    for (let p = 0; p < k; p++) {
      const a = A[i][p];
      if (a === 0) continue;
      for (let j = 0; j < n; j++) C[i][j] += a * B[p][j];
    }
  }
  return C;
}

export function matVec(A, x) {
  return A.map((row) => row.reduce((s, a, j) => s + a * x[j], 0));
}

export function add(A, B, s = 1) {
  return A.map((row, i) => row.map((a, j) => a + s * B[i][j]));
}

export function vecAdd(a, b, s = 1) { return a.map((v, i) => v + s * b[i]); }
export function vecScale(a, s) { return a.map((v) => v * s); }
export function dot(a, b) { return a.reduce((s, v, i) => s + v * b[i], 0); }
export function norm(a) { return Math.sqrt(dot(a, a)); }
export function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
export function normalize(a) { const n = norm(a); return n > 0 ? a.map((v) => v / n) : a.slice(); }

/**
 * Решава A x = b (A е n×n) со Гаусова елиминација и делумно пивотирање.
 * b може да биде вектор или матрица (повеќе десни страни).
 */
export function solve(A, b) {
  const n = A.length;
  const isVec = !Array.isArray(b[0]);
  const M = A.map((row, i) => row.concat(isVec ? [b[i]] : b[i]));
  const w = M[0].length;
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-14) throw new Error('Сингуларна матрица во solve()');
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = M[r][c] / M[c][c];
      if (f === 0) continue;
      for (let k = c; k < w; k++) M[r][k] -= f * M[c][k];
    }
  }
  const X = M.map((row, i) => row.slice(n).map((v) => v / M[i][i]));
  return isVec ? X.map((r) => r[0]) : X;
}

/** Детерминанта (LU со делумно пивотирање). */
export function det(A) {
  const n = A.length;
  const M = A.map((r) => r.slice());
  let d = 1;
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-300) return 0;
    if (p !== c) { [M[c], M[p]] = [M[p], M[c]]; d = -d; }
    d *= M[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k < n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return d;
}

/**
 * Сингуларно-вредносна декомпозиција A = U Σ Vᵀ (еднострана Јакоби метода, Hestenes).
 * Работи за произволна m×n матрица. Враќа { U (m×r), S (r), V (n×r) }, r = min(m, n),
 * сингуларните вредности се подредени опаѓачки.
 */
export function svd(A) {
  const m = A.length, n = A[0].length;
  if (m < n) {
    // за „широки“ матрици: SVD од Aᵀ и замена на U и V
    const r = svd(transpose(A));
    return { U: r.V, S: r.S, V: r.U };
  }
  const U = A.map((r) => r.slice());
  const V = eye(n);
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (let p = 0; p < n - 1; p++) {
      for (let q = p + 1; q < n; q++) {
        let alpha = 0, beta = 0, gamma = 0;
        for (let i = 0; i < m; i++) {
          alpha += U[i][p] * U[i][p];
          beta += U[i][q] * U[i][q];
          gamma += U[i][p] * U[i][q];
        }
        if (Math.abs(gamma) <= 1e-15 * Math.sqrt(alpha * beta) || gamma === 0) continue;
        off = Math.max(off, Math.abs(gamma) / Math.sqrt(alpha * beta));
        const zeta = (beta - alpha) / (2 * gamma);
        const t = Math.sign(zeta || 1) / (Math.abs(zeta) + Math.sqrt(1 + zeta * zeta));
        const c = 1 / Math.sqrt(1 + t * t), s = c * t;
        for (let i = 0; i < m; i++) {
          const up = U[i][p], uq = U[i][q];
          U[i][p] = c * up - s * uq;
          U[i][q] = s * up + c * uq;
        }
        for (let i = 0; i < n; i++) {
          const vp = V[i][p], vq = V[i][q];
          V[i][p] = c * vp - s * vq;
          V[i][q] = s * vp + c * vq;
        }
      }
    }
    if (off < 1e-13) break;
  }
  const S = [];
  for (let j = 0; j < n; j++) {
    let s = 0;
    for (let i = 0; i < m; i++) s += U[i][j] * U[i][j];
    s = Math.sqrt(s);
    S.push(s);
    for (let i = 0; i < m; i++) U[i][j] = s > 1e-300 ? U[i][j] / s : 0;
  }
  // подредување опаѓачки
  const idx = S.map((s, i) => i).sort((a, b) => S[b] - S[a]);
  return {
    U: U.map((row) => idx.map((k) => row[k])),
    S: idx.map((k) => S[k]),
    V: V.map((row) => idx.map((k) => row[k])),
  };
}

/**
 * Пригушен псевдо-инверз (Damped Least Squares, Wampler / Nakamura):
 *   J# = Jᵀ (J Jᵀ + λ² I)⁻¹
 * При λ = 0 и полн ранг е еднаков на Мур–Пенроузовиот псевдо-инверз.
 */
export function dampedPinv(J, lambda) {
  const m = J.length;
  const JT = transpose(J);
  const JJt = matMul(J, JT);
  for (let i = 0; i < m; i++) JJt[i][i] += lambda * lambda;
  // J# = Jᵀ (J Jᵀ + λ²I)⁻¹  ->  решаваме (J Jᵀ + λ²I) X = I
  const inv = solve(JJt, eye(m));
  return matMul(JT, inv);
}

/** Ранг според праг на сингуларните вредности. */
export function rank(A, tol = 1e-9) {
  return svd(A).S.filter((s) => s > tol).length;
}
