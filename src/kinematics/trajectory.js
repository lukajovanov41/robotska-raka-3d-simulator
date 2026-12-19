/**
 * trajectory.js — генерирање траектории и запис/експорт на податоци.
 *
 * Литература: Craig, Introduction to Robotics, гл. 7 „Trajectory generation“:
 *  - §7.3 шеми во зглобен простор: полином од 5-ти ред (quintic) со нулта
 *    почетна/крајна брзина и забрзување:
 *        s(τ) = 10τ³ − 15τ⁴ + 6τ⁵,   τ = t / T ∈ [0, 1]
 *        q(t) = q₀ + (q_f − q₀) · s(τ)
 *  - §7.4 шеми во Картезијански простор: права линија за позицијата и
 *    сферна интерполација (SLERP) за ориентацијата; секој примерок се решава со IK.
 */
import { RAD, quatFromR, RfromQuat, slerp, rpyFromR } from './transforms.js';

/** Нормализиран профил на позиција, брзина и забрзување за quintic полином. */
export function quintic(tau) {
  const t = Math.min(1, Math.max(0, tau));
  const t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
  return {
    s: 10 * t3 - 15 * t4 + 6 * t5,
    ds: 30 * t2 - 60 * t3 + 30 * t4,      // d s / d τ
    dds: 60 * t - 180 * t2 + 120 * t3,    // d² s / d τ²
  };
}

/**
 * Траектория во зглобен простор.
 * Траењето се пресметува од максималната брзина: врвната брзина на quintic профилот е
 * 1.875·Δq/T, па T = 1.875·max|Δq| / v_max (најмалку minDuration).
 */
export function jointTrajectory(q0, qf, opts = {}) {
  const vmax = (opts.maxSpeedDeg ?? 90) / RAD;
  const dqMax = Math.max(...q0.map((v, i) => Math.abs(qf[i] - v)));
  const T = Math.max(opts.minDuration ?? 0.4, opts.duration ?? (1.875 * dqMax) / vmax);
  return {
    type: 'joint',
    duration: T,
    sample(t) {
      const { s, ds, dds } = quintic(t / T);
      const q = q0.map((v, i) => v + (qf[i] - v) * s);
      const qd = q0.map((v, i) => ((qf[i] - v) * ds) / T);
      const qdd = q0.map((v, i) => ((qf[i] - v) * dds) / (T * T));
      return { q, qd, qdd };
    },
  };
}

/**
 * Праволиниска траекторија на TCP (Картезијански простор).
 * Однапред ја пресметува низата зглобни вектори со IK (доправање од претходниот чекор),
 * и проверува за скокови (знак за сингуларност или граница на работниот простор).
 * @returns {{ok, duration, sample, error?, samples}}
 */
export function cartesianTrajectory(model, ik, q0, target, opts = {}) {
  const steps = opts.steps ?? 120;
  const start = model.fk(q0);
  const p0 = start.p, pf = target.p;
  const qa = quatFromR(start.R), qb = quatFromR(target.R ?? start.R);
  const dist = Math.hypot(pf[0] - p0[0], pf[1] - p0[1], pf[2] - p0[2]);
  const speed = opts.speed ?? 80; // mm/s
  const T = Math.max(opts.minDuration ?? 0.6, opts.duration ?? (1.875 * dist) / speed);
  const qs = [q0.slice()];
  let q = q0.slice();
  const mode = opts.mode ?? 'pose';
  for (let k = 1; k <= steps; k++) {
    // параметар по дистанца според quintic профил (мек старт/стоп)
    const { s } = quintic(k / steps);
    const p = p0.map((v, i) => v + (pf[i] - v) * s);
    const R = RfromQuat(slerp(qa, qb, s));
    const r = ik.refine(q, mode === 'pose' ? { p, R } : { p }, mode, { maxIt: 60 });
    const jump = Math.max(...r.q.map((v, i) => Math.abs(v - q[i])));
    if (r.posErr > 1.0 || jump > 20 / RAD || model.floorCheck(r.q).collides) {
      return {
        ok: false,
        error: {
          title: 'Праволиниската патека не е изводлива',
          details: [
            r.posErr > 1.0 ? `На ${(s * 100).toFixed(0)}% од патеката точката е надвор од работниот простор (грешка ${(r.posErr / 1000).toFixed(3)} m).` :
              jump > 20 / RAD ? `На ${(s * 100).toFixed(0)}% од патеката има скок во зглобовите (близу сингуларност или граница на зглоб).` :
                `На ${(s * 100).toFixed(0)}% од патеката раката би удрила во подлогата.`,
            'Пробајте движење во зглобен простор (quintic) или поместете ја целта.',
          ],
        },
      };
    }
    q = r.q;
    qs.push(q);
  }
  return {
    ok: true,
    type: 'cartesian',
    duration: T,
    samples: qs,
    sample(t) {
      // параметарот k е веќе распореден со quintic -> тука линеарно по време
      const x = Math.min(1, Math.max(0, t / T)) * steps;
      const i = Math.min(steps - 1, Math.floor(x));
      const f = x - i;
      const q = qs[i].map((v, j) => v + (qs[i + 1][j] - v) * f);
      const dt = T / steps;
      const qd = qs[i].map((v, j) => (qs[i + 1][j] - v) / dt);
      return { q, qd, qdd: q.map(() => 0) };
    },
  };
}

/* ------------------------------------------------------------------ */
/*  Запис и експорт на траекторија                                     */
/* ------------------------------------------------------------------ */

export class TrajectoryRecorder {
  constructor(model) {
    this.model = model;
    this.samples = [];
    this.recording = false;
    this.t0 = 0;
  }
  start(now = 0) { this.samples = []; this.recording = true; this.t0 = now; }
  stop() { this.recording = false; }
  clear() { this.samples = []; }

  /** Додава примерок (време во секунди, q во радијани, хватач во %). */
  add(t, q, gripper = 0, qd = null) {
    if (!this.recording) return;
    const last = this.samples[this.samples.length - 1];
    if (last && t - this.t0 - last.t < 1e-4) return;
    const fk = this.model.fk(q);
    this.samples.push({
      t: t - this.t0,
      q: q.slice(),
      qd: qd ? qd.slice() : null,
      gripper,
      p: fk.p.slice(),
      rpy: fk.rpy.slice(),
    });
  }

  /** CSV со заглавие; позиција во m, агли во степени. */
  toCSV() {
    const names = this.model.joints.map((j) => j.id);
    const head = ['t_s', ...names.map((n) => `${n}_deg`), 'gripper_pct', 'x_m', 'y_m', 'z_m', 'roll_deg', 'pitch_deg', 'yaw_deg'];
    const lines = [head.join(',')];
    for (const s of this.samples) {
      lines.push([
        s.t.toFixed(4),
        ...s.q.map((v) => (v * RAD).toFixed(4)),
        s.gripper.toFixed(1),
        ...s.p.map((v) => (v / 1000).toFixed(6)),
        ...s.rpy.map((v) => (v * RAD).toFixed(4)),
      ].join(','));
    }
    return lines.join('\n');
  }

  /** JSON со метаподатоци + примероци. */
  toJSON() {
    return {
      robot: this.model.name,
      created: new Date().toISOString(),
      units: { time: 's', angle: 'deg', position: 'm', gripper: '%' },
      joints: this.model.joints.map((j) => ({ id: j.id, name: j.name, limits: j.limits })),
      count: this.samples.length,
      duration: this.samples.length ? this.samples[this.samples.length - 1].t : 0,
      samples: this.samples.map((s) => ({
        t: +s.t.toFixed(4),
        q: s.q.map((v) => +(v * RAD).toFixed(4)),
        gripper: +s.gripper.toFixed(1),
        position: s.p.map((v) => +(v / 1000).toFixed(6)),
        rpy: s.rpy.map((v) => +(v * RAD).toFixed(4)),
      })),
    };
  }
}

/** Вчитување на траекторија од JSON (формат од toJSON) за повторно пуштање. */
export function parseTrajectoryJSON(obj) {
  if (!obj || !Array.isArray(obj.samples)) throw new Error('Неважечка датотека за траекторија.');
  return obj.samples.map((s) => ({ t: s.t, q: s.q.map((v) => v / RAD), gripper: s.gripper ?? 50 }));
}

/** Помошна: тековни RPY во степени. */
export const rpyDeg = (R) => rpyFromR(R).map((v) => v * RAD);
