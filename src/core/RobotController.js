/**
 * RobotController.js — „мозокот“ на апликацијата.
 *
 * Ја чува состојбата (агли на зглобовите, хватач), ги извршува барањата што
 * доаѓаат преку настани (од UI или од надворешното API), пресметува FK/Јакобијан,
 * управува со анимациите (траектории) и со снимањето на траекторијата.
 * Не знае ништо за DOM или Three.js — комуницира само преку EventBus.
 */
import { IKSolver } from '../kinematics/ik.js';
import { analyzeJacobian } from '../kinematics/jacobian.js';
import { jointTrajectory, cartesianTrajectory, TrajectoryRecorder, parseTrajectoryJSON } from '../kinematics/trajectory.js';
import { RAD, RfromRPY } from '../kinematics/transforms.js';

export class RobotController {
  constructor(model, bus, config) {
    this.model = model;
    this.bus = bus;
    this.config = config;
    this.ik = new IKSolver(model);
    this.q = model.home.slice();
    this.gripper = config.gripper.home ?? 50;
    this.anim = null;
    this.time = 0;
    this.recorder = new TrajectoryRecorder(model);
    this.lastIK = null;
    this.waypoints = [];
    this.speedScale = 1;

    bus.on('request:joints', (e) => this.onRequestJoints(e));
    bus.on('request:ik', (e) => this.onRequestIK(e));
    bus.on('request:follow', (e) => this.onFollow(e));
    bus.on('ik:select', (e) => this.applySolution(e.index, e.motion));
    bus.on('request:home', (e) => this.moveTo(this.model.home.slice(), { animate: e?.animate ?? true, gripper: this.config.gripper.home }));
    bus.on('request:stop', () => this.stop());
    bus.on('recorder:start', () => { this.recorder.start(this.time); this.recorder.add(this.time, this.q, this.gripper); this.emitRecorder(); });
    bus.on('recorder:stop', () => { this.recorder.stop(); this.emitRecorder(); });
    bus.on('recorder:clear', () => { this.recorder.clear(); this.emitRecorder(); });
    bus.on('waypoint:add', () => { this.waypoints.push({ q: this.q.slice(), gripper: this.gripper }); this.emitWaypoints(); });
    bus.on('waypoint:clear', () => { this.waypoints = []; this.emitWaypoints(); });
    bus.on('waypoint:play', () => this.playWaypoints());
    bus.on('trajectory:play', (e) => this.playRecorded(e.data));
    bus.on('settings:speed', (e) => { this.speedScale = e.value; });
  }

  /* ---------------------------- состојба ---------------------------- */
  state(source = 'internal') {
    const fk = this.model.fk(this.q);
    const analysis = analyzeJacobian(this.model, this.q, {
      L: this.config.singularity?.characteristicLength_mm,
      near: this.config.singularity?.warnSigma,
      singular: this.config.singularity?.singularSigma,
    });
    const floor = this.model.floorCheck(this.q);
    return { q: this.q.slice(), gripper: this.gripper, fk, analysis, floor, source, animating: !!this.anim };
  }

  emit(source) {
    this.lastState = this.state(source);
    this.bus.emit('state:changed', this.lastState);
  }

  /** Сериска (JSON) форма на состојбата — за API. */
  snapshot() {
    const s = this.lastState || this.state();
    return {
      joints: Object.fromEntries(this.model.joints.map((j, i) => [j.id, +(s.q[i] * RAD).toFixed(3)])),
      jointNames: this.model.joints.map((j) => j.name),
      gripper: +s.gripper.toFixed(1),
      position_m: s.fk.p.map((v) => +(v / 1000).toFixed(5)),
      rpy_deg: s.fk.rpy.map((v) => +(v * RAD).toFixed(3)),
      singularity: { level: s.analysis.level, sigmaMin: +Math.min(...s.analysis.sigma).toFixed(4), cond: +s.analysis.cond.toFixed(2), types: s.analysis.types.map((t) => t.id) },
      floorCollision: s.floor.collides,
      animating: !!this.anim,
    };
  }

  /* ---------------------------- барања ---------------------------- */
  onRequestJoints({ q, gripper, animate = false, duration, source = 'ui' }) {
    const target = q ? this.model.clamp(q) : this.q.slice();
    const g = gripper ?? this.gripper;
    if (animate) return this.moveTo(target, { gripper: g, duration, source });
    this.stop(false);
    this.q = target;
    this.gripper = Math.min(100, Math.max(0, g));
    this.recorder.add(this.time, this.q, this.gripper);
    this.emit(source);
    return { ok: true };
  }

  /**
   * IK барање. target: {position:[mm], rpy:[rad]} ; mode: 'pose' | 'position'.
   * Ако execute=true, раката се движи кон најдоброто решение.
   */
  onRequestIK({ target, mode = 'pose', execute = true, motion = 'joint', source = 'ui' }) {
    const R = mode === 'pose' ? RfromRPY(...target.rpy) : null;
    const res = this.ik.solve({ p: target.position, R }, {
      mode, current: this.q, orientationForSeeds: RfromRPY(...(target.rpy || [0, 0, 0])),
    });
    res.target = { p: target.position, R, rpy: target.rpy };
    res.motion = motion;
    this.lastIK = res;
    this.bus.emit('ik:result', { ...res, source });
    if (res.ok && execute) this.applySolution(0, motion);
    return res;
  }

  /**
   * „Следење во живо“: еден брз нумерички DLS чекор од тековната поза кон целта
   * (без анимација). Ако целта е недостижна, раката застанува најблиску до неа.
   */
  onFollow({ target, mode = 'pose' }) {
    this.stop(false);
    const R = mode === 'pose' ? RfromRPY(...target.rpy) : null;
    const r = this.ik.refine(this.q, R ? { p: target.position, R } : { p: target.position }, mode, { maxIt: 30 });
    if (this.model.floorCheck(r.q).collides) return;
    this.q = r.q;
    this.recorder.add(this.time, this.q, this.gripper);
    this.emit('follow');
    this.bus.emit('follow:status', { reachable: r.posErr < 1, posErr: r.posErr });
  }

  applySolution(index, motion = 'joint') {
    const res = this.lastIK;
    if (!res || !res.ok) return;
    const sol = res.solutions[index] ?? res.solutions[0];
    this.bus.emit('ik:selected', { index: sol.id });
    if (motion !== 'cartesian') { this.moveTo(sol.q, {}); return; }

    const opts = { steps: this.config.animation?.cartesianSteps ?? 120, speed: 80 * this.speedScale };
    // Крајната ориентација е онаа на избраното решение (остварлива), а не бараната, која со 5 СС може да не е.
    let ct = cartesianTrajectory(this.model, this.ik, this.q, { p: res.target.p, R: this.model.fk(sol.q).R }, { ...opts, mode: 'pose' });
    if (!ct.ok && res.mode === 'position') ct = cartesianTrajectory(this.model, this.ik, this.q, { p: res.target.p }, { ...opts, mode: 'position' });
    // Права линија не може да ја смени гранката (рамо/лакт/зглоб) без да мине низ сингуларност:
    // ако е избрано друго решение, до него се оди со движење во зглобен простор.
    const end = ct.ok ? ct.samples[ct.samples.length - 1] : null;
    const sameBranch = end && Math.max(...end.map((v, i) => Math.abs(v - sol.q[i]))) * RAD < 5;
    if (sol.id !== 0 && !sameBranch) {
      this.bus.emit('message', { level: 'warn', title: 'Избраната конфигурација не се достигнува по права линија', details: ['Премин меѓу конфигурации минува низ сингуларност — се користи зглобно движење.'] });
      this.moveTo(sol.q, {});
      return;
    }
    if (!ct.ok) {
      this.bus.emit('message', { level: 'warn', title: ct.error.title, details: ct.error.details });
      return;
    }
    this.startAnimation(ct, { label: 'Праволиниско движење' });
  }

  /** Анимирано движење во зглобен простор (quintic профил). */
  moveTo(qTarget, { gripper, duration, source = 'ui' } = {}) {
    const tr = jointTrajectory(this.q, this.model.clamp(qTarget), {
      maxSpeedDeg: (this.config.animation?.maxJointSpeed_degps ?? 90) * this.speedScale,
      duration,
    });
    const g0 = this.gripper, g1 = gripper ?? this.gripper;
    this.startAnimation(tr, { gripperFrom: g0, gripperTo: g1, source });
    return { ok: true, duration: tr.duration };
  }

  startAnimation(traj, opts = {}) {
    this.anim = { traj, t: 0, ...opts };
    this.bus.emit('anim:start', { duration: traj.duration, type: traj.type, label: opts.label });
  }

  stop(emitEvent = true) {
    if (!this.anim) return;
    this.anim = null;
    if (emitEvent) { this.bus.emit('anim:end', { stopped: true }); this.emit('stop'); }
  }

  /* ---------------------------- секвенци ---------------------------- */
  playWaypoints() {
    if (!this.waypoints.length) return;
    const seq = this.waypoints.slice();
    const next = () => {
      const wp = seq.shift();
      if (!wp) return;
      this.moveTo(wp.q, { gripper: wp.gripper });
      this.bus.once('anim:end', (e) => { if (!e.stopped) next(); });
    };
    next();
  }

  playRecorded(data) {
    const samples = parseTrajectoryJSON(data);
    if (samples.length < 2) return;
    const T = samples[samples.length - 1].t;
    const traj = {
      type: 'recorded', duration: T,
      sample: (t) => {
        let i = samples.findIndex((s) => s.t >= t);
        if (i <= 0) i = i === 0 ? 1 : samples.length - 1;
        const a = samples[i - 1], b = samples[i];
        const f = b.t > a.t ? (t - a.t) / (b.t - a.t) : 1;
        return { q: a.q.map((v, k) => v + (b.q[k] - v) * Math.min(1, Math.max(0, f))), gripper: a.gripper + (b.gripper - a.gripper) * f };
      },
    };
    // прво до почетокот, потоа репродукција
    this.moveTo(samples[0].q, { gripper: samples[0].gripper });
    this.bus.once('anim:end', (e) => { if (!e.stopped) this.startAnimation(traj, { label: 'Репродукција' }); });
  }

  /* ---------------------------- јамка ---------------------------- */
  update(dt) {
    this.time += dt;
    if (!this.anim) return;
    const a = this.anim;
    a.t = Math.min(a.traj.duration, a.t + dt);
    const s = a.traj.sample(a.t);
    this.q = s.q;
    if (s.gripper !== undefined) this.gripper = s.gripper;
    else if (a.gripperTo !== undefined) {
      const f = a.t / a.traj.duration;
      this.gripper = a.gripperFrom + (a.gripperTo - a.gripperFrom) * f;
    }
    this.recorder.add(this.time, this.q, this.gripper, s.qd);
    this.emit(a.source || 'anim');
    if (a.t >= a.traj.duration) {
      this.anim = null;
      this.bus.emit('anim:end', { stopped: false });
      this.emit('anim-end');
    }
    if (this.recorder.recording) this.emitRecorder();
  }

  emitRecorder() {
    this.bus.emit('recorder:changed', { recording: this.recorder.recording, count: this.recorder.samples.length, samples: this.recorder.samples });
  }
  emitWaypoints() { this.bus.emit('waypoints:changed', { list: this.waypoints }); }
}
