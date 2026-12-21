/**
 * Тестови за кинематичкиот модул (без прелистувач и без Three.js).
 * Стартување:  npm test   (Node вграден test runner)
 */
import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { RobotModel } from '../src/kinematics/RobotModel.js';
import { IKSolver } from '../src/kinematics/ik.js';
import { geometricJacobian, numericJacobian, analyzeJacobian } from '../src/kinematics/jacobian.js';
import { svd, matMul, transpose, det, dampedPinv } from '../src/kinematics/linalg.js';
import { RfromRPY, rpyFromR, angleBetween, DEG, RAD, getP } from '../src/kinematics/transforms.js';
import { quintic, jointTrajectory, cartesianTrajectory, TrajectoryRecorder } from '../src/kinematics/trajectory.js';
import { sampleWorkspace, mulberry32 } from '../src/kinematics/workspace.js';
import { EventBus } from '../src/core/EventBus.js';
import { RobotController } from '../src/core/RobotController.js';

const config = JSON.parse(fs.readFileSync(new URL('../public/config/robot-config.json', import.meta.url)));
const model = new RobotModel(config);
const ik = new IKSolver(model);
const rnd = mulberry32(12345);
const randomQ = () => model.joints.map((j) => j.min + rnd() * (j.max - j.min));
const randomSafeQ = () => { for (;;) { const q = randomQ(); if (!model.floorCheck(q).collides) return q; } };

test('DH табела: изведена од STL оските, очекувана структура', () => {
  const r = model.dh.rows;
  assert.equal(r.length, 5);
  const near = (a, b, t = 0.05) => assert.ok(Math.abs(a - b) < t, `${a} ≈ ${b}`);
  near(r[0].d, 90.21); near(r[1].a, 23.14); near(r[1].alpha * RAD, -90, 1e-6);
  near(r[2].a, 113.11); near(r[2].d, 15.25); near(r[3].d, 126.3);
  near(r[3].alpha * RAD, -90, 1e-6); near(r[4].alpha * RAD, 90, 1e-6);
  near(r[1].offset * RAD, -90, 1e-6);
});

test('FK: почетна поза = измерениот TCP, Roll=Pitch=Yaw=0', () => {
  const f = model.fk(model.home);
  f.p.forEach((v, i) => assert.ok(Math.abs(v - config.tcpHome[i]) < 1e-9));
  f.rpy.forEach((v) => assert.ok(Math.abs(v) < 1e-12));
});

test('FK: DH модел = физичка верига (URDF) на 1000 случајни пози', () => {
  let maxP = 0, maxR = 0;
  for (let k = 0; k < 1000; k++) {
    const q = randomQ();
    const a = model.fk(q).T, b = model.fkPhysical(q).T;
    for (let i = 0; i < 3; i++) {
      maxP = Math.max(maxP, Math.abs(a[i][3] - b[i][3]));
      for (let j = 0; j < 3; j++) maxR = Math.max(maxR, Math.abs(a[i][j] - b[i][j]));
    }
  }
  assert.ok(maxP < 1e-9, `позициска разлика ${maxP} mm`);
  assert.ok(maxR < 1e-12, `ротациска разлика ${maxR}`);
});

test('Јакобијан: аналитички = нумерички (централни разлики)', () => {
  for (let k = 0; k < 50; k++) {
    const q = randomQ();
    const { J } = geometricJacobian(model, q);
    const Jn = numericJacobian(model, q);
    for (let i = 0; i < 6; i++) for (let j = 0; j < 5; j++) {
      const tol = i < 3 ? 1e-4 : 1e-6;
      assert.ok(Math.abs(J[i][j] - Jn[i][j]) < tol, `J[${i}][${j}] ${J[i][j]} vs ${Jn[i][j]}`);
    }
  }
});

test('Сингуларност: испружена рака (q3 = −90°) -> det(J_задача) = 0', () => {
  const A = analyzeJacobian(model, [0, 0, -90 * DEG, 0, 30 * DEG]);
  assert.ok(Math.abs(A.detTask) < 1e-9);
  assert.equal(A.level, 'singular');
  assert.ok(A.types.some((t) => t.id === 'elbow'));
  const B = analyzeJacobian(model, [0, 20 * DEG, -30 * DEG, 10 * DEG, 40 * DEG]);
  assert.equal(B.level, 'ok');
});

test('IK (позиција + ориентација): обратна проверка на 300 случајни пози', () => {
  let fails = 0, worstP = 0, worstO = 0;
  for (let k = 0; k < 300; k++) {
    const q = randomSafeQ();
    const t = model.fk(q);
    const r = ik.solve({ p: t.p, R: t.R }, { current: model.home });
    if (!r.ok) { fails++; continue; }
    for (const s of r.solutions) {
      const f = model.fk(s.q);
      worstP = Math.max(worstP, Math.hypot(...f.p.map((v, i) => v - t.p[i])));
      assert.ok(model.withinLimits(s.q));
    }
    worstO = Math.max(worstO, r.best.oriErr);
  }
  assert.equal(fails, 0);
  assert.ok(worstP < 0.5, `позициска грешка ${worstP} mm`);
  assert.ok(worstO * RAD < 0.5, `ориентациска грешка ${worstO * RAD}°`);
});

test('IK (само позиција): обратна проверка', () => {
  for (let k = 0; k < 100; k++) {
    const q = randomSafeQ();
    const t = model.fk(q);
    const r = ik.solve({ p: t.p }, { mode: 'position', current: model.home });
    assert.ok(r.ok);
    const f = model.fk(r.best.q);
    assert.ok(Math.hypot(...f.p.map((v, i) => v - t.p[i])) < 0.5);
  }
});

test('IK: повеќе решенија (лакт горе/долу) за иста цел', () => {
  const q = [10 * DEG, 30 * DEG, -70 * DEG, 0, 30 * DEG];
  const t = model.fk(q);
  const r = ik.solve({ p: t.p, R: t.R }, { current: model.home });
  assert.ok(r.ok);
  assert.ok(r.solutions.length >= 2, `решенија: ${r.solutions.length}`);
  const labels = new Set(r.solutions.map((s) => s.elbow));
  assert.ok(labels.has('горе') && labels.has('долу'));
});

test('IK: цел надвор од работниот простор -> јасна порака', () => {
  const r = ik.solve({ p: [800, 0, 200], R: RfromRPY(0, 0, 0) }, { current: model.home });
  assert.equal(r.ok, false);
  assert.match(r.error.title, /надвор од работниот простор/);
  assert.ok(r.error.details.some((d) => /предалеку|Најблиската/.test(d)));
  const r2 = ik.solve({ p: [150, 0, -50] }, { mode: 'position', current: model.home });
  assert.equal(r2.ok, false);
  assert.ok(r2.error.details.some((d) => /под подлогата/.test(d)));
});

test('RPY: R -> RPY -> R', () => {
  for (let k = 0; k < 200; k++) {
    const rpy = [(rnd() * 2 - 1) * Math.PI, (rnd() * 2 - 1) * 1.5, (rnd() * 2 - 1) * Math.PI];
    const R = RfromRPY(...rpy);
    const back = RfromRPY(...rpyFromR(R));
    assert.ok(angleBetween(R, back) < 1e-9);
  }
});

test('SVD и детерминанта', () => {
  const A = [[2, 0, 1], [1, 3, 0], [0, 1, 4], [1, 1, 1], [0, 2, 1], [3, 0, 0]];
  const { U, S, V } = svd(A);
  const US = U.map((r) => r.map((v, j) => v * S[j]));
  const B = matMul(US, transpose(V));
  A.forEach((r, i) => r.forEach((v, j) => assert.ok(Math.abs(v - B[i][j]) < 1e-10)));
  assert.ok(S[0] >= S[1] && S[1] >= S[2]);
  assert.ok(Math.abs(det([[1, 2], [3, 4]]) + 2) < 1e-12);
  const P = dampedPinv([[1, 0, 0], [0, 2, 0]], 0);
  assert.ok(Math.abs(P[1][1] - 0.5) < 1e-12);
});

test('Траекторија: quintic гранични услови и запис/CSV', () => {
  const a = quintic(0), b = quintic(1);
  assert.equal(a.s, 0); assert.equal(b.s, 1);
  assert.ok(Math.abs(a.ds) < 1e-12 && Math.abs(b.ds) < 1e-12 && Math.abs(b.dds) < 1e-9);
  const tr = jointTrajectory(model.home, [0.5, 0.2, -0.3, 0.1, 0.4], { maxSpeedDeg: 90 });
  const end = tr.sample(tr.duration).q;
  assert.ok(Math.abs(end[0] - 0.5) < 1e-12);
  const rec = new TrajectoryRecorder(model);
  rec.start(0);
  for (let i = 0; i <= 10; i++) rec.add((i / 10) * tr.duration, tr.sample((i / 10) * tr.duration).q, 50);
  const csv = rec.toCSV().split('\n');
  assert.equal(csv.length, 12);
  assert.ok(csv[0].startsWith('t_s,q1_deg'));
  assert.equal(rec.toJSON().count, 11);
});

test('Работен простор: облак без судир со подлогата', () => {
  const ws = sampleWorkspace(model, { samples: 2000, seed: 3 });
  assert.ok(ws.count > 1500);
  for (let i = 0; i < ws.count; i++) assert.ok(ws.points[3 * i + 2] >= -1e-6);
  assert.ok(ws.profile.rows.length > 10);
});

test('IK (поза): достижна точка со произволна ориентација никогаш не е „недостижна“', () => {
  let many = 0;
  for (let k = 0; k < 150; k++) {
    const p = model.fk(randomSafeQ()).p; // точката е сигурно во работниот простор
    const R = RfromRPY((rnd() - 0.5) * 360 * DEG, (rnd() - 0.5) * 180 * DEG, (rnd() - 0.5) * 360 * DEG);
    const r = ik.solve({ p, R }, { current: model.home });
    assert.ok(r.ok, `${p.map((v) => v.toFixed(1))} мора да има решение`);
    for (const s of r.solutions) {
      const f = model.fk(s.q);
      assert.ok(Math.hypot(...f.p.map((v, i) => v - p[i])) < 0.5);
      assert.ok(model.withinLimits(s.q) && !model.floorCheck(s.q).collides);
      assert.ok(s.oriErr >= r.best.oriErr - 0.5 * DEG, 'првото решение има најмала грешка во ориентација');
    }
    assert.equal(new Set(r.solutions.map((s) => s.label)).size, r.solutions.length);
    if (r.solutions.length > 1) many++;
  }
  assert.ok(many > 75, `повеќе решенија во ${many}/150 случаи`);
});

test('Праволиниска траекторија: TCP останува на правата и стигнува до целта', () => {
  const q0 = [-30, 20, -30, 0, 50].map((v) => v * DEG);
  const a = model.fk(q0);
  const b = [a.p[0], a.p[1] + 60, a.p[2] - 30];
  const tr = cartesianTrajectory(model, ik, q0, { p: b, R: a.R });
  assert.ok(tr.ok);
  const d = b.map((v, i) => v - a.p[i]), L = Math.hypot(...d);
  for (const q of tr.samples) {
    const e = model.fk(q).p.map((v, i) => v - a.p[i]);
    const s = e.reduce((acc, v, i) => acc + v * d[i], 0) / L;
    assert.ok(Math.hypot(...e.map((v, i) => v - (d[i] / L) * s)) < 0.5, 'отстапување од правата < 0.5 mm');
  }
  assert.ok(Math.hypot(...model.fk(tr.samples.at(-1)).p.map((v, i) => v - b[i])) < 0.5);
});

test('Контролер: секое избрано решение се извршува, и со зглобно и со праволиниско движење', () => {
  for (const motion of ['joint', 'cartesian']) {
    const bus = new EventBus();
    const c = new RobotController(model, bus, config);
    const res = c.onRequestIK({ target: { position: [100, 200, 150], rpy: [0, 0, 0] }, motion, execute: false });
    assert.ok(res.solutions.length > 1);
    for (const s of res.solutions.slice().reverse()) {
      bus.emit('ik:select', { index: s.id, motion });
      if (!c.anim && s.id === 0) continue; // правата до најдоброто решение може да не е изводлива (се прикажува порака)
      for (let i = 0; i < 2000 && c.anim; i++) c.update(0.02);
      assert.ok(Math.hypot(...model.fk(c.q).p.map((v, i) => v - res.target.p[i])) < 1, `${motion}: ${s.label}`);
    }
  }
});
