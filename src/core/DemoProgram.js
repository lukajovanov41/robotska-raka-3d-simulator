/**
 * DemoProgram.js — демо програма: автоматска програма „земи и остави“ (pick and place).
 *
 * Со едно копче ги покажува главните делови од симулаторот по ред:
 * директна кинематика (зглоб по зглоб), инверзна кинематика до целта,
 * праволиниско спуштање/кревање на TCP, хватачот што ја фаќа и пушта коцката,
 * и враќање во почетна поза. Секој чекор се објавува како настан 'demo:step'
 * (натпис во сцената), а програмата користи ИСТИТЕ барања како корисничкиот
 * интерфејс и API-то (request:joints, request:ik) — нема посебна логика за движење.
 */
import { DEG } from '../kinematics/transforms.js';

// позиции во mm (роботски систем): коцката е на постоље лево, се носи на постоље десно
export const DEMO_SCENE = {
  pick: [200, -110, 25],
  place: [200, 110, 25],
  hover: 90,          // висина за приод
  cube: 14,           // страна на коцката (mm) — помала од отворот на хватачот (≈18.8 mm)
  pedestal: 18,       // висина на постолето (mm)
};

export class DemoProgram {
  constructor(bus, controller) {
    this.bus = bus;
    this.ctrl = controller;
    this.running = false;
    this.token = 0;
    bus.on('demo:toggle', () => (this.running ? this.stop() : this.start()));
    bus.on('request:stop', () => { if (this.running && !this.stopping) this.stop(); });
  }

  /** Чека крај на тековната анимација (или веднаш ако нема). */
  waitMotion(token) {
    return new Promise((resolve, reject) => {
      if (token !== this.token) return reject(new Error('stopped'));
      if (!this.ctrl.anim) return resolve();
      const off = this.bus.on('anim:end', () => { off(); token === this.token ? resolve() : reject(new Error('stopped')); });
    });
  }

  pause(ms, token) {
    return new Promise((resolve, reject) => setTimeout(() => (token === this.token ? resolve() : reject(new Error('stopped'))), ms));
  }

  /** Нов чекор: натпис, па кратка пауза за да може да се прочита. */
  async step(i, n, title, text, token) {
    this.bus.emit('demo:step', { index: i, total: n, title, text });
    await this.pause(700, token);
  }

  async joints(degs, token, gripper) {
    this.bus.emit('request:joints', { q: degs.map((v) => v * DEG), gripper, animate: true, source: 'demo' });
    await this.waitMotion(token);
  }

  async gripper(value, token) {
    this.bus.emit('request:joints', { gripper: value, animate: true, duration: 0.8, source: 'demo' });
    await this.waitMotion(token);
  }

  /** IK до точка со хватачот свртен надолу (Pitch = 90°, Yaw кон точката). */
  async reach(p, token, motion = 'joint') {
    const yaw = Math.atan2(p[1], p[0]);
    const rpy = [0, 90 * DEG, yaw];
    this.bus.emit('target:changed', { p, rpy, source: 'demo' });
    const res = this.ctrl.onRequestIK({ target: { position: p, rpy }, mode: 'pose', motion, source: 'demo' });
    if (!res.ok) throw new Error(res.error.title);
    // ако праволиниската патека не е изводлива, се оди со зглобно движење
    if (motion === 'cartesian' && !this.ctrl.anim) this.ctrl.applySolution(0, 'joint');
    await this.waitMotion(token);
  }

  async start() {
    const token = ++this.token;
    this.running = true;
    this.bus.emit('demo:state', { running: true });
    this.bus.emit('demo:reset');
    const S = DEMO_SCENE;
    const above = (p) => [p[0], p[1], S.hover];
    const N = 10;
    try {
      await this.step(1, N, 'Нулта поза', 'Сите агли се 0°, хватачот е отворен.', token);
      await this.joints([0, 0, 0, 0, 0], token, 100);
      await this.pause(500, token);

      await this.step(2, N, 'Директна кинематика', 'Основата и рамото се движат еден по еден — TCP се пресметува од DH моделот.', token);
      await this.joints([-35, 0, 0, 0, 0], token);
      await this.joints([-35, 25, -30, 0, 0], token);

      await this.step(3, N, 'Директна кинематика', 'Зглоб 1 (ротација) и Зглоб 2 (наклон) на хватачот.', token);
      await this.joints([-35, 25, -30, 45, 40], token);
      await this.joints([-35, 25, -30, 0, 40], token);

      await this.step(4, N, 'Инверзна кинематика', 'Цел над коцката, хватачот свртен надолу — аналитичко решение + DLS.', token);
      await this.reach(above(S.pick), token, 'joint');

      await this.step(5, N, 'Праволиниско спуштање', 'TCP се спушта по права линија (Картезијанска траекторија).', token);
      await this.reach(S.pick, token, 'cartesian');

      await this.step(6, N, 'Фаќање', 'Хватачот се затвора: запчаниците ги туркаат прстите (паралелограм).', token);
      await this.gripper(52, token);
      this.bus.emit('demo:grip', { attach: true });
      await this.pause(300, token);

      await this.step(7, N, 'Кревање и пренесување', 'Коцката се крева, основата се врти кон другото постоље.', token);
      await this.reach(above(S.pick), token, 'cartesian');
      await this.reach(above(S.place), token, 'joint');

      await this.step(8, N, 'Спуштање', 'Повторно праволиниско движење надолу до постолето.', token);
      await this.reach(S.place, token, 'cartesian');

      await this.step(9, N, 'Пуштање', 'Хватачот се отвора и коцката останува на постолето.', token);
      await this.gripper(100, token);
      this.bus.emit('demo:grip', { attach: false });
      await this.reach(above(S.place), token, 'cartesian');

      await this.step(10, N, 'Крај', 'Враќање во почетна поза. Демото може да се пушти повторно.', token);
      await this.joints([0, 0, 0, 0, 0], token, 50);
      await this.pause(1200, token);
    } catch (err) {
      if (err.message !== 'stopped') this.bus.emit('message', { level: 'err', title: 'Демото застана', details: [err.message] });
    }
    if (token === this.token) this.finish();
  }

  stop() {
    this.token++;
    this.stopping = true;
    this.bus.emit('request:stop');
    this.stopping = false;
    this.finish();
  }

  finish() {
    this.running = false;
    this.bus.emit('demo:state', { running: false });
    this.bus.emit('demo:step', null);
  }
}
