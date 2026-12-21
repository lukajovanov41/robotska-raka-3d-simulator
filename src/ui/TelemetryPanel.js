/**
 * TelemetryPanel.js — приказ во реално време (десен панел):
 * агли на сите зглобови, позиција (X, Y, Z) и ориентација (Roll, Pitch, Yaw) на крајниот ефектор,
 * статус на сингуларности и судир со подлогата.
 */
import { h, fmt } from './dom.js';
import { RAD } from '../kinematics/transforms.js';

export class TelemetryPanel {
  constructor(root, model, config, bus) {
    this.model = model;
    root.append(h('div', { class: 'tele-section' },
      h('h3', {}, 'Агли на сите зглобови'),
      (this.jt = h('table', { class: 'tele-table' }))));
    this.jcells = model.joints.map((j, i) => {
      const td = h('td', { class: 'v' });
      this.jt.append(h('tr', {}, h('td', {}, `${j.name} `, h('span', { class: 'note' }, `q${i + 1}`)), td, h('td', { class: 'u' }, '°')));
      return td;
    });
    this.gcell = h('td', { class: 'v' });
    this.jt.append(h('tr', {}, h('td', {}, config.gripper.name), this.gcell, h('td', { class: 'u' }, '%')));

    root.append(h('div', { class: 'tele-section' },
      h('h3', {}, 'Позиција на крајниот ефектор (X, Y, Z)'),
      (this.pt = h('table', { class: 'tele-table' }))));
    this.pcells = ['X', 'Y', 'Z'].map((n, i) => {
      const td = h('td', { class: 'v' });
      this.pt.append(h('tr', {}, h('td', { class: `axis-${'xyz'[i]}` }, n), td, h('td', { class: 'u' }, 'm')));
      return td;
    });
    root.append(h('div', { class: 'tele-section' },
      h('h3', {}, 'Ориентација на крајниот ефектор'),
      (this.ot = h('table', { class: 'tele-table' }))));
    this.ocells = ['Roll', 'Pitch', 'Yaw'].map((n) => {
      const td = h('td', { class: 'v' });
      this.ot.append(h('tr', {}, h('td', {}, n), td, h('td', { class: 'u' }, '°')));
      return td;
    });
    root.append(h('p', { class: 'note' }, 'Аглите се ZYX (Craig §2.8), R = Rz(yaw)·Ry(pitch)·Rx(roll). Roll го врти хватачот околу правецот по кој се приближува кон предметот.'));

    root.append(h('div', { class: 'tele-section' },
      h('h3', {}, 'Проверки во живо'),
      (this.status = h('div', { class: 'status ok' })),
      (this.floor = h('div', { class: 'status ok' })),
      (this.small = h('dl', { class: 'kv' }))));
    bus.on('state:changed', (s) => this.update(s));
  }

  update(s) {
    s.q.forEach((v, i) => { this.jcells[i].textContent = fmt(v * RAD, 1); });
    this.gcell.textContent = fmt(s.gripper, 0);
    s.fk.p.forEach((v, i) => { this.pcells[i].textContent = fmt(v / 1000, 4); });
    s.fk.rpy.forEach((v, i) => { this.ocells[i].textContent = fmt(v * RAD, 1); });
    const A = s.analysis;
    const names = { ok: 'Далеку од сингуларност', near: 'Се приближува кон сингуларност', singular: 'Сингуларна поза!' };
    this.status.className = `status ${A.level}`;
    this.status.replaceChildren(...[h('strong', {}, names[A.level]),
      `σ_min = ${fmt(Math.min(...A.sigma), 3)}, κ = ${Number.isFinite(A.cond) ? fmt(A.cond, 1) : '∞'}`,
      A.level !== 'ok' && A.types.length ? h('div', {}, A.types.map((t) => t.name).join('; ')) : null].filter(Boolean));
    this.floor.className = `status ${s.floor.collides ? 'err' : 'ok'}`;
    this.floor.replaceChildren(h('strong', {}, s.floor.collides ? 'Раката удира во подлогата' : 'Без допир со подлогата'),
      `најниска точка: ${fmt(s.floor.minZ / 1000, 3)} m`);
    this.small.replaceChildren(
      h('dt', {}, 'Анимација'), h('dd', {}, s.animating ? 'во тек' : 'мирува'),
      h('dt', {}, 'Растојание од оската'), h('dd', {}, `${fmt(Math.hypot(s.fk.p[0], s.fk.p[1]) / 1000, 3)} m`));
  }
}
