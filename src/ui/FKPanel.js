/**
 * FKPanel.js — контролен панел со лизгачи за секој актуатор (директна кинематика).
 * Секој лизгач: ознака на македонски, реални ограничувања од JSON конфигурацијата,
 * тековна вредност во степени (може и рачно да се внесе).
 */
import { h, fmt } from './dom.js';
import { RAD, DEG } from '../kinematics/transforms.js';

export class FKPanel {
  constructor(root, model, config, bus) {
    this.bus = bus;
    this.model = model;
    this.items = [];
    root.append(
      h('h3', {}, 'Рачно поставување на аглите'),
      h('p', { class: 'note' }, 'Секој лизгач врти по еден серво мотор. Опсегот е механичкото ограничување запишано во robot-config.json, а положбата на хватачот веднаш се пресметува со DH моделот.'),
    );
    const box = h('div', { class: 'box', 'data-spec': 'fk-sliders' });
    model.joints.forEach((j, i) => box.append(this.makeSlider(i, j.name, `q${i + 1}`, j.description, j.limits, (v) => this.onJoint(i, v))));
    const g = config.gripper;
    box.append(this.makeSlider('g', g.name, '%', g.description, g.limits, (v) => this.onGripper(v), '%'));
    root.append(box);
    root.append(h('div', { class: 'row' },
      h('button', { class: 'btn', onclick: () => bus.emit('request:home', { animate: true }) }, 'Нулта поза'),
      h('button', { class: 'btn', onclick: () => this.randomPose() }, 'Случајна поза'),
      h('button', { class: 'btn', onclick: () => bus.emit('request:stop') }, 'Стоп'),
    ));
    this.gripperInfo = h('p', { class: 'note' });
    root.append(this.gripperInfo);
    // приближно растојание меѓу вилиците (механизам: запчаник + паралелограм, макс. од геометријата)
    const maxOpen = config.gripper.mechanism?.maxOpening_mm ?? 0;
    this.gripperDesc = (pct) => `Хватач: ${fmt(pct, 0)}% отворен, растојание меѓу вилиците ≈ ${fmt(maxOpen * Math.sin((pct / 100) * Math.PI / 2), 1)} mm (максимум ${fmt(maxOpen, 1)} mm).`;
    bus.on('state:changed', (s) => this.sync(s));
  }

  makeSlider(key, name, sym, desc, limits, onInput, unit = '°') {
    const [min, max] = limits;
    const range = h('input', { type: 'range', min, max, step: unit === '%' ? 1 : 0.1, value: 0, 'aria-label': name });
    const num = h('input', { type: 'number', min, max, step: unit === '%' ? 1 : 0.5, value: 0, 'aria-label': `${name} вредност` });
    const wrap = h('div', { class: 'slider', title: desc },
      h('div', { class: 'slider-head' },
        h('span', { class: 'slider-name' }, name, h('small', {}, sym)),
        h('span', { class: 'slider-value' }, num, unit)),
      range,
      h('div', { class: 'slider-range' }, h('span', {}, `${min}${unit}`), h('span', {}, `${max}${unit}`)));
    const fire = (v) => { this.dragging = key; onInput(Math.min(max, Math.max(min, +v))); };
    range.addEventListener('input', () => fire(range.value));
    range.addEventListener('change', () => { this.dragging = null; });
    num.addEventListener('change', () => { fire(num.value); this.dragging = null; });
    this.items.push({ key, range, num, wrap, min, max, unit });
    return wrap;
  }

  onJoint(i, deg) {
    const q = this.current ? this.current.slice() : this.model.home.slice();
    q[i] = deg * DEG;
    this.bus.emit('request:joints', { q, source: 'fk-slider' });
  }

  onGripper(v) { this.bus.emit('request:joints', { gripper: v, source: 'fk-slider' }); }

  randomPose() {
    for (let k = 0; k < 200; k++) {
      const q = this.model.joints.map((j) => j.min + Math.random() * (j.max - j.min));
      if (!this.model.floorCheck(q, 10).collides) { this.bus.emit('request:joints', { q, animate: true }); return; }
    }
  }

  sync(s) {
    this.current = s.q;
    this.items.forEach((it) => {
      const v = it.key === 'g' ? s.gripper : s.q[it.key] * RAD;
      if (this.dragging !== it.key) {
        it.range.value = v;
        if (document.activeElement !== it.num) it.num.value = fmt(v, it.unit === '%' ? 0 : 1);
      }
      it.wrap.classList.toggle('at-limit', it.key !== 'g' && (v <= it.min + 0.05 || v >= it.max - 0.05));
    });
    if (this.gripperInfo && this.gripperDesc) this.gripperInfo.textContent = this.gripperDesc(s.gripper);
  }
}
