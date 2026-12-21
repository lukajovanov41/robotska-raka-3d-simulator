/**
 * IKPanel.js — кориснички интерфејс за инверзна кинематика.
 * Ги следи трите макети од спецификацијата:
 *   „Инверзна кинематика – Позиција“ (X, Y, Z),
 *   „Инверзна кинематика – Ориентација“ (Roll, Pitch, Yaw, −180° … +180°),
 *   „Контроли за инверзна кинематика“ (Фиксирана ориентација, Само позиција,
 *   Прикажи достижливи точки, Прикажи workspace, Пресметај, Ресетирај).
 */
import { h, fmt } from './dom.js';
import { RAD, DEG } from '../kinematics/transforms.js';

export class IKPanel {
  constructor(root, model, config, bus) {
    this.bus = bus;
    this.model = model;
    this.target = { p: model.tcpHome.slice(), rpy: [0, 0, 0] };
    this.fields = {};
    this.current = null;

    root.append(
      h('h3', {}, 'Инверзна кинематика'),
      h('p', { class: 'note' }, 'Внесете цел (или повлечете го магента маркерот во сцената) и притиснете „Пресметај“. Раката има 5 степени на слобода: позицијата се постигнува точно, а ориентацијата колку што дозволува раката (се прикажува грешката).'),
    );

    // --- позиција ---
    const pos = h('div', { class: 'box', 'data-spec': 'ik-form' }, h('h4', {}, 'Инверзна кинематика – Позиција'),
      h('p', { class: 'range-note' }, 'X, Y: −0.40 до +0.40 m, Z: 0.00 до +0.45 m (според досегот на раката)'));
    const reach = [[-0.40, 0.40], [-0.40, 0.40], [0.0, 0.45]];
    ['X', 'Y', 'Z'].forEach((n, i) => pos.append(this.field(`p${i}`, n, reach[i][0], reach[i][1], 0.0005, 'm', 4, () => this.fromFields())));
    root.append(pos);

    // --- ориентација ---
    const ori = h('div', { class: 'box', 'data-spec': 'ik-form' }, h('h4', {}, 'Инверзна кинематика – Ориентација'),
      h('p', { class: 'range-note' }, 'Roll, Pitch, Yaw: −180° до +180°'));
    ['Roll', 'Pitch', 'Yaw'].forEach((n, i) => ori.append(this.field(`r${i}`, n, -180, 180, 0.5, '°', 1, () => this.fromFields())));
    root.append(ori);

    // --- контроли ---
    const ctl = h('div', { class: 'box', 'data-spec': 'ik-controls' }, h('h4', {}, 'Контроли за инверзна кинематика'));
    this.chkFixed = this.check(ctl, 'Фиксирана ориентација', 'Ориентацијата се заклучува на тековната ориентација на хватачот; се менува само позицијата.', (v) => this.onFixed(v));
    this.chkPosOnly = this.check(ctl, 'Само позиција', 'Ориентацијата се игнорира (5 СС → 2 слободни степени се користат за најмало движење).', (v) => this.onPosOnly(v));
    this.chkPoints = this.check(ctl, 'Прикажи достижливи точки', 'Облак од достижни позиции на TCP (Монте Карло), обоен според манипулабилноста (виолетова мала, портокалова голема).', (v) => bus.emit('view:toggle', { key: 'points', value: v }));
    this.chkWs = this.check(ctl, 'Прикажи workspace', 'Обвивка на работниот простор (ротационо тело во опсегот на основата).', (v) => bus.emit('view:toggle', { key: 'workspace', value: v }));
    this.chkFollow = this.check(ctl, 'Следи ја целта во живо', 'Додека го влечете маркерот, раката веднаш го следи (нумерички DLS чекор).', () => {});
    this.motion = h('select', { 'aria-label': 'Тип на движење' },
      h('option', { value: 'joint' }, 'Зглобно движење (quintic профил)'),
      h('option', { value: 'cartesian' }, 'Праволиниско движење на TCP'));
    ctl.append(h('div', { class: 'row' }, h('span', { class: 'note', style: { margin: 0 } }, 'Анимација:'), this.motion));
    ctl.append(h('div', { class: 'row', style: { marginTop: '10px' } },
      h('button', { class: 'btn primary grow', 'data-spec': 'ik-solve', onclick: () => this.solve() }, 'Пресметај'),
      h('button', { class: 'btn grow', onclick: () => this.reset() }, 'Ресетирај')));
    ctl.append(h('div', { class: 'row' },
      h('button', { class: 'btn grow', onclick: () => this.useCurrent() }, 'Земи ја тековната поза'),
      h('button', { class: 'btn grow', onclick: () => bus.emit('request:stop') }, 'Стоп')));
    root.append(ctl);

    // --- резултати ---
    this.result = h('div', { 'aria-live': 'polite' });
    this.solList = h('div', { class: 'solutions', 'data-spec': 'ik-solutions' });
    root.append(h('h3', {}, 'Решенија'), this.result, this.solList,
      h('p', { class: 'note' }, 'Кликнете на решение за раката да се помести во таа конфигурација. Ознаки: рамо напред/назад, лакт горе/долу, знак на зглобот 2. Сите ја погодуваат позицијата, а Δор. е отстапувањето од бараната ориентација; најдоброто е прво.'));

    bus.on('state:changed', (s) => { this.current = s; if (this.chkFixed.checked) this.lockOrientation(s); });
    bus.on('target:changed', (e) => { if (e.source !== 'ik-form') this.setTarget(e.p, e.rpy, false); if (e.source === 'gizmo' && this.chkFollow.checked) this.follow(); });
    bus.on('ik:result', (r) => this.showResult(r));
    bus.on('ik:selected', ({ index }) => {
      [...this.solList.children].forEach((b) => b.setAttribute('aria-pressed', String(+b.dataset.index === index)));
    });
    bus.on('view:state', ({ key, value }) => {
      if (key === 'points') this.chkPoints.checked = value;
      if (key === 'workspace') this.chkWs.checked = value;
    });
    this.writeFields();
  }

  field(key, label, min, max, step, unit, dec, onChange) {
    const range = h('input', { type: 'range', min, max, step, 'aria-label': label });
    const num = h('input', { type: 'number', min, max, step, 'aria-label': `${label} вредност` });
    const wrap = h('div', { class: 'slider target compact', title: `${label}: од ${min} до ${max} ${unit}` },
      h('div', { class: 'slider-head' }, h('span', { class: 'slider-name' }, label), h('span', { class: 'slider-value' }, num, unit)),
      range,
      h('div', { class: 'slider-range' }, h('span', {}, `${min}${unit === '°' ? '°' : ' m'}`), h('span', {}, `${max > 0 ? '+' : ''}${max}${unit === '°' ? '°' : ' m'}`)));
    range.addEventListener('input', () => { num.value = (+range.value).toFixed(dec); onChange(); });
    num.addEventListener('change', () => { range.value = num.value; onChange(); });
    this.fields[key] = { range, num, dec, wrap };
    return wrap;
  }

  check(parent, label, hint, onChange) {
    const input = h('input', { type: 'checkbox' });
    input.addEventListener('change', () => onChange(input.checked));
    parent.append(h('label', { class: 'check' }, input, h('span', {}, label, h('small', {}, hint))));
    return input;
  }

  /* ------------------------------------------------------------------ */
  fromFields() {
    const p = [0, 1, 2].map((i) => +this.fields[`p${i}`].num.value * 1000);
    const rpy = [0, 1, 2].map((i) => +this.fields[`r${i}`].num.value * DEG);
    this.target = { p, rpy };
    this.bus.emit('target:changed', { p, rpy, source: 'ik-form' });
    if (this.chkFollow.checked) this.follow();
  }

  writeFields() {
    this.target.p.forEach((v, i) => { const f = this.fields[`p${i}`]; f.range.value = v / 1000; f.num.value = (v / 1000).toFixed(4); });
    this.target.rpy.forEach((v, i) => { const f = this.fields[`r${i}`]; f.range.value = v * RAD; f.num.value = (v * RAD).toFixed(1); });
  }

  setTarget(p, rpy, emit = true) {
    this.target = { p: p.slice(), rpy: rpy ? rpy.slice() : this.target.rpy };
    if (this.chkFixed.checked && this.current) this.target.rpy = this.current.fk.rpy.slice();
    this.writeFields();
    if (emit) this.bus.emit('target:changed', { ...this.target, source: 'ik-form' });
  }

  useCurrent() {
    if (!this.current) return;
    this.setTarget(this.current.fk.p, this.current.fk.rpy);
  }

  reset() {
    this.chkFixed.checked = false; this.chkPosOnly.checked = false;
    this.setOrientationEnabled(true);
    this.result.replaceChildren(); this.solList.replaceChildren();
    this.useCurrent();
    this.bus.emit('ik:cleared');
  }

  onFixed(v) {
    if (v) { this.chkPosOnly.checked = false; if (this.current) this.lockOrientation(this.current); }
    this.setOrientationEnabled(!v);
  }

  onPosOnly(v) {
    if (v) this.chkFixed.checked = false;
    this.setOrientationEnabled(!v);
    this.bus.emit('target:mode', { positionOnly: v });
  }

  lockOrientation(s) {
    this.target.rpy = s.fk.rpy.slice();
    this.target.rpy.forEach((v, i) => { const f = this.fields[`r${i}`]; f.range.value = v * RAD; f.num.value = (v * RAD).toFixed(1); });
  }

  setOrientationEnabled(v) {
    [0, 1, 2].forEach((i) => { const f = this.fields[`r${i}`]; f.range.disabled = !v; f.num.disabled = !v; f.wrap.style.opacity = v ? 1 : 0.5; });
  }

  get mode() { return this.chkPosOnly.checked ? 'position' : 'pose'; }

  solve() {
    // this.target е секогаш тековен (полињата го ажурираат при секоја промена),
    // а маркерот/API го поставуваат со полна прецизност — без заокружување од полињата
    this.bus.emit('request:ik', { target: { position: this.target.p, rpy: this.target.rpy }, mode: this.mode, motion: this.motion.value });
  }

  follow() {
    this.bus.emit('request:follow', { target: { position: this.target.p, rpy: this.target.rpy }, mode: this.mode });
  }

  /* ------------------------------------------------------------------ */
  showResult(r) {
    this.result.replaceChildren();
    this.solList.replaceChildren();
    if (!r.ok) {
      this.result.append(h('div', { class: 'ik-error', role: 'alert', 'data-spec': 'ik-error' },
        h('strong', {}, r.error.title),
        h('ul', {}, r.error.details.map((d) => h('li', {}, d)))));
      return;
    }
    const best = r.best;
    const oriMsg = r.mode === 'position'
      ? 'Режим „само позиција“ — ориентацијата не е ограничена.'
      : best.oriErr * RAD < 0.5
        ? 'Првото решение ги постигнува и позицијата и ориентацијата.'
        : `Позицијата е точна; бараната ориентација не е целосно остварлива со 5 СС — најблиската е ${fmt(best.oriErr * RAD, 1)}° подалеку.`;
    this.result.append(h('div', { class: 'ik-info' + (r.mode === 'pose' && best.oriErr * RAD >= 0.5 ? ' warn' : '') },
      h('strong', {}, `Пронајдени решенија: ${r.solutions.length}`),
      h('div', {}, oriMsg),
      h('div', { class: 'note', style: { margin: '2px 0 0' } }, `Грешка во позиција ${fmt(best.posErr, 3)} mm, време на пресметка ${fmt(r.elapsed, 1)} ms`)));
    r.solutions.forEach((s, i) => {
      const btn = h('button', { class: 'solution', 'data-index': s.id, 'aria-pressed': String(i === 0), onclick: () => this.bus.emit('ik:select', { index: s.id, motion: this.motion.value }) },
        h('span', { class: 'idx' }, String(i + 1)),
        h('span', {}, s.label, r.mode === 'pose' ? h('span', { class: 'note' }, `  Δор. ${fmt(s.oriErr * RAD, 1)}°`) : null),
        h('span', { class: 'q' }, s.q.map((v, k) => `q${k + 1} ${fmt(v * RAD, 1)}°`).join('   ')));
      this.solList.append(btn);
    });
  }
}
