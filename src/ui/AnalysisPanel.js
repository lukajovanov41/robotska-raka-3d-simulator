/**
 * AnalysisPanel.js — Јакобијан матрица во живо, анализа на сингуларности
 * (SVD, детерминанта, условен број, манипулабилност), DH табела и самопроверка.
 */
import { h, fmt } from './dom.js';
import { RAD } from '../kinematics/transforms.js';

export class AnalysisPanel {
  constructor(root, model, config, bus, hooks) {
    this.bus = bus;
    this.model = model;
    this.hooks = hooks;
    this.last = 0;

    // ---- Јакобијан ----
    root.append(h('h3', {}, 'Јакобијан матрица J(q)'),
      h('p', { class: 'note' }, 'Геометриски Јакобијан во базниот систем: колона i = [zᵢ × (p − oᵢ); zᵢ]. Горните три реда се во m/rad, долните во rad/rad. Се освежува во реално време.'));
    this.jTable = h('table', { class: 'matrix', 'data-spec': 'jacobian' });
    root.append(this.jTable);

    // ---- сингуларности ----
    root.append(h('h3', {}, 'Анализа на сингуларности'));
    this.status = h('div', { class: 'status ok', 'data-spec': 'singularity' });
    this.kv = h('dl', { class: 'kv' });
    this.bars = h('div', { class: 'mini-bars' });
    root.append(this.status, h('div', { class: 'box' }, this.kv, h('h4', {}, 'Сингуларни вредности σᵢ (нормализиран J, L = 0.25 m)'), this.bars));
    this.ellipsoidChk = h('input', { type: 'checkbox' });
    this.ellipsoidChk.addEventListener('change', () => bus.emit('view:toggle', { key: 'ellipsoid', value: this.ellipsoidChk.checked }));
    root.append(h('label', { class: 'check' }, this.ellipsoidChk, h('span', {}, 'Прикажи елипсоид на манипулабилност', h('small', {}, 'Оските се насоките и големините на брзината на TCP за единечна брзина на зглобовите (Jᵥ·Jᵥᵀ).'))));
    root.append(h('p', { class: 'note' }, 'Пробајте: Лакт = −90° (испружена рака) дава det = 0; Зглоб 2 = 0° е сингуларност на зглобот (приодот е паралелен со ролната оска).'),
      h('div', { class: 'row' },
        h('button', { class: 'btn', onclick: () => bus.emit('request:joints', { q: [0, 0, -Math.PI / 2, 0, 0.5], animate: true }) }, 'Покажи: испружена рака'),
        h('button', { class: 'btn', onclick: () => bus.emit('request:joints', { q: [0, 0.3, -0.6, 0.4, 0], animate: true }) }, 'Покажи: зглоб q5 = 0')));

    // ---- DH ----
    root.append(h('h3', {}, 'Денавит–Хартенберг параметри'),
      h('p', { class: 'note' }, 'Модифицирана (Craig) конвенција, ⁱ⁻¹Tᵢ = Rx(αᵢ₋₁)·Dx(aᵢ₋₁)·Rz(θᵢ)·Dz(dᵢ). Табелата е изведена автоматски од оските на зглобовите измерени во STL моделот.'));
    const dh = h('table', { class: 'matrix dh-table', 'data-spec': 'dh-table' },
      h('tr', {}, ['i', 'αᵢ₋₁ [°]', 'aᵢ₋₁ [mm]', 'dᵢ [mm]', 'θᵢ'].map((t) => h('th', {}, t))));
    model.dh.rows.forEach((r, i) => dh.append(h('tr', {},
      h('td', {}, String(i + 1)), h('td', {}, fmt(r.alpha * RAD, 0)), h('td', {}, fmt(r.a, 2)), h('td', {}, fmt(r.d, 2)),
      h('td', {}, `q${i + 1}${Math.abs(r.offset) > 1e-9 ? ` ${r.offset < 0 ? '−' : '+'} ${fmt(Math.abs(r.offset * RAD), 0)}°` : ''}`))));
    root.append(dh);
    const T = model.dh.tool;
    root.append(h('p', { class: 'note' }, `Алат (TCP) во рамката {5}: p = (${T.map((r) => fmt(r[3], 2)).slice(0, 3).join(', ')}) mm; оската на приод X_T = Y₅.`));

    // ---- самопроверка ----
    root.append(h('h3', {}, 'Самопроверка на FK'));
    this.verifyOut = h('div', { class: 'note' }, 'Ги споредува позите од DH формулата и од Three.js хиерархијата (scene graph) на случајни агли.');
    root.append(h('div', { class: 'box', 'data-spec': 'fk-verify' }, this.verifyOut,
      h('button', { class: 'btn', onclick: () => this.verify() }, 'Провери 500 случајни пози')));

    bus.on('state:changed', (s) => this.update(s));
    bus.on('view:state', ({ key, value }) => { if (key === 'ellipsoid') this.ellipsoidChk.checked = value; });
  }

  verify() {
    const r = this.hooks.verify(500);
    const pass = r.maxPos < 1e-6 && r.maxRot < 1e-6;
    this.verifyOut.replaceChildren(
      h('div', { class: `status ${pass ? 'ok' : 'err'}` },
        h('strong', {}, pass ? 'Совпаѓа' : 'Разлика!'),
        `${r.n} пози: макс. разлика во позиција ${r.maxPos.toExponential(2)} mm, во ориентација ${r.maxRot.toExponential(2)}°, ${fmt(r.ms, 0)} ms.`));
    this.bus.emit('fk:verified', r);
  }

  update(s) {
    const now = performance.now();
    if (now - this.last < 90 && s.source === 'anim') return;
    this.last = now;
    const A = s.analysis;
    // Јакобијан
    const rows = ['vₓ', 'v_y', 'v_z', 'ωₓ', 'ω_y', 'ω_z'];
    const head = h('tr', {}, h('th', {}, ''), this.model.joints.map((j, i) => h('th', { title: j.name }, `q${i + 1}`)));
    const body = A.J.map((r, k) => h('tr', {}, h('td', { class: 'rowh' }, rows[k]), r.map((v) => {
      const val = k < 3 ? v / 1000 : v;
      const c = Math.min(1, Math.abs(val) / (k < 3 ? 0.4 : 1));
      return h('td', { style: { background: `rgba(${val >= 0 ? '11,110,115' : '209,54,107'},${(c * 0.28).toFixed(3)})` } }, fmt(val, 3));
    })));
    this.jTable.replaceChildren(head, ...body);
    // статус
    const lvl = A.level;
    const msg = {
      ok: ['Нема сингуларност', 'Раката може да се движи во сите насоки на задачата.'],
      near: ['Се приближува кон сингуларност', 'Некои насоки бараат големи брзини на зглобовите.'],
      singular: ['СИНГУЛАРНОСТ', 'Јакобијанот го губи рангот — некои движења на TCP се невозможни.'],
    }[lvl];
    this.status.className = `status ${lvl}`;
    this.status.replaceChildren(...[h('strong', {}, msg[0]), msg[1],
      lvl !== 'ok' && A.types.length ? h('div', {}, 'Тип: ' + A.types.map((t) => t.name).join('; ')) : null].filter(Boolean));
    this.kv.replaceChildren(
      h('dt', {}, 'det(J_задача) 5×5'), h('dd', {}, A.detTask.toExponential(3)),
      h('dt', {}, 'σ_min / σ_max'), h('dd', {}, `${fmt(A.sigma[A.sigma.length - 1], 4)} / ${fmt(A.sigma[0], 3)}`),
      h('dt', {}, 'Условен број κ'), h('dd', {}, Number.isFinite(A.cond) ? fmt(A.cond, 2) : '∞'),
      h('dt', {}, 'Манипулабилност w = Πσᵢ'), h('dd', {}, A.manip.toExponential(3)),
      h('dt', {}, 'σ_min на J_задача'), h('dd', {}, fmt(A.sminTask, 4)),
    );
    const smax = A.sigma[0] || 1;
    this.bars.replaceChildren(...A.sigma.flatMap((sv, i) => [
      h('span', {}, `σ${i + 1}`), h('div', { class: 'bar' }, h('span', { style: { width: `${Math.max(1, (sv / smax) * 100)}%`, background: sv < 0.02 ? '#b83227' : sv < 0.08 ? '#a86f00' : '' } })), h('span', {}, fmt(sv, 3)),
    ]));
  }
}
