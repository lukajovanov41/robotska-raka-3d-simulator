/**
 * TrajectoryPanel.js — снимање, приказ и експорт (CSV/JSON) на траекторијата,
 * низа од точки (waypoints) и повторно пуштање на снимена траекторија.
 */
import { h, fmt, download, pickFile } from './dom.js';
import { RAD } from '../kinematics/transforms.js';

const COLORS = ['#d23b3b', '#e08a00', '#2e9e4f', '#2f6fe0', '#8a3fd1'];

export class TrajectoryPanel {
  constructor(root, model, config, bus, controller) {
    this.bus = bus;
    this.model = model;
    this.ctrl = controller;
    this.live = []; // бафер за графикот во живо

    root.append(h('h3', {}, 'Снимање на траекторија'),
      h('p', { class: 'note' }, 'Додека снимањето е вклучено, секој чекор (лизгачи, IK анимации, API команди) се запишува: време, агли на зглобовите, хватач, позиција и ориентација на TCP.'));
    this.recBtn = h('button', { class: 'btn primary', onclick: () => this.toggleRec() }, 'Започни снимање');
    this.recInfo = h('span', { class: 'note', style: { margin: 0 } }, 'Нема снимени податоци.');
    this.csvBtn = h('button', { class: 'btn', disabled: true, onclick: () => this.exportCSV() }, 'Извези CSV');
    this.jsonBtn = h('button', { class: 'btn', disabled: true, onclick: () => this.exportJSON() }, 'Извези JSON');
    root.append(h('div', { class: 'box', 'data-spec': 'export' },
      h('div', { class: 'row' }, this.recBtn, this.recInfo),
      h('div', { class: 'row' }, this.csvBtn, this.jsonBtn,
        h('button', { class: 'btn', onclick: () => bus.emit('recorder:clear') }, 'Избриши'))));

    root.append(h('h3', {}, 'Агли на зглобовите во времето'));
    this.canvas = h('canvas', { class: 'chart', width: 640, height: 240, 'aria-label': 'График на аглите на зглобовите' });
    this.legend = h('div', { class: 'row', style: { fontSize: '11.5px', marginTop: '4px' } },
      model.joints.map((j, i) => h('span', { style: { color: COLORS[i] } }, `■ ${j.name}`)));
    root.append(this.canvas, this.legend);

    root.append(h('h3', {}, 'Низа од точки'),
      h('p', { class: 'note' }, 'Зачувајте неколку пози и пуштете ги по ред — раката мазно поминува низ сите (quintic профил меѓу точките).'));
    this.wpList = h('ol', { class: 'note', style: { paddingLeft: '18px' } });
    root.append(h('div', { class: 'box' },
      h('div', { class: 'row' },
        h('button', { class: 'btn', onclick: () => bus.emit('waypoint:add') }, 'Додај ја тековната поза'),
        h('button', { class: 'btn primary', onclick: () => bus.emit('waypoint:play') }, 'Пушти'),
        h('button', { class: 'btn', onclick: () => bus.emit('waypoint:clear') }, 'Исчисти')),
      this.wpList));

    root.append(h('h3', {}, 'Повторно пуштање'),
      h('div', { class: 'row' },
        h('button', { class: 'btn', onclick: () => this.importJSON() }, 'Вчитај JSON траекторија'),
        h('label', { class: 'check', style: { margin: 0 } },
          (this.trailChk = h('input', { type: 'checkbox', checked: true, onchange: () => bus.emit('view:toggle', { key: 'trail', value: this.trailChk.checked }) })),
          h('span', {}, 'Цртај траг на TCP'))));

    bus.on('recorder:changed', (e) => this.onRecorder(e));
    bus.on('waypoints:changed', ({ list }) => {
      this.wpList.replaceChildren(...list.map((w) => h('li', {}, w.q.map((v) => fmt(v * RAD, 0) + '°').join(', '))));
    });
    bus.on('state:changed', (s) => this.onState(s));
  }

  toggleRec() {
    if (this.ctrl.recorder.recording) this.bus.emit('recorder:stop');
    else this.bus.emit('recorder:start');
  }

  onRecorder({ recording, count, samples }) {
    this.recBtn.textContent = recording ? 'Запри снимање' : 'Започни снимање';
    this.recBtn.classList.toggle('danger', recording);
    const dur = count ? samples[count - 1].t : 0;
    this.recInfo.textContent = count ? `${count} примероци, ${fmt(dur, 2)} s${recording ? ' (се снима…)' : ''}` : (recording ? 'Се снима…' : 'Нема снимени податоци.');
    this.csvBtn.disabled = this.jsonBtn.disabled = !count;
    this.draw();
  }

  onState(s) {
    const t = this.ctrl.time;
    this.live.push({ t, q: s.q.slice() });
    while (this.live.length && t - this.live[0].t > 12) this.live.shift();
    const now = performance.now();
    if (now - (this.lastDraw || 0) > 60) { this.lastDraw = now; this.draw(); }
  }

  /** Графикот ги црта снимените податоци; ако нема, последните 12 s во живо. */
  draw() {
    const rec = this.ctrl.recorder.samples;
    const data = rec.length > 1 ? rec : this.live;
    const ctx = this.canvas.getContext('2d');
    const W = this.canvas.width, H = this.canvas.height, pad = 28;
    ctx.clearRect(0, 0, W, H);
    ctx.font = '18px IBM Plex Sans, sans-serif';
    ctx.fillStyle = '#7b8592';
    ctx.strokeStyle = '#e3e8ee';
    ctx.lineWidth = 1;
    for (const deg of [-135, -90, -45, 0, 45, 90]) {
      const y = H / 2 - (deg / 150) * (H / 2 - 10);
      ctx.beginPath(); ctx.moveTo(pad + 22, y); ctx.lineTo(W - 6, y); ctx.stroke();
      ctx.fillText(`${deg}°`, 2, y + 6);
    }
    if (data.length < 2) return;
    const t0 = data[0].t, t1 = data[data.length - 1].t || 1;
    const x = (t) => pad + 22 + ((t - t0) / Math.max(1e-6, t1 - t0)) * (W - pad - 30);
    for (let j = 0; j < this.model.n; j++) {
      ctx.strokeStyle = COLORS[j];
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      data.forEach((s, i) => {
        const y = H / 2 - ((s.q[j] * RAD) / 150) * (H / 2 - 10);
        i ? ctx.lineTo(x(s.t), y) : ctx.moveTo(x(s.t), y);
      });
      ctx.stroke();
    }
    ctx.fillStyle = '#4a5563';
    ctx.fillText(rec.length > 1 ? `снимено: ${fmt(t1 - t0, 1)} s` : 'во живо (12 s)', W - 190, H - 8);
  }

  exportCSV() { download(`trajektorija_${stamp()}.csv`, this.ctrl.recorder.toCSV(), 'text/csv'); }
  exportJSON() { download(`trajektorija_${stamp()}.json`, JSON.stringify(this.ctrl.recorder.toJSON(), null, 2), 'application/json'); }

  async importJSON() {
    const f = await pickFile('.json');
    if (!f) return;
    try {
      this.bus.emit('trajectory:play', { data: JSON.parse(f.text) });
      this.bus.emit('message', { level: 'ok', title: `Се пушта „${f.name}“` });
    } catch (err) {
      this.bus.emit('message', { level: 'err', title: 'Неважечка датотека', details: [err.message] });
    }
  }
}

function stamp() {
  const d = new Date();
  const p = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}
