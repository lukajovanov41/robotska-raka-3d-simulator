/**
 * ApiBridge.js — врска на прелистувачот со серверот за надворешна контрола.
 *
 * Серверот (server/server.js) прима REST барања и WebSocket пораки од
 * надворешни клиенти и ги препраќа до апликацијата преку оваа WebSocket врска
 * (улога „app“). Апликацијата ги извршува командите преку EventBus — исто
 * како да дошле од корисничкиот интерфејс — и враќа одговор.
 * Состојбата се објавува до серверот 10 пати во секунда.
 */
import { DEG, RAD } from '../kinematics/transforms.js';

export class ApiBridge {
  constructor(bus, controller, model) {
    this.bus = bus;
    this.ctrl = controller;
    this.model = model;
    this.ws = null;
    this.connected = false;
    this.lastSent = 0;
    bus.on('state:changed', () => this.maybeSend());
    this.connect();
  }

  connect() {
    const url = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws?role=app`;
    try { this.ws = new WebSocket(url); } catch { return this.retry(); }
    this.ws.onopen = () => { this.connected = true; this.status(); this.send({ type: 'hello', role: 'app', state: this.ctrl.snapshot() }); };
    this.ws.onclose = () => { this.connected = false; this.status(); this.retry(); };
    this.ws.onerror = () => {};
    this.ws.onmessage = (ev) => this.onMessage(ev.data);
  }

  retry() { clearTimeout(this.timer); this.timer = setTimeout(() => this.connect(), 4000); }

  status(clients) { this.bus.emit('api:status', { connected: this.connected, clients }); }

  send(obj) { if (this.ws?.readyState === 1) this.ws.send(JSON.stringify(obj)); }

  maybeSend() {
    const now = performance.now();
    if (!this.connected || now - this.lastSent < 100) return;
    this.lastSent = now;
    this.send({ type: 'state', state: this.ctrl.snapshot() });
  }

  async onMessage(raw) {
    let msg;
    try { msg = JSON.parse(raw); } catch { return; }
    if (msg.type === 'clients') return this.status(msg.count);
    if (msg.type !== 'command') return;
    try {
      const result = await this.execute(msg.command, msg.params || {});
      this.send({ type: 'reply', id: msg.id, ok: true, result });
    } catch (err) {
      this.send({ type: 'reply', id: msg.id, ok: false, error: err.message });
    }
    this.bus.emit('message', { level: 'ok', title: `API: ${msg.command}`, timeout: 1800 });
  }

  /** Извршување на една команда. Аглите се во степени, позициите во метри. */
  async execute(cmd, p) {
    const m = this.model;
    switch (cmd) {
      case 'getState': return this.ctrl.snapshot();
      case 'setJoints': {
        const q = this.ctrl.q.slice();
        if (Array.isArray(p.joints)) p.joints.forEach((v, i) => { if (v !== null && i < m.n) q[i] = v * DEG; });
        else if (p.joints && typeof p.joints === 'object') m.joints.forEach((j, i) => { if (p.joints[j.id] !== undefined) q[i] = p.joints[j.id] * DEG; });
        const viol = m.limitViolations(q);
        this.bus.emit('request:joints', { q, gripper: p.gripper, animate: p.animate ?? true, duration: p.duration, source: 'api' });
        return { accepted: true, clampedJoints: viol.map((v) => v.name), target_deg: m.clamp(q).map((v) => +(v * RAD).toFixed(3)) };
      }
      case 'gripper': {
        this.bus.emit('request:joints', { gripper: +p.value, animate: p.animate ?? true, source: 'api' });
        return { gripper: +p.value };
      }
      case 'home': this.bus.emit('request:home', { animate: true }); return { accepted: true };
      case 'stop': this.bus.emit('request:stop'); return { stopped: true };
      case 'moveIK': {
        const res = this.ctrl.onRequestIK({
          target: { position: (p.position || []).map((v) => v * 1000), rpy: (p.rpy || [0, 0, 0]).map((v) => v * DEG) },
          mode: p.mode === 'position' ? 'position' : 'pose',
          execute: p.execute ?? true,
          motion: p.motion === 'cartesian' ? 'cartesian' : 'joint',
          source: 'api',
        });
        this.bus.emit('target:changed', { p: (p.position || []).map((v) => v * 1000), rpy: (p.rpy || [0, 0, 0]).map((v) => v * DEG), source: 'api' });
        if (!res.ok) return { reachable: false, error: res.error };
        return {
          reachable: true,
          solutions: res.solutions.map((s) => ({ label: s.label, joints_deg: s.q.map((v) => +(v * RAD).toFixed(3)), positionError_mm: +s.posErr.toFixed(4), orientationError_deg: +(s.oriErr * RAD).toFixed(3) })),
        };
      }
      case 'jacobian': {
        const A = this.ctrl.lastState.analysis;
        return { J: A.J.map((r, k) => r.map((v) => +(k < 3 ? v / 1000 : v).toFixed(6))), sigma: A.sigma, cond: A.cond, detTask: A.detTask, level: A.level, units: 'редови 1–3: m/rad, 4–6: rad/rad' };
      }
      case 'record': {
        if (p.action === 'start') this.bus.emit('recorder:start');
        else if (p.action === 'stop') this.bus.emit('recorder:stop');
        else if (p.action === 'clear') this.bus.emit('recorder:clear');
        return { recording: this.ctrl.recorder.recording, samples: this.ctrl.recorder.samples.length };
      }
      case 'trajectory': return p.format === 'csv' ? this.ctrl.recorder.toCSV() : this.ctrl.recorder.toJSON();
      default: throw new Error(`Непозната команда „${cmd}“`);
    }
  }
}
