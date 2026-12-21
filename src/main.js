/**
 * main.js — влезна точка на апликацијата.
 *
 * Ги поврзува модулите:
 *   kinematics/ (чиста математика)  ←  core/RobotController (состојба, анимации)
 *        ↑                                   ↕ EventBus (настани)
 *   scene/ (Three.js приказ)          ui/ (панели)          api/ApiBridge (REST/WS)
 *
 * 1) Ја вчитува JSON конфигурацијата (димензии, ограничувања) при старт.
 * 2) Го гради математичкиот модел (DH табела изведена од оските во конфигурацијата).
 * 3) Ги вчитува STL деловите и ја гради сцената.
 * 4) Ги креира панелите и ги поврзува сите преку настани.
 */
import './style.css';
import { bus } from './core/EventBus.js';
import { RobotModel } from './kinematics/RobotModel.js';
import { RobotController } from './core/RobotController.js';
import { sampleWorkspace } from './kinematics/workspace.js';
import { SceneManager } from './scene/SceneManager.js';
import { RobotView } from './scene/RobotView.js';
import { TargetMarker, WorkspaceView, EllipsoidView, TrailView, DemoProps } from './scene/Overlays.js';
import { DemoProgram, DEMO_SCENE } from './core/DemoProgram.js';
import { FKPanel } from './ui/FKPanel.js';
import { IKPanel } from './ui/IKPanel.js';
import { AnalysisPanel } from './ui/AnalysisPanel.js';
import { TrajectoryPanel } from './ui/TrajectoryPanel.js';
import { SettingsPanel } from './ui/SettingsPanel.js';
import { TelemetryPanel } from './ui/TelemetryPanel.js';
import { showToast } from './ui/dom.js';
import { ApiBridge } from './api/ApiBridge.js';

const OVERRIDE_KEY = 'robotska-raka:config';
/** Онлајн демо верзија (статичка, без сервер) — npm run build:demo */
export const STATIC_DEMO = import.meta.env.VITE_DEMO === '1';
// sessionStorage може да не постои или да фрли грешка (на пр. во вграден прозорец)
const store = {
  get(k) { try { return sessionStorage.getItem(k); } catch { return null; } },
  set(k, v) { try { sessionStorage.setItem(k, v); } catch { /* игнорирај */ } },
  del(k) { try { sessionStorage.removeItem(k); } catch { /* игнорирај */ } },
};
const $ = (s) => document.querySelector(s);

async function loadConfig() {
  const override = store.get(OVERRIDE_KEY);
  if (override) {
    try { return { config: JSON.parse(override), overridden: true }; } catch { store.del(OVERRIDE_KEY); }
  }
  const res = await fetch(`${import.meta.env.BASE_URL}config/robot-config.json`, { cache: 'no-cache' });
  if (!res.ok) throw new Error(`robot-config.json не е пронајден (${res.status})`);
  return { config: await res.json(), overridden: false };
}

async function boot() {
  const { config, overridden } = await loadConfig();
  const model = new RobotModel(config);
  const controller = new RobotController(model, bus, config);

  // ---------------- сцена ----------------
  const sm = new SceneManager($('#viewport'), bus);
  const robot = new RobotView(sm, model, config, bus);
  const fill = $('#loading-fill'), text = $('#loading-text');
  const variantId = store.get('robotska-raka:variant') || config.defaultVariant;
  await robot.loadVariant(variantId, (f, name) => { fill.style.width = `${(f * 100).toFixed(0)}%`; text.textContent = `Вчитување: ${name}.stl`; });
  $('#loading').remove();

  const target = new TargetMarker(sm, bus, controller.ik, () => controller.q);
  const workspace = new WorkspaceView(sm, model);
  const ellipsoid = new EllipsoidView(sm);
  const trail = new TrailView(sm);
  target.set(model.tcpHome, [0, 0, 0]);
  const demoProps = new DemoProps(sm, robot, DEMO_SCENE);
  new DemoProgram(bus, controller);

  // ---------------- UI ----------------
  const hooks = {
    verify: (n) => robot.verifyAgainstModel(n, controller.q),
    openTab,
    hasOverride: () => overridden,
    applyConfig: (cfg) => { store.set(OVERRIDE_KEY, JSON.stringify(cfg)); location.reload(); },
    resetConfig: () => { store.del(OVERRIDE_KEY); location.reload(); },
    staticDemo: STATIC_DEMO,
  };
  new FKPanel($('#tab-fk'), model, config, bus);
  const ikPanel = new IKPanel($('#tab-ik'), model, config, bus);
  new AnalysisPanel($('#tab-analysis'), model, config, bus, hooks);
  new TrajectoryPanel($('#tab-traj'), model, config, bus, controller);
  new SettingsPanel($('#tab-settings'), model, config, bus, hooks);
  new TelemetryPanel($('#telemetry'), model, config, bus);

  // горна лента
  const vsel = $('#variant-select');
  config.variants.forEach((v) => vsel.append(new Option(v.label, v.id)));
  vsel.value = robot.variant;
  vsel.addEventListener('change', () => bus.emit('variant:change', { id: vsel.value }));
  const framesBtn = $('#tb-frames');
  framesBtn.addEventListener('click', () => bus.emit('view:toggle', { key: 'frames', value: framesBtn.getAttribute('aria-pressed') !== 'true' }));
  // „Пушти демо“: копче, натпис со чекорите и предметите во сцената
  const demoBtn = $('#tb-demo'), caption = $('#demo-caption');
  demoBtn.addEventListener('click', () => bus.emit('demo:toggle'));
  bus.on('demo:state', ({ running }) => {
    demoBtn.textContent = running ? '■ Запри демо' : '▶ Пушти демо';
    if (running) demoProps.show(true);
    // гизмото на целта би ја покривало сцената за време на демото
    target.helper.visible = !running && view.target;
  });
  bus.on('demo:reset', () => demoProps.reset());
  bus.on('demo:grip', ({ attach }) => demoProps.grip(attach));
  bus.on('demo:step', (s) => {
    caption.hidden = !s;
    if (!s) return;
    caption.innerHTML = '';
    caption.append(
      Object.assign(document.createElement('div'), { className: 'step', textContent: `Демо ${s.index}/${s.total}` }),
      Object.assign(document.createElement('strong'), { textContent: s.title }),
      Object.assign(document.createElement('p'), { textContent: s.text }));
    const bar = document.createElement('div'); bar.className = 'progress';
    bar.append(Object.assign(document.createElement('span'), { style: `width:${(s.index / s.total) * 100}%` }));
    caption.append(bar);
  });
  document.querySelectorAll('.view-buttons button').forEach((b) => b.addEventListener('click', () => sm.setView(b.dataset.view)));

  // табови
  function openTab(name) {
    document.querySelectorAll('.tabs button').forEach((b) => b.setAttribute('aria-selected', String(b.dataset.tab === name)));
    document.querySelectorAll('.tabpanel').forEach((p) => { p.hidden = p.id !== `tab-${name}`; });
  }
  document.querySelectorAll('.tabs button').forEach((b) => b.addEventListener('click', () => openTab(b.dataset.tab)));

  // ---------------- поврзување преку настани ----------------
  bus.on('state:changed', (s) => {
    robot.setJoints(s.q);
    robot.setGripper(s.gripper);
    if (s.animating || s.source === 'follow' || s.source === 'fk-slider') trail.push(s.fk.p);
    ellipsoid.update(s.analysis.ellipsoid);
  });
  bus.on('anim:start', () => trail.clear());
  bus.on('message', (m) => showToast($('#toasts'), m));
  bus.on('api:status', ({ connected, clients }) => {
    const el = $('#api-status');
    el.classList.toggle('on', connected);
    el.textContent = connected ? `API: поврзано${clients ? ` (${clients} клиенти)` : ''}` : 'API: исклучено';
  });
  bus.on('ik:result', (r) => {
    if (!r.ok) showToast($('#toasts'), { level: 'err', title: r.error.title, details: r.error.details });
  });

  let workspaceReady = null;
  const ensureWorkspace = () => {
    if (workspaceReady) return workspaceReady;
    const toast = showToast($('#toasts'), { level: 'ok', title: 'Се пресметува работниот простор…', timeout: 30000 });
    workspaceReady = new Promise((resolve) => setTimeout(() => {
      const t0 = performance.now();
      const ws = sampleWorkspace(model, { samples: config.workspace?.samples ?? 20000, seed: config.workspace?.seed ?? 1, L: config.singularity?.characteristicLength_mm });
      workspace.build(ws);
      toast.remove();
      showToast($('#toasts'), { level: 'ok', title: `Работен простор: ${ws.count} точки (${((performance.now() - t0) / 1000).toFixed(1)} s)`, details: [`Досег на TCP до ${(Math.max(...ws.profile.rows.map((r) => r.rMax)) / 1000).toFixed(3)} m од оската; висина ${(ws.bounds.min[2] / 1000).toFixed(3)}–${(ws.bounds.max[2] / 1000).toFixed(3)} m.`], timeout: 5000 });
      resolve(ws);
    }, 30));
    return workspaceReady;
  };

  const view = { frames: true, labels: true, edges: true, grid: true, ghost: false, trail: true, target: true, points: false, workspace: false, ellipsoid: false };
  bus.on('view:toggle', async ({ key, value }) => {
    view[key] = value;
    switch (key) {
      case 'frames':
        robot.setFramesVisible(value);
        framesBtn.setAttribute('aria-pressed', String(value));
        break;
      case 'labels': robot.frameGroup.forEach((f) => { f.userData.label.visible = value; }); break;
      case 'edges': robot.setEdgesVisible(value); break;
      case 'grid': sm.gridGroup.visible = value; break;
      case 'ghost': robot.setGhost(value); break;
      case 'trail': trail.setVisible(value); break;
      case 'target': target.setVisible(value); break;
      case 'ellipsoid': ellipsoid.setVisible(value); ellipsoid.update(controller.lastState.analysis.ellipsoid); break;
      case 'points': if (value) await ensureWorkspace(); workspace.setPoints(view.points); break;
      case 'workspace': if (value) await ensureWorkspace(); workspace.setShell(view.workspace); break;
      default: break;
    }
    bus.emit('view:state', { key, value });
  });

  bus.on('variant:change', async ({ id }) => {
    const v = await robot.loadVariant(id);
    store.set('robotska-raka:variant', v.id);
    vsel.value = v.id;
    bus.emit('variant:changed', { id: v.id });
    showToast($('#toasts'), { level: 'ok', title: `STL модел: ${v.label}`, timeout: 2500 });
  });

  // кратенки
  window.addEventListener('keydown', (e) => {
    if (e.target.closest('input, select, textarea')) return;
    if (e.key === 'h' || e.key === 'H') bus.emit('request:home', { animate: true });
    if (e.key === 'f' || e.key === 'F') bus.emit('view:toggle', { key: 'frames', value: !view.frames });
    if (e.key === 'Escape') bus.emit('request:stop');
  });

  // ---------------- главна јамка ----------------
  sm.onFrame((dt) => controller.update(dt));
  controller.emit('init');
  if (STATIC_DEMO) {
    // онлајн демо: нема сервер, па REST/WebSocket се достапни само во локалната верзија
    const el = $('#api-status');
    el.textContent = 'API: само локално';
    el.title = 'REST API и WebSocket работат кога проектот се стартува локално (start.bat / npm start).';
  } else {
    new ApiBridge(bus, controller, model);
  }
  if (overridden) showToast($('#toasts'), { level: 'warn', title: 'Се користи вчитана (изменета) конфигурација', details: ['Поставки → „Врати оригинал“ за враќање.'] });

  // за тестирање/дебагирање од конзола
  window.__app = { bus, model, controller, robot, sm, workspace, target, openTab };
}

boot().catch((err) => {
  console.error(err);
  const t = document.getElementById('loading-text');
  if (!t) return;
  t.textContent = /webgl/i.test(err.message)
    ? 'Прелистувачот нема пристап до 3Д графика (WebGL). Вклучете „hardware acceleration“ во поставките на прелистувачот или отворете ја страницата во друг прелистувач (Chrome, Edge, Firefox).'
    : `Грешка при стартување: ${err.message}`;
});
