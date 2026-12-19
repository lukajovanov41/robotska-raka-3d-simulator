/**
 * server.js — HTTP сервер: апликација + REST API + WebSocket за надворешна контрола.
 *
 *   npm start            -> развоен режим (Vite middleware, без build)
 *   npm run prod         -> vite build + сервирање од dist/
 *   node server/server.js --port 5173 --open
 *
 * Архитектура:
 *   надворешен клиент ──REST/WS──► server ──WS (role=app)──► прелистувач (симулатор)
 *   Командите што ја движат раката се препраќаат до отворената апликација.
 *   FK/IK пресметките (/api/fk, /api/ik со execute:false) се извршуваат и на серверот,
 *   со истиот кинематички модул (src/kinematics), па работат и без отворен прелистувач.
 */
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';
import { WebSocketServer } from 'ws';
import { RobotModel } from '../src/kinematics/RobotModel.js';
import { IKSolver } from '../src/kinematics/ik.js';
import { analyzeJacobian } from '../src/kinematics/jacobian.js';
import { DEG, RAD, RfromRPY } from '../src/kinematics/transforms.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const args = process.argv.slice(2);
const PROD = args.includes('--prod');
const OPEN = args.includes('--open');
let PORT = Number(process.env.PORT || (args.includes('--port') ? args[args.indexOf('--port') + 1] : 5173));

const config = JSON.parse(fs.readFileSync(path.join(ROOT, 'public/config/robot-config.json'), 'utf8'));
const model = new RobotModel(config);
const ik = new IKSolver(model);

/* ------------------------------------------------------------------ */
/*  WebSocket: апликација (role=app) и клиенти (role=client)           */
/* ------------------------------------------------------------------ */
const wss = new WebSocketServer({ noServer: true });
let app = null; // WebSocket до симулаторот
let lastState = null;
const clients = new Set();
const pending = new Map(); // id -> {resolve, reject, timer}
let nextId = 1;

function sendToApp(command, params = {}, timeout = 8000) {
  return new Promise((resolve, reject) => {
    if (!app || app.readyState !== 1) {
      const err = new Error('Симулаторот не е отворен во прелистувач. Отворете ја апликацијата и обидете се повторно.');
      err.status = 503;
      return reject(err);
    }
    const id = nextId++;
    const timer = setTimeout(() => { pending.delete(id); reject(Object.assign(new Error('Истече времето за одговор од апликацијата.'), { status: 504 })); }, timeout);
    pending.set(id, { resolve, reject, timer });
    app.send(JSON.stringify({ type: 'command', id, command, params }));
  });
}

function broadcast(obj) {
  const s = JSON.stringify(obj);
  for (const c of clients) if (c.readyState === 1) c.send(s);
}

function notifyAppClients() {
  if (app?.readyState === 1) app.send(JSON.stringify({ type: 'clients', count: clients.size }));
}

wss.on('connection', (ws, req) => {
  const role = new URL(req.url, 'http://x').searchParams.get('role') || 'client';
  if (role === 'app') {
    if (app && app !== ws) app.close();
    app = ws;
    console.log('[ws] симулаторот е поврзан');
    ws.on('message', (raw) => {
      let msg; try { msg = JSON.parse(raw); } catch { return; }
      if (msg.type === 'state' || msg.type === 'hello') { lastState = msg.state; broadcast({ type: 'state', state: msg.state }); }
      if (msg.type === 'reply') {
        const p = pending.get(msg.id);
        if (p) { clearTimeout(p.timer); pending.delete(msg.id); msg.ok ? p.resolve(msg.result) : p.reject(Object.assign(new Error(msg.error), { status: 400 })); }
      }
    });
    ws.on('close', () => { if (app === ws) { app = null; console.log('[ws] симулаторот се исклучи'); } });
    notifyAppClients();
  } else {
    clients.add(ws);
    ws.send(JSON.stringify({ type: 'welcome', appConnected: !!app, commands: COMMANDS, state: lastState }));
    notifyAppClients();
    ws.on('message', async (raw) => {
      let msg; try { msg = JSON.parse(raw); } catch { return ws.send(JSON.stringify({ type: 'error', error: 'Неважечки JSON' })); }
      const { id, command, params } = msg;
      try {
        const result = LOCAL[command] ? LOCAL[command](params || {}) : await sendToApp(command, params);
        ws.send(JSON.stringify({ type: 'reply', id, ok: true, result }));
      } catch (err) {
        ws.send(JSON.stringify({ type: 'reply', id, ok: false, error: err.message }));
      }
    });
    ws.on('close', () => { clients.delete(ws); notifyAppClients(); });
  }
});

const COMMANDS = ['getState', 'setJoints', 'gripper', 'home', 'stop', 'moveIK', 'jacobian', 'record', 'trajectory', 'fk', 'ik'];

/* ------------------------------------------------------------------ */
/*  Пресметки на серверот (без прелистувач)                            */
/* ------------------------------------------------------------------ */
const LOCAL = {
  fk({ joints }) {
    if (!Array.isArray(joints) || joints.length !== model.n) throw Object.assign(new Error(`„joints“ мора да има ${model.n} вредности во степени.`), { status: 400 });
    const q = joints.map((v) => v * DEG);
    const f = model.fk(q);
    const A = analyzeJacobian(model, q);
    return {
      position_m: f.p.map((v) => +(v / 1000).toFixed(6)),
      rpy_deg: f.rpy.map((v) => +(v * RAD).toFixed(4)),
      T: f.T.map((r) => r.map((v, j) => +(j === 3 ? v / 1000 : v).toFixed(6))),
      withinLimits: model.withinLimits(q),
      singularity: { level: A.level, sigmaMin: A.sigma[A.sigma.length - 1], cond: A.cond },
    };
  },
  ik({ position, rpy = [0, 0, 0], mode = 'pose' }) {
    if (!Array.isArray(position) || position.length !== 3) throw Object.assign(new Error('„position“ мора да биде [x, y, z] во метри.'), { status: 400 });
    const res = ik.solve({ p: position.map((v) => v * 1000), R: mode === 'position' ? null : RfromRPY(...rpy.map((v) => v * DEG)) }, { mode, current: model.home });
    if (!res.ok) return { reachable: false, error: res.error };
    return {
      reachable: true,
      solutions: res.solutions.map((s) => ({ label: s.label, joints_deg: s.q.map((v) => +(v * RAD).toFixed(3)), positionError_mm: +s.posErr.toFixed(4), orientationError_deg: +(s.oriErr * RAD).toFixed(3) })),
    };
  },
};

/* ------------------------------------------------------------------ */
/*  REST                                                               */
/* ------------------------------------------------------------------ */
const ROUTES = {
  'GET /api': () => ({
    name: 'Роботска рака — REST API',
    units: { angles: 'степени', position: 'метри', gripper: '%' },
    endpoints: {
      'GET /api/health': 'статус на серверот и врската со симулаторот',
      'GET /api/config': 'JSON конфигурација на роботот',
      'GET /api/state': 'тековни агли, позиција и ориентација на TCP',
      'POST /api/joints': '{ joints: [q1..q5] | {q1:..}, gripper?, animate?, duration? }',
      'POST /api/gripper': '{ value: 0..100 }',
      'POST /api/home': 'почетна поза',
      'POST /api/stop': 'запира тековно движење',
      'POST /api/ik': '{ position: [x,y,z], rpy?: [r,p,y], mode?: "pose"|"position", motion?: "joint"|"cartesian", execute?: true }',
      'POST /api/fk': '{ joints: [q1..q5] } -> позиција/ориентација (се пресметува на серверот)',
      'GET /api/jacobian': 'Јакобијан и сингуларни вредности за тековната поза',
      'POST /api/record': '{ action: "start"|"stop"|"clear" }',
      'GET /api/trajectory?format=json|csv': 'снимената траекторија',
      'WS /ws': 'пораки { id, command, params } (истите команди) + известувања { type: "state" } 10×/s',
    },
  }),
  'GET /api/health': () => ({ ok: true, appConnected: !!app, wsClients: clients.size, uptime_s: Math.round(process.uptime()) }),
  'GET /api/config': () => config,
  'GET /api/state': async () => (app ? sendToApp('getState') : offline()),
  'POST /api/joints': (b) => sendToApp('setJoints', b),
  'POST /api/gripper': (b) => sendToApp('gripper', b),
  'POST /api/home': () => sendToApp('home'),
  'POST /api/stop': () => sendToApp('stop'),
  'POST /api/ik': (b) => (b.execute === false || !app ? { ...LOCAL.ik(b), computedOn: 'server', note: app ? undefined : 'Симулаторот не е отворен — решението е пресметано, но не е извршено.' } : sendToApp('moveIK', b)),
  'POST /api/fk': (b) => LOCAL.fk(b),
  'GET /api/jacobian': () => sendToApp('jacobian'),
  'POST /api/record': (b) => sendToApp('record', b),
  'GET /api/trajectory': (b, q) => sendToApp('trajectory', { format: q.get('format') || 'json' }),
};

function offline() {
  const err = new Error('Симулаторот не е отворен во прелистувач.');
  err.status = 503;
  throw err;
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    let data = '';
    req.on('data', (c) => { data += c; if (data.length > 1e6) req.destroy(); });
    req.on('end', () => { if (!data) return resolve({}); try { resolve(JSON.parse(data)); } catch { reject(Object.assign(new Error('Телото на барањето не е валиден JSON.'), { status: 400 })); } });
  });
}

async function handleApi(req, res, url) {
  res.setHeader('Access-Control-Allow-Origin', '*');
  res.setHeader('Access-Control-Allow-Headers', 'Content-Type');
  res.setHeader('Access-Control-Allow-Methods', 'GET, POST, OPTIONS');
  if (req.method === 'OPTIONS') { res.writeHead(204); return res.end(); }
  const route = ROUTES[`${req.method} ${url.pathname.replace(/\/$/, '')}`];
  if (!route) {
    res.writeHead(404, { 'Content-Type': 'application/json; charset=utf-8' });
    return res.end(JSON.stringify({ ok: false, error: `Непознат endpoint ${req.method} ${url.pathname}. Видете GET /api.` }));
  }
  try {
    const body = req.method === 'POST' ? await readBody(req) : {};
    const result = await route(body, url.searchParams);
    if (typeof result === 'string') {
      res.writeHead(200, { 'Content-Type': 'text/csv; charset=utf-8' });
      return res.end(result);
    }
    res.writeHead(200, { 'Content-Type': 'application/json; charset=utf-8' });
    res.end(JSON.stringify({ ok: true, result }, null, 2));
  } catch (err) {
    res.writeHead(err.status || 500, { 'Content-Type': 'application/json; charset=utf-8' });
    res.end(JSON.stringify({ ok: false, error: err.message }));
  }
}

/* ------------------------------------------------------------------ */
/*  Статички датотеки (prod) / Vite middleware (dev)                   */
/* ------------------------------------------------------------------ */
const MIME = { '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css', '.json': 'application/json', '.stl': 'model/stl', '.svg': 'image/svg+xml', '.woff2': 'font/woff2', '.woff': 'font/woff', '.png': 'image/png', '.csv': 'text/csv', '.md': 'text/markdown; charset=utf-8' };
function serveStatic(req, res, url) {
  const base = url.pathname.startsWith('/examples/') ? ROOT : path.join(ROOT, 'dist');
  let file = path.normalize(path.join(base, decodeURIComponent(url.pathname)));
  if (!file.startsWith(base)) { res.writeHead(403); return res.end(); }
  if (fs.existsSync(file) && fs.statSync(file).isDirectory()) file = path.join(file, 'index.html');
  if (!fs.existsSync(file)) file = path.join(ROOT, 'dist', 'index.html');
  res.writeHead(200, { 'Content-Type': MIME[path.extname(file)] || 'application/octet-stream' });
  fs.createReadStream(file).pipe(res);
}

async function main() {
  let vite = null;
  const server = http.createServer(async (req, res) => {
    const url = new URL(req.url, 'http://localhost');
    if (url.pathname === '/api' || url.pathname.startsWith('/api/')) return handleApi(req, res, url);
    if (vite) return vite.middlewares(req, res, () => { res.writeHead(404); res.end(); });
    return serveStatic(req, res, url);
  });
  server.on('upgrade', (req, socket, head) => {
    const { pathname } = new URL(req.url, 'http://localhost');
    if (pathname === '/ws') wss.handleUpgrade(req, socket, head, (ws) => wss.emit('connection', ws, req));
    // останатите upgrade барања (Vite HMR) ги обработува Vite
  });

  if (!PROD) {
    const { createServer } = await import('vite');
    vite = await createServer({ root: ROOT, server: { middlewareMode: true, hmr: { server } }, appType: 'spa', logLevel: 'warn' });
  } else if (!fs.existsSync(path.join(ROOT, 'dist', 'index.html'))) {
    console.error('Нема dist/. Стартувајте „npm run build“ или „npm start“ (развоен режим).');
    process.exit(1);
  }

  const listen = (port, tries = 10) => new Promise((resolve, reject) => {
    server.once('error', (e) => (e.code === 'EADDRINUSE' && tries > 0 ? resolve(listen(port + 1, tries - 1)) : reject(e)));
    server.listen(port, () => resolve(port));
  });
  PORT = await listen(PORT);
  const url = `http://localhost:${PORT}/`;
  console.log('\n  Роботска рака — 3Д симулатор');
  console.log(`  Апликација:     ${url}`);
  console.log(`  REST API:       ${url}api`);
  console.log(`  WebSocket:      ws://localhost:${PORT}/ws`);
  console.log(`  Пример клиент:  ${url}examples/client.html`);
  console.log(`  Режим:          ${PROD ? 'production (dist/)' : 'развоен (Vite)'}\n  Ctrl+C за стоп.\n`);
  if (OPEN) {
    const cmd = process.platform === 'win32' ? ['cmd', ['/c', 'start', '', url]] : process.platform === 'darwin' ? ['open', [url]] : ['xdg-open', [url]];
    try { spawn(cmd[0], cmd[1], { stdio: 'ignore', detached: true }).unref(); } catch { /* ignore */ }
  }
}

main().catch((err) => { console.error(err); process.exit(1); });
