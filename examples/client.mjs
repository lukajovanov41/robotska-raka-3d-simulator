/**
 * Пример клиент (Node.js) за надворешна контрола на симулаторот.
 *
 *   1) npm start          (во друг терминал) и отворете ја апликацијата во прелистувач
 *   2) npm run client:example
 *
 * Демонстрира: REST (FK пресметка, движење на зглобови, IK) и WebSocket
 * (претплата на состојбата во реално време).
 */
import WebSocket from 'ws';

const BASE = process.env.SIM_URL || 'http://localhost:5173';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function api(method, path, body) {
  const res = await fetch(BASE + path, {
    method,
    headers: { 'Content-Type': 'application/json' },
    body: body ? JSON.stringify(body) : undefined,
  });
  const json = await res.json();
  if (!json.ok) throw new Error(`${method} ${path}: ${json.error}`);
  return json.result;
}

async function main() {
  console.log('Здравје:', await api('GET', '/api/health'));

  // FK се пресметува на серверот (работи и без отворен прелистувач)
  const fk = await api('POST', '/api/fk', { joints: [20, 15, -40, 0, 30] });
  console.log('FK за [20, 15, −40, 0, 30]°  ->  позиција', fk.position_m, 'm, RPY', fk.rpy_deg, '°');

  // WebSocket: следење на состојбата
  const ws = new WebSocket(BASE.replace('http', 'ws') + '/ws');
  let lastPrint = 0;
  ws.on('message', (raw) => {
    const msg = JSON.parse(raw);
    if (msg.type === 'state' && Date.now() - lastPrint > 500) {
      lastPrint = Date.now();
      const s = msg.state;
      console.log(`  [ws] TCP = (${s.position_m.join(', ')}) m   сингуларност: ${s.singularity.level}`);
    }
    if (msg.type === 'reply') console.log('  [ws] одговор:', msg.ok ? 'ok' : msg.error);
  });
  await new Promise((r) => ws.on('open', r));

  const health = await api('GET', '/api/health');
  if (!health.appConnected) {
    console.log('\nСимулаторот не е отворен во прелистувач — ги прескокнувам командите за движење.');
    ws.close();
    return;
  }

  console.log('\n1) Движење на зглобовите преку REST');
  await api('POST', '/api/joints', { joints: [30, 20, -50, 20, 40], gripper: 80 });
  await sleep(2500);

  console.log('2) Инверзна кинематика: цел (0.22, 0.10, 0.12) m, RPY (0, 45, 25)°');
  const ik = await api('POST', '/api/ik', { position: [0.22, 0.1, 0.12], rpy: [0, 45, 25], motion: 'joint' });
  console.log('   решенија:', ik.reachable ? ik.solutions.map((s) => s.label) : ik.error);
  await sleep(3000);

  console.log('3) Команда преку WebSocket: хватачот се затвора');
  ws.send(JSON.stringify({ id: 1, command: 'gripper', params: { value: 5 } }));
  await sleep(1500);

  console.log('4) Недостижна цел -> порака за грешка');
  const bad = await api('POST', '/api/ik', { position: [0.6, 0, 0.1], rpy: [0, 0, 0] });
  console.log('  ', bad.error.title, '-', bad.error.details[0]);

  console.log('5) Назад во почетна поза');
  await api('POST', '/api/home');
  await sleep(2500);
  ws.close();
}

main().catch((err) => { console.error(err.message); process.exit(1); });
