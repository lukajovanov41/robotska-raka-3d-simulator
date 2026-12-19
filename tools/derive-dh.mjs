/**
 * derive-dh.mjs — ја печати модифицираната DH табела изведена од robot-config.json
 * и ја проверува наспроти физичкиот модел (URDF-стил) на случајни пози.
 *
 *   npm run derive-dh
 */
import fs from 'node:fs';
import { RobotModel } from '../src/kinematics/RobotModel.js';
import { RAD } from '../src/kinematics/transforms.js';

const config = JSON.parse(fs.readFileSync(new URL('../public/config/robot-config.json', import.meta.url)));
const m = new RobotModel(config);
const f = (v, d) => (Math.abs(v) < 5e-12 ? 0 : v).toFixed(d);

console.log('\nМодифицирана DH табела (Craig), должини во mm:\n');
console.log('| i | α(i−1) [°] | a(i−1) [mm] | d(i) [mm] | θ(i) |');
console.log('|---|-----------|-------------|-----------|------|');
m.dh.rows.forEach((r, i) => {
  const off = r.offset * RAD;
  console.log(`| ${i + 1} | ${f(r.alpha * RAD, 1)} | ${f(r.a, 3)} | ${f(r.d, 3)} | q${i + 1}${Math.abs(off) > 1e-9 ? ` ${off < 0 ? '−' : '+'} ${Math.abs(off).toFixed(0)}°` : ''} |`);
});
console.log('\nАлат ⁵T_T:');
m.dh.tool.forEach((row) => console.log('  [' + row.map((v) => f(v, 4).padStart(9)).join(' ') + ' ]'));

let maxP = 0;
for (let k = 0; k < 2000; k++) {
  const q = m.joints.map((j) => j.min + Math.random() * (j.max - j.min));
  const a = m.fk(q).T, b = m.fkPhysical(q).T;
  for (let i = 0; i < 3; i++) for (let j = 0; j < 4; j++) maxP = Math.max(maxP, Math.abs(a[i][j] - b[i][j]));
}
console.log(`\nПроверка DH ↔ физичка верига на 2000 случајни пози: макс. разлика ${maxP.toExponential(2)}\n`);
