/**
 * demo-assets.mjs — по „npm run build:demo“: ги претвора STL датотеките во dist-demo/
 * во base64 текст (.stl.txt), бидејќи статичкиот хостинг за онлајн демото не сервира .stl.
 * Апликацијата во демо режим ги декодира назад во бинарен STL пред STLLoader.
 */
import fs from 'node:fs';
import path from 'node:path';

const root = new URL('../dist-demo/models/', import.meta.url);
for (const variant of fs.readdirSync(root)) {
  const dir = path.join(root.pathname, variant);
  for (const f of fs.readdirSync(dir).filter((x) => x.endsWith('.stl'))) {
    const p = path.join(dir, f);
    fs.writeFileSync(`${p}.txt`, fs.readFileSync(p).toString('base64'));
    fs.unlinkSync(p);
  }
}
console.log('STL -> .stl.txt (base64) во dist-demo/models');
