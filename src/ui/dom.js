/**
 * dom.js — мали помошни функции за градење на DOM без рамка (framework).
 */

/** h('div', {class:'x', onclick: fn}, 'текст', child...) */
export function h(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === undefined || v === null || v === false) continue;
    if (k === 'class') el.className = v;
    else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v);
    else if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v);
    else if (k === 'html') el.innerHTML = v;
    else if (v === true) el.setAttribute(k, '');
    else el.setAttribute(k, v);
  }
  for (const c of children.flat()) {
    if (c === null || c === undefined || c === false) continue;
    el.append(c instanceof Node ? c : document.createTextNode(String(c)));
  }
  return el;
}

export const fmt = (v, d = 2) => {
  if (!Number.isFinite(v)) return '—';
  const s = v.toFixed(d);
  return /^-0(\.0+)?$/.test(s) ? s.slice(1) : s; // без „−0.0“
};
export const fmtSigned = (v, d = 2) => (Number.isFinite(v) ? (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(d) : '—');

import { bus } from '../core/EventBus.js';

/** Преземање датотека (текст/JSON) од прелистувачот. */
export function download(filename, text, type = 'text/plain') {
  if (import.meta.env.VITE_DEMO === '1') {
    // во онлајн демото прелистувачот не дозволува преземања -> копирање во clipboard
    navigator.clipboard?.writeText(text).then(
      () => bus.emit('message', { level: 'ok', title: `${filename}: содржината е копирана`, details: ['Во онлајн демото преземањето е блокирано; во локалната верзија се зачувува датотека.'] }),
      () => bus.emit('message', { level: 'warn', title: 'Копирањето не успеа', details: ['Стартувајте ја локалната верзија (start.bat) за преземање датотеки.'] }));
    return;
  }
  const blob = new Blob([text], { type: `${type};charset=utf-8` });
  const a = h('a', { href: URL.createObjectURL(blob), download: filename });
  document.body.append(a);
  a.click();
  setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 500);
}

/** Отворање на локална датотека и читање како текст. */
export function pickFile(accept = '.json') {
  return new Promise((resolve) => {
    const input = h('input', { type: 'file', accept, style: { display: 'none' } });
    input.addEventListener('change', async () => {
      const f = input.files?.[0];
      resolve(f ? { name: f.name, text: await f.text() } : null);
      input.remove();
    });
    document.body.append(input);
    input.click();
  });
}

/** Известувања („toasts“) во горниот дел на 3Д погледот. */
export function showToast(container, { level = 'ok', title, details = [], timeout = 6000 }) {
  const el = h('div', { class: `toast ${level}`, role: level === 'err' ? 'alert' : 'status' },
    h('strong', {}, title),
    details.length ? h('ul', {}, details.map((d) => h('li', {}, d))) : null);
  container.append(el);
  setTimeout(() => el.remove(), timeout);
  while (container.children.length > 3) container.firstChild.remove();
  return el;
}
