/**
 * SettingsPanel.js — избор на STL модел, приказ, брзина, JSON конфигурација и API.
 */
import { h, download, pickFile } from './dom.js';

export class SettingsPanel {
  constructor(root, model, config, bus, hooks) {
    this.bus = bus;
    root.append(h('h3', {}, 'STL модел'),
      h('p', { class: 'note' }, 'Истата рака во две изведби од оригиналните STL датотеки. Кинематиката е иста; разликата е во центрирачките прстени на лежиштата.'));
    this.variant = h('select', { 'aria-label': 'STL варијанта' }, config.variants.map((v) => h('option', { value: v.id }, v.label)));
    this.variant.addEventListener('change', () => bus.emit('variant:change', { id: this.variant.value }));
    root.append(h('div', { class: 'box', 'data-spec': 'variant' }, this.variant));
    bus.on('variant:changed', ({ id }) => { this.variant.value = id; });

    root.append(h('h3', {}, 'Приказ'));
    const box = h('div', { class: 'box', 'data-spec': 'view-toggles' });
    const toggles = [
      ['frames', 'Координатни системи на зглобовите', 'DH рамки {0}–{5} и рамка на алатот {T}; X црвена, Y зелена, Z сина.', true],
      ['labels', 'Ознаки на рамките', '', true],
      ['edges', 'Рабови на деловите', 'Тенки линии на острите рабови на STL моделот.', true],
      ['grid', 'Мрежа на подлогата', 'Ситна мрежа 1 cm, крупна 5 cm.', true],
      ['ghost', 'Проѕирни делови', 'Корисно за гледање на рамките внатре во раката.', false],
      ['trail', 'Исцртувај ја патеката на TCP', '', true],
      ['target', 'Маркер за целта (IK)', 'Повлечете го со стрелките; R менува помеѓу поместување и ротација.', true],
      ['points', 'Достижливи точки', '', false],
      ['workspace', 'Обвивка на работниот простор', '', false],
      ['ellipsoid', 'Елипсоид на манипулабилност', '', false],
    ];
    this.checks = {};
    for (const [key, label, hint, def] of toggles) {
      const input = h('input', { type: 'checkbox', checked: def });
      input.addEventListener('change', () => bus.emit('view:toggle', { key, value: input.checked }));
      this.checks[key] = input;
      box.append(h('label', { class: 'check' }, input, h('span', {}, label, hint ? h('small', {}, hint) : null)));
    }
    root.append(box);
    bus.on('view:state', ({ key, value }) => { if (this.checks[key]) this.checks[key].checked = value; });

    root.append(h('h3', {}, 'Брзина на анимација'));
    const speed = h('input', { type: 'range', min: 0.25, max: 3, step: 0.25, value: 1, 'aria-label': 'Брзина' });
    const speedOut = h('span', { class: 'note', style: { margin: 0 } }, '1.00×');
    speed.addEventListener('input', () => { speedOut.textContent = `${(+speed.value).toFixed(2)}×`; bus.emit('settings:speed', { value: +speed.value }); });
    root.append(h('div', { class: 'row' }, h('div', { class: 'grow' }, speed), speedOut));

    root.append(h('h3', {}, 'JSON конфигурација'),
      h('p', { class: 'note' }, 'Димензиите, оските и ограничувањата на зглобовите се вчитуваат при стартување од public/config/robot-config.json. Може да вчитате изменета конфигурација (на пр. други ограничувања) без менување на кодот.'),
      h('div', { class: 'row', 'data-spec': 'config' },
        h('button', { class: 'btn', onclick: () => download('robot-config.json', JSON.stringify(config, null, 2), 'application/json') }, 'Преземи ја тековната'),
        h('button', { class: 'btn', onclick: () => this.loadConfig() }, 'Вчитај друга…'),
        hooks.hasOverride() ? h('button', { class: 'btn', onclick: () => hooks.resetConfig() }, 'Врати оригинал') : null));

    root.append(h('h3', {}, 'Надворешна контрола (API)'),
      h('p', { class: 'note' }, hooks.staticDemo
        ? 'Ова е онлајн демо без сервер. REST API (/api/…) и WebSocket (/ws) работат во локалната верзија: start.bat или npm start, па пример клиентот examples/client.html.'
        : 'Серверот (npm start) нуди REST API на /api/… и WebSocket на /ws. Пример клиент: '),
      h('div', { class: 'row', 'data-spec': 'api' },
        hooks.staticDemo ? null : h('a', { class: 'btn', href: '/examples/client.html', target: '_blank', rel: 'noopener' }, 'Отвори пример клиент'),
        (this.apiState = h('span', { class: 'note', style: { margin: 0 } }, hooks.staticDemo ? 'Статус: само во локалната верзија' : 'Статус: се проверува…'))));
    bus.on('api:status', ({ connected, clients }) => {
      this.apiState.textContent = connected ? `Статус: поврзано${clients ? `, клиенти: ${clients}` : ''}` : 'Статус: нема сервер (статички режим)';
    });
    this.hooks = hooks;
  }

  async loadConfig() {
    const f = await pickFile('.json');
    if (!f) return;
    try {
      const cfg = JSON.parse(f.text);
      if (!Array.isArray(cfg.joints) || !cfg.tcpHome) throw new Error('Недостасуваат „joints“ или „tcpHome“.');
      this.hooks.applyConfig(cfg);
    } catch (err) {
      this.bus.emit('message', { level: 'err', title: 'Конфигурацијата не е вчитана', details: [err.message] });
    }
  }
}
