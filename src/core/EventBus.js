/**
 * EventBus.js — едноставен систем за настани (publish/subscribe).
 *
 * Спецификацијата препорачува „event-based архитектура за комуникација помеѓу UI и
 * 3Д сцената“. Ниту еден модул не повикува директно друг: UI објавува барања
 * (на пр. 'request:joints'), контролерот ги извршува и објавува нова состојба
 * ('state:changed'), а сцената и панелите само реагираат на настаните.
 *
 * Главни настани:
 *   request:joints   {q?, gripper?, animate?, source}   – UI/API бара нови агли
 *   request:ik       {target, mode, motion}              – UI/API бара IK
 *   state:changed    {q, gripper, fk, analysis, source}  – нова состојба на раката
 *   ik:result        {ok, solutions, error, ...}
 *   target:changed   {p, R, source}                      – целта е поместена
 *   view:toggle      {key, value}                        – вклучи/исклучи приказ
 *   message          {level, title, details}             – известување до корисникот
 */
export class EventBus {
  constructor() {
    this.handlers = new Map();
    this.taps = new Set();
    this.debug = false;
  }

  /** Слушател за секој настан (сцената го користи за да знае кога треба да се исцрта). */
  onAny(fn) { this.taps.add(fn); return () => this.taps.delete(fn); }

  /** Претплата; враќа функција за откажување. */
  on(type, fn) {
    if (!this.handlers.has(type)) this.handlers.set(type, new Set());
    this.handlers.get(type).add(fn);
    return () => this.handlers.get(type)?.delete(fn);
  }

  once(type, fn) {
    const off = this.on(type, (p) => { off(); fn(p); });
    return off;
  }

  emit(type, payload = {}) {
    if (this.debug) console.debug('[event]', type, payload);
    for (const fn of this.taps) fn(type);
    const set = this.handlers.get(type);
    if (!set) return;
    for (const fn of [...set]) {
      try { fn(payload); } catch (err) { console.error(`Грешка во обработувач за „${type}“`, err); }
    }
  }
}

export const bus = new EventBus();
