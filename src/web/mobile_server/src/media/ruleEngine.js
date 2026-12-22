'use strict';

const { EventEmitter } = require('node:events');

/**
 * Durum kosullari saglaniyor mu (result kosullu kurallar burada eslesmez).
 * @param {object} when Kosul.
 * @param {{mode:?string,task_state:?string,battery:?number,distance:?number}} ctx Anlik durum.
 * @returns {boolean} Tum verilen kosullar dogruysa true.
 */
function matches(when, ctx) {
  if (when.result) return false;
  if (when.mode && !when.mode.includes(ctx.mode)) return false;
  if (when.task_state && !when.task_state.includes(ctx.task_state)) return false;
  if (when.battery_below !== null && !(ctx.battery !== null && ctx.battery < when.battery_below)) {
    return false;
  }
  if (when.distance_below !== null) {
    // Nav2 plan cikmadan once 0 bildirebilir; 0 "bilinmiyor" sayilir.
    const near = ctx.mode === 'NAVIGATING' && ctx.distance > 0 && ctx.distance < when.distance_below;
    if (!near) return false;
  }
  return true;
}

/**
 * Kurallari durum GECISLERINDE tetikler; ROS ve HTTP'den bagimsizdir.
 * Olaylar: 'cue' (kural) tek seferlik, 'scene' (kural|null, sira no) gecerli sahne degisti.
 */
class RuleEngine extends EventEmitter {
  /**
   * @param {{now?:function():number}} [opts] now: saat (test icin).
   */
  constructor({ now = Date.now } = {}) {
    super();
    this.now = now;
    this.context = { mode: null, task_state: null, battery: null, distance: null };
    this.rules = [];
    this.slots = new Map();
    this.lastFired = new Map();
    this.scene = null;
    this.sequence = 0;
  }

  /**
   * Kural setini degistirir. Zaten dogru olan kosullar icin cue yeniden calinmaz.
   * @param {object[]} rules Normalize kurallar.
   * @returns {void}
   */
  setRules(rules) {
    this.clearTimers();
    this.rules = rules;
    this.slots = new Map();
    this.scene = null;
    this.evaluate(true);
    this.updateScene(true);
  }

  /**
   * Durumu gunceller ve kurallari degerlendirir.
   * @param {object} patch Degisen alanlar.
   * @returns {void}
   */
  update(patch) {
    Object.assign(this.context, patch);
    this.evaluate(false);
    this.updateScene(false);
  }

  /**
   * Gorev sonucu olayina bagli cue kurallarini calistirir.
   * @param {string} status SUCCEEDED, CANCELED, ABORTED veya ERROR.
   * @returns {void}
   */
  result(status) {
    this.context.distance = null;
    this.rules.filter((r) => r.when.result && r.when.result.includes(status))
      .sort((a, b) => b.priority - a.priority)
      .forEach((rule) => this.fire(rule));
  }

  /**
   * Her kuralin yukselen/dusen kenarini isler.
   * @param {boolean} silent true ise cue calinmaz (kurallar yeniden yuklendi).
   * @returns {void}
   */
  evaluate(silent) {
    const fired = [];
    for (const rule of this.rules) {
      const slot = this.slots.get(rule.id);
      const now = matches(rule.when, this.context);
      if (now && !slot) {
        const fresh = { active: false, timer: null, seq: 0 };
        this.slots.set(rule.id, fresh);
        if (rule.for_ms > 0) {
          fresh.timer = setTimeout(() => {
            this.activate(fresh);
            if (rule.kind !== 'cue') this.updateScene(false);
            else if (!silent) this.fire(rule);
          }, rule.for_ms);
          fresh.timer.unref();
        } else {
          this.activate(fresh);
          if (rule.kind === 'cue' && !silent) fired.push(rule);
        }
      } else if (!now && slot) {
        clearTimeout(slot.timer);
        this.slots.delete(rule.id);
      }
    }
    fired.sort((a, b) => b.priority - a.priority).forEach((rule) => this.fire(rule));
  }

  /**
   * Kural yuvasini etkin isaretler.
   * @param {object} slot Yuva.
   * @returns {void}
   */
  activate(slot) {
    this.sequence += 1;
    Object.assign(slot, { active: true, seq: this.sequence });
  }

  /**
   * Bekleme suresi dolduysa cue yayar.
   * @param {object} rule Kural.
   * @returns {void}
   */
  fire(rule) {
    const now = this.now();
    const last = this.lastFired.get(rule.id);
    if (last !== undefined && now - last < rule.cooldown_ms) return;
    this.lastFired.set(rule.id, now);
    this.sequence += 1;
    this.emit('cue', rule, this.sequence);
  }

  /**
   * Etkin sahne kurallarindan en oncelikli olani secer; degistiyse yayar.
   * @param {boolean} force true ise degismese de yayar.
   * @returns {void}
   */
  updateScene(force) {
    let best = null;
    for (const rule of this.rules) {
      const slot = this.slots.get(rule.id);
      if (rule.kind !== 'scene' || !slot || !slot.active) continue;
      if (!best || rule.priority > best.rule.priority) best = { rule, seq: slot.seq };
    }
    const same = (best && this.scene && best.seq === this.scene.seq) || (!best && !this.scene);
    this.scene = best;
    if (force || !same) this.emit('scene', best ? best.rule : null, best ? best.seq : 0);
  }

  /**
   * Bekleyen sure kosulu zamanlayicilarini iptal eder.
   * @returns {void}
   */
  clearTimers() {
    this.slots.forEach((slot) => clearTimeout(slot.timer));
  }
}

module.exports = { RuleEngine, matches };
