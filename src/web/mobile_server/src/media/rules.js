'use strict';

const { MODE_NAMES, TASK_NAMES } = require('../ros/convert');

/** PICKUP: robot IDLE ama teslim onayi bekleniyor (sunucunun urettigi ek mod). */
const RULE_MODES = [...MODE_NAMES, 'PICKUP'];
const RESULT_NAMES = ['SUCCEEDED', 'CANCELED', 'ABORTED', 'ERROR'];
/** Asansor onayi adlari: none = onay beklenmiyor, other = bilinmeyen yeni adim (ruleEngine ayni adlari uretir). */
const ELEVATOR_WAITING_NAMES = ['none', 'door_open', 'floor_ready', 'resume', 'other'];
/** ElevatorRide.STAGE_* kodlarina karsilik gelen adlar; NONE = asama suren bir adim degil (kod 0). */
const ELEVATOR_STAGE_NAMES = ['NONE', 'ENTER_CABIN', 'EXIT_CABIN', 'TO_DOOR'];
const DEFAULT_REPEAT_MAX = 3;
const LAYOUTS = ['corner', 'banner', 'panel', 'fullscreen', 'none'];
const LOCAL_TRIGGERS = ['disconnected', 'reconnected', 'visual_tap'];
const ROLES = ['sound', 'speech', 'music', 'visual'];
const DEFAULT_MAX_LATE_MS = 2000;
const DEFAULT_MUSIC_VOLUME = 0.5;

/** Bir durumdan hangi durumlara gecilebilecegi; yalniz onceden indirme (prefetch) icin. */
const DEFAULT_TRANSITIONS = Object.freeze({
  BOOT: ['IDLE'],
  IDLE: ['NAVIGATING', 'MANUAL', 'ELEVATOR'],
  ELEVATOR: ['IDLE', 'HELP', 'FAULT'],
  MANUAL: ['IDLE'],
  NAVIGATING: ['BLOCKED', 'SUCCEEDED', 'PICKUP', 'RECOVERING', 'HELP'],
  BLOCKED: ['NAVIGATING', 'STUCK', 'HELP'],
  STUCK: ['RECOVERING', 'HELP'],
  RECOVERING: ['NAVIGATING', 'HELP', 'FAULT'],
  HELP: ['IDLE', 'NAVIGATING'],
  FAULT: ['IDLE'],
  PICKUP: ['IDLE'],
});

/**
 * Tek deger ya da listeyi listeye cevirir.
 * @param {*} value Deger.
 * @returns {string[]|null} Liste; deger yoksa null.
 */
function asList(value) {
  if (value === undefined || value === null || value === '') return null;
  return (Array.isArray(value) ? value : [value]).map(String);
}

/**
 * Negatif olmayan sayi okur.
 * @param {*} value Deger.
 * @param {number} fallback Gecersizse donecek deger.
 * @returns {number} Sayi.
 */
function asNumber(value, fallback) {
  const n = Number(value);
  return value !== null && value !== '' && Number.isFinite(n) && n >= 0 ? n : fallback;
}

/**
 * "when" blogunu dogrular.
 * @param {object} raw Ham kosul.
 * @returns {object} Normalize kosul.
 * @throws {Error} Kosul bos ya da isim bilinmiyorsa.
 */
function parseWhen(raw) {
  const when = {
    mode: asList(raw.mode),
    task_state: asList(raw.task_state),
    result: asList(raw.result),
    elevator_waiting: asList(raw.elevator_waiting),
    elevator_stage: asList(raw.elevator_stage),
    battery_below: asNumber(raw.battery_below, null),
    distance_below: asNumber(raw.distance_below, null),
  };
  const check = (list, names, label) => (list || []).forEach((name) => {
    if (!names.includes(name)) throw new Error(`bilinmeyen ${label}: ${name}`);
  });
  check(when.mode, RULE_MODES, 'mode');
  check(when.task_state, TASK_NAMES, 'task_state');
  check(when.result, RESULT_NAMES, 'result');
  check(when.elevator_waiting, ELEVATOR_WAITING_NAMES, 'elevator_waiting');
  check(when.elevator_stage, ELEVATOR_STAGE_NAMES, 'elevator_stage');
  const given = Object.values(when).filter((v) => v !== null).length;
  if (given === 0) throw new Error('"when" kosulu bos');
  if (when.result && given > 1) throw new Error('result baska kosulla birlestirilemez');
  return when;
}

/**
 * Kuralin icerik kismini (ses, konusma, gorsel, gosterim) okur.
 * @param {object} raw Ham kayit.
 * @param {function(string): void} warn Uyari fonksiyonu.
 * @returns {object} {sound, speech, music, music_volume, visual, display, priority, max_late_ms,
 *   speech_delay_ms, cooldown_ms, repeat_ms, repeat_max, reminder}. reminder: kosul surerken her
 *   repeat_ms'de yalniz konusmayi (repeat_speech) tekrarlayan icerik; yoksa null.
 */
function parseContent(raw, warn) {
  const display = raw.display && typeof raw.display === 'object' ? { ...raw.display } : {};
  const hasPicture = Boolean(raw.visual || display.text);
  if (!display.layout) display.layout = hasPicture ? 'corner' : 'none';
  if (!LAYOUTS.includes(display.layout)) {
    warn(`${raw.id || 'local'}: bilinmeyen layout "${display.layout}" (tablet corner uygular)`);
  }
  const speech = asList(raw.speech);
  const repeatMs = asNumber(raw.repeat_s, 0) * 1000;
  const reminderSpeech = asList(raw.repeat_speech) || speech;
  return {
    reminder: repeatMs > 0 && reminderSpeech
      ? { sound: null, speech: reminderSpeech, music: null, music_volume: DEFAULT_MUSIC_VOLUME,
        visual: null, display: { layout: 'none' }, priority: asNumber(raw.priority, 0),
        max_late_ms: asNumber(raw.max_late_ms, DEFAULT_MAX_LATE_MS), speech_delay_ms: 0,
        cooldown_ms: 0 }
      : null,
    repeat_ms: repeatMs,
    repeat_max: Math.floor(asNumber(raw.repeat_max, DEFAULT_REPEAT_MAX)),
    sound: asList(raw.sound),
    speech,
    music: asList(raw.music),
    music_volume: Math.min(asNumber(raw.music_volume, DEFAULT_MUSIC_VOLUME), 1),
    visual: asList(raw.visual),
    display,
    priority: asNumber(raw.priority, 0),
    max_late_ms: asNumber(raw.max_late_ms, DEFAULT_MAX_LATE_MS),
    speech_delay_ms: asNumber(raw.speech_delay_ms, 0),
    cooldown_ms: asNumber(raw.cooldown_s, 0) * 1000,
  };
}

/**
 * Tek kurali normalize eder.
 * @param {object} raw Ham kural.
 * @param {function(string): void} warn Uyari fonksiyonu.
 * @returns {object} Kural.
 * @throws {Error} Kural gecersizse.
 */
function parseRule(raw, warn) {
  if (!raw || typeof raw.id !== 'string' || raw.id === '') throw new Error('id eksik');
  if (!raw.when || typeof raw.when !== 'object') throw new Error('"when" eksik');
  const when = parseWhen(raw.when);
  const kind = raw.kind === 'scene' ? 'scene' : 'cue';
  if (kind === 'scene' && when.result) throw new Error('result kosulu yalniz cue olabilir');
  const content = parseContent(raw, warn);
  if (kind === 'scene' && content.repeat_ms > 0) {
    warn(`${raw.id}: repeat_s yalniz cue kurallarinda gecerli, yok sayildi`);
    content.repeat_ms = 0;
    content.reminder = null;
  }
  if (kind === 'cue' && content.music) {
    warn(`${raw.id}: music yalniz "kind: scene" kurallarinda calar, yok sayildi`);
    content.music = null;
  }
  return {
    id: raw.id,
    kind,
    when,
    for_ms: asNumber(raw.when.for_s, 0) * 1000,
    ...content,
  };
}

/**
 * rules.yaml belgesini dogrular. Hatali tek kural atlanir, digerleri calisir.
 * @param {object|null} doc Cozulmus YAML.
 * @param {function(string): void} warn Uyari fonksiyonu.
 * @returns {{rules:object[], local:object, transitions:object, pinned:string[], assets:object}} Sonuc.
 * @throws {Error} Belgenin genel yapisi hatali ise.
 */
function parseRules(doc, warn) {
  const root = doc || {};
  if (typeof root !== 'object' || Array.isArray(root)) throw new Error('kok bir harita olmali');
  if (root.rules && !Array.isArray(root.rules)) throw new Error('"rules" bir liste olmali');
  const seen = new Set();
  const rules = [];
  for (const raw of root.rules || []) {
    try {
      const rule = parseRule(raw, warn);
      if (seen.has(rule.id)) throw new Error('tekrarlayan id');
      seen.add(rule.id);
      rules.push(rule);
    } catch (err) {
      warn(`kural atlandi (${(raw && raw.id) || '?'}): ${err.message}`);
    }
  }
  const local = {};
  for (const [name, raw] of Object.entries(root.local || {})) {
    if (!LOCAL_TRIGGERS.includes(name)) warn(`bilinmeyen yerel tetik: ${name}`);
    else if (raw) {
      local[name] = parseContent(raw, warn);
      if (local[name].music) warn(`${name}: yerel tetikte music calmaz, yok sayildi`);
      local[name].music = null;
    }
  }
  const transitions = { ...DEFAULT_TRANSITIONS };
  for (const [key, value] of Object.entries(root.transitions || {})) {
    transitions[key] = asList(value) || [];
  }
  return {
    rules, local, transitions, pinned: asList(root.pinned) || [], assets: root.assets || {},
  };
}

module.exports = {
  parseRules, DEFAULT_TRANSITIONS, LAYOUTS, LOCAL_TRIGGERS, RESULT_NAMES, ROLES,
  ELEVATOR_WAITING_NAMES, ELEVATOR_STAGE_NAMES,
};
