'use strict';

const { EventEmitter } = require('node:events');
const { MediaCatalog, floorFileKey } = require('./catalog');
const { RuleEngine } = require('./ruleEngine');
const { ROLES, ELEVATOR_WAITING_NAMES, ELEVATOR_STAGE_NAMES } = require('./rules');
const { MissionError } = require('../mission/missionService');

const MB = 1024 * 1024;
const PREVIEW_DURATION_S = 8;

/**
 * Medya katmani: katalog + kural motoru + acik/kapali anahtari. ROS olaylarindan tablete gidecek
 * 'media_config', 'prefetch', 'scene' ve 'cue' olaylarini uretir ('event' (ad, veri) olarak yayar).
 * Gorev komutlarina dokunmaz; kapaliyken yalniz durum izler, hicbir icerik yollamaz.
 */
class MediaService extends EventEmitter {
  /**
   * @param {{cfg:object, ros:object, mission:object, log?:object}} deps Bagimliliklar.
   */
  constructor({ cfg, ros, mission, log = console }) {
    super();
    this.cfg = cfg;
    this.ros = ros;
    this.mission = mission;
    this.log = log;
    this.enabled = Boolean(cfg.enabled);
    this.catalog = new MediaCatalog(this.cfg, log);
    this.engine = new RuleEngine();
    this.scene = { key: null };
    this.prefetchKey = '';
    this.timer = null;
    this.previewTimer = null;
  }

  /**
   * Katalogu okur, ROS olaylarini baglar ve dosya degisikligi denetimini baslatir.
   * @returns {void}
   */
  start() {
    // Sureli kurallar zamanlayicidan tetiklenir; burada yakalanmayan hata sunucuyu dusururdu.
    this.engine.on('cue', (rule, seq) => this.guard(() => this.onCue(rule, seq)));
    this.engine.on('scene', (rule, seq) => this.guard(() => this.onScene(rule, seq)));
    this.catalog.refresh();
    if (this.ros.lastState) this.engine.update(this.stateContext(this.ros.lastState));
    if (this.ros.lastBattery) this.engine.update({ battery: this.ros.lastBattery.percentage });
    this.engine.setRules(this.catalog.parsed.rules);
    // Medya hatasi gorev akisini asla bozmamali: her ROS isleyicisi hatayi yutar ve gunluge yazar.
    const listen = (event, handler) => this.ros.on(event, (data) => this.guard(() => handler(data)));
    listen('state', () => this.refreshState());
    listen('battery', (battery) => this.engine.update({ battery: battery.percentage }));
    listen('goal_feedback', (fb) => this.engine.update({ distance: fb.distance_remaining }));
    this.mission.on('result', (result) => this.guard(() => {
      // Once teslim beklemesi islenir: IDLE kurallari varis anonsunun uzerine calmasin.
      this.refreshState();
      this.engine.result(result.status);
    }));
    this.mission.on('pickup', () => this.guard(() => this.refreshState()));
    this.timer = setInterval(() => this.guard(() => this.reload()), this.cfg.reload_s * 1000);
    this.timer.unref();
  }

  /**
   * Isi calistirir; hata olursa gunluge yazip devam eder.
   * @param {function(): void} job Is.
   * @returns {void}
   */
  guard(job) {
    try {
      job();
    } catch (err) {
      this.log.warn(`media: ${err.stack || err.message}`);
    }
  }

  /**
   * Son durumu motora uygular ve onceden indirme listesini yeniler.
   * @returns {void}
   */
  refreshState() {
    if (!this.ros.lastState) return;
    this.engine.update(this.stateContext(this.ros.lastState));
    this.publishPrefetch(false);
  }

  /**
   * ManagerState JSON'undan motor alanlarini cikarir.
   * @param {object} state Durum.
   * @returns {object} Motor yamasi.
   */
  stateContext(state) {
    const waiting = state.mode === 'IDLE' && this.mission.awaitingPickup();
    const asked = state.elevator_waiting_for || 'none';
    const patch = {
      mode: waiting ? 'PICKUP' : state.mode,
      task_state: state.task_state,
      elevator_waiting: ELEVATOR_WAITING_NAMES.includes(asked) ? asked : 'other',
      elevator_stage: ELEVATOR_STAGE_NAMES[state.elevator_stage] || 'NONE',
    };
    if (state.mode !== 'NAVIGATING') patch.distance = null;
    return patch;
  }

  /**
   * Diskte degisiklik varsa kurallari yeniler ve tablete duyurur.
   * @returns {void}
   */
  reload() {
    if (!this.catalog.refresh()) return;
    this.log.warn(`media: icerik yenilendi (surum ${this.catalog.version})`);
    if (this.enabled) this.send('media_config', this.config());
    this.engine.setRules(this.catalog.parsed.rules);
    this.publishPrefetch(true);
  }

  /**
   * Olayi dinleyicilere iletir.
   * @param {string} name Olay adi.
   * @param {object} data Govde.
   * @returns {void}
   */
  send(name, data) {
    this.emit('event', name, data);
  }

  /**
   * Medyayi sunucu yeniden baslatilmadan acar/kapatir; kalici degildir.
   * @param {boolean} enabled Yeni durum.
   * @param {{purge?:boolean}} [opts] purge: tablet onbellegini de silsin.
   * @returns {{enabled:boolean}} Sonuc.
   */
  setEnabled(enabled, { purge = false } = {}) {
    clearTimeout(this.previewTimer);
    this.enabled = enabled;
    this.send('media_config', this.config(purge));
    if (enabled) {
      this.publishPrefetch(true);
      this.send('scene', this.scene);
    }
    return { enabled };
  }

  /**
   * Tabletin ayar paketi.
   * @param {boolean} [purge] Onbellek silinsin mi.
   * @returns {object} media_config govdesi.
   */
  config(purge = false) {
    if (!this.enabled) return { enabled: false, purge_cache: purge };
    const suspend = this.cfg.auto_suspend;
    const local = {};
    for (const [name, content] of Object.entries(this.catalog.parsed.local)) {
      const cue = this.build(`local:${name}`, content, `local:${name}`, null);
      if (cue) local[name] = { ...cue, cooldown_s: content.cooldown_ms / 1000 };
    }
    return {
      enabled: true,
      purge_cache: purge,
      version: this.catalog.version,
      cache_limit_bytes: Math.round(this.cfg.cache_limit_mb * MB),
      max_download_kb_s: this.cfg.max_download_kb_s,
      auto_suspend: {
        enabled: Boolean(suspend.enabled),
        command_ms: suspend.command_ms,
        min_kb_s: suspend.min_kb_s,
        suspend_s: suspend.suspend_s,
      },
      pinned: this.catalog.pinned,
      local,
    };
  }

  /**
   * Kural icerigini dosya kayitlariyla doldurup cue/scene govdesi uretir.
   * @param {string} id Kural kimligi.
   * @param {object} content Normalize icerik.
   * @param {string} key Tabletin tekrarlari ayirt ettigi anahtar.
   * @param {string|null} waypointId Hedef kimligi.
   * @param {string|null} [floorKey] Asansor hedef kati dosya anahtari.
   * @returns {object|null} Govde; calinacak/gosterilecek hicbir sey yoksa null.
   */
  build(id, content, key, waypointId, floorKey = null) {
    const { sound, speech, music, visual } = Object.fromEntries(ROLES.map(
      (role) => [role, this.catalog.resolve(content[role], role, waypointId, floorKey)]));
    const shows = content.display.layout !== 'none';
    if (!sound && !speech && !music && !(shows && (visual || content.display.text))) return null;
    return {
      key,
      id,
      priority: content.priority,
      max_late_ms: content.max_late_ms,
      speech_delay_ms: content.speech_delay_ms,
      sound,
      speech,
      music,
      music_volume: content.music_volume,
      visual: shows ? visual : null,
      display: content.display,
    };
  }

  /**
   * Asansorde basilacak katin dosya anahtari; gorev yoksa ya da kat bilinmiyorsa null.
   * @returns {string|null} Anahtar.
   */
  elevatorFloorKey() {
    return floorFileKey(this.ros.lastState?.elevator_target_floor);
  }

  /**
   * Motorun tek seferlik olayini yayinlar.
   * @param {object} rule Kural.
   * @param {number} seq Sira no.
   * @returns {void}
   */
  onCue(rule, seq) {
    if (!this.enabled) return;
    const finished = Boolean(rule.when.result || (rule.when.mode || []).includes('PICKUP'));
    const target = this.mission.targetId({ includeFinished: finished });
    const cue = this.build(rule.id, rule, `${rule.id}#${seq}`, target, this.elevatorFloorKey());
    if (cue) this.send('cue', cue);
  }

  /**
   * Gecerli sahneyi saklar ve yayinlar.
   * @param {object|null} rule Kural; sahne yoksa null.
   * @param {number} seq Sira no.
   * @returns {void}
   */
  onScene(rule, seq) {
    const cue = rule && this.build(rule.id, rule,
      `${rule.id}#${seq}@${this.catalog.version}`, this.mission.targetId(), this.elevatorFloorKey());
    clearTimeout(this.previewTimer);
    this.scene = cue || { key: null };
    if (this.enabled) this.send('scene', this.scene);
  }

  /**
   * Simdiki durumun ve gecilebilecek komsu durumlarin dosyalarini onbellek butcesine sigdirir.
   * @returns {Array<object>} Asset kayitlari; role ve priority (0 simdiki, 1 komsu) ekli.
   */
  prefetchList() {
    const { rules, transitions } = this.catalog.parsed;
    const { mode, task_state: task } = this.engine.context;
    const current = [mode, task].filter(Boolean);
    const next = current.flatMap((key) => transitions[key] || [])
      .filter((key) => !current.includes(key));
    const touches = (when, keys) => [when.mode, when.task_state, when.result]
      .some((list) => list && list.some((name) => keys.includes(name)));
    const rank = (when) => {
      if (when.mode || when.task_state || when.result) {
        if (touches(when, current)) return 0;
        return touches(when, next) ? 1 : null;
      }
      if (when.battery_below !== null) return 1;
      return [...current, ...next].includes('NAVIGATING') ? 1 : null;
    };
    const wanted = rules.map((rule) => ({ rule, priority: rank(rule.when) }))
      .filter((entry) => entry.priority !== null)
      .sort((a, b) => a.priority - b.priority || b.rule.priority - a.rule.priority);
    const target = this.mission.targetId();
    let budget = this.cfg.cache_limit_mb * MB -
      this.catalog.pinned.reduce((sum, a) => sum + a.size, 0);
    const seen = new Set(this.catalog.pinned.map((a) => a.sha256));
    const items = [];
    for (const { rule, priority } of wanted) {
      for (const role of ROLES) {
        if (role === 'visual' && rule.display.layout === 'none') continue;
        const asset = this.catalog.resolve(rule[role], role, target, this.elevatorFloorKey());
        if (!asset || asset.delivery !== 'cache' || seen.has(asset.sha256)) continue;
        if (asset.size > budget) continue;
        budget -= asset.size;
        seen.add(asset.sha256);
        items.push({ ...asset, role, priority });
      }
    }
    return items;
  }

  /**
   * Onceden indirme listesini, degistiyse yayinlar.
   * @param {boolean} force true ise ayni olsa da yayinlar.
   * @returns {void}
   */
  publishPrefetch(force) {
    if (!this.enabled) return;
    const items = this.prefetchList();
    const key = items.map((i) => `${i.sha256}:${i.priority}`).join();
    if (!force && key === this.prefetchKey) return;
    this.prefetchKey = key;
    this.send('prefetch', { items });
  }

  /**
   * Yeni baglanan tablete gidecek olaylar.
   * @returns {Array<[string,object]>} [olay adi, govde] listesi.
   */
  initialEvents() {
    const events = [];
    this.guard(() => {
      events.push(['media_config', this.config()]);
      if (!this.enabled) return;
      events.push(['prefetch', { items: this.prefetchList() }], ['scene', this.scene]);
    });
    return events;
  }

  /**
   * Bir kurali arac surmeden denemek icin yollar. Muzikli kural sahne olarak gider (tablet muzigi
   * yalniz sahnede calar) ve sure dolunca gercek sahne geri gelir; digerleri cue olur.
   * @param {string} ruleId Kural kimligi.
   * @param {string} [waypointId] Sablon icin hedef.
   * @param {string} [floorKey] "{floor}" sablonu icin kat anahtari (ornek m1, 3); yoksa suren gorevin kati.
   * @returns {object} Yollanan cue.
   * @throws {MissionError} Medya kapali, kural yok ya da icerik bulunamadi.
   */
  preview(ruleId, waypointId, floorKey) {
    if (!this.enabled) throw new MissionError(409, 'media_disabled', 'medya kapali');
    const rule = this.catalog.parsed.rules.find((r) => r.id === ruleId);
    if (!rule) throw new MissionError(404, 'rule_not_found', `kural yok: ${ruleId}`);
    const display = rule.kind === 'scene'
      ? { duration_s: PREVIEW_DURATION_S, loop: true, ...rule.display } : rule.display;
    const target = waypointId || this.mission.targetId({ includeFinished: true });
    const cue = this.build(rule.id, { ...rule, display }, `preview:${rule.id}#${Date.now()}`, target,
      floorKey || this.elevatorFloorKey());
    if (!cue) throw new MissionError(422, 'no_content', 'kuralin dosyalari bulunamadi');
    clearTimeout(this.previewTimer);
    if (!cue.music) {
      this.send('cue', cue);
      return cue;
    }
    this.send('scene', cue);
    this.previewTimer = setTimeout(() => this.guard(() => {
      if (this.enabled) this.send('scene', this.scene);
    }), cue.display.duration_s * 1000);
    this.previewTimer.unref();
    return cue;
  }

  /**
   * Sunulabilecek dosyayi bulur.
   * @param {string} sha256 Ozet.
   * @returns {object|undefined} Dosya; medya kapaliysa undefined.
   */
  file(sha256) {
    return this.enabled ? this.catalog.fileBySha(sha256) : undefined;
  }

  /**
   * Zamanlayicilari durdurur.
   * @returns {void}
   */
  stop() {
    clearInterval(this.timer);
    clearTimeout(this.previewTimer);
    this.engine.clearTimers();
  }
}

module.exports = { MediaService };
