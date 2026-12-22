'use strict';

const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const YAML = require('yaml');

/** Goreli yollarin cozuldugu paket koku; symlink kurulumda kaynak klasordur. */
const PACKAGE_ROOT = path.join(__dirname, '..');

const DEFAULTS = Object.freeze({
  server: { bind_address: '0.0.0.0', port: 8095, status_push_hz: 2.0 },
  ros: {
    domain_id: 42,
    go_to_address_service: '/agv_manager/go_to_address',
    cancel_service: '/agv_manager/cancel',
    acknowledge_service: '/agv_manager/acknowledge',
    elevator_service: '/agv_manager/elevator',
    state_topic: '/agv_manager/state',
    addresses_topic: '/agv_manager/addresses',
    pose_topic: '/amcl_pose',
    battery_topic: '/battery_state',
    server_wait_s: 3.0,
  },
  mock: { addresses_file: '' },
  mission: { confirm_pickup: false },
  ui: { texts: {} },
  media: {
    enabled: true,
    dir: 'media',
    voice: 'kadin',
    cache_limit_mb: 30,
    pinned_limit_kb: 500,
    stream_over_mb: 3,
    max_download_kb_s: 300,
    reload_s: 2,
    auto_suspend: { enabled: true, command_ms: 1500, min_kb_s: 20, suspend_s: 120 },
  },
});

/**
 * Basindaki "~" isaretini ev klasorune cevirir.
 * @param {string} p Dosya yolu.
 * @returns {string} Genisletilmis yol.
 */
function expandHome(p) {
  if (typeof p !== 'string' || p === '') return p;
  if (p === '~') return os.homedir();
  return p.startsWith('~/') ? path.join(os.homedir(), p.slice(2)) : p;
}

/**
 * "~" ve goreli yollari mutlak yola cevirir.
 * @param {string} p Dosya yolu; bos ise bos kalir.
 * @returns {string} Mutlak yol.
 */
function resolvePath(p) {
  const expanded = expandHome(p);
  return expanded ? path.resolve(PACKAGE_ROOT, expanded) : expanded;
}

/**
 * Iki duz nesne agacini birlestirir; ikincisi oncelikli.
 * @param {object} base Varsayilanlar.
 * @param {object} over Ezen degerler.
 * @returns {object} Yeni birlesik nesne.
 */
function merge(base, over) {
  const out = { ...base };
  for (const [key, value] of Object.entries(over || {})) {
    const isTree = value && typeof value === 'object' && !Array.isArray(value);
    out[key] = isTree ? merge(base[key] || {}, value) : value;
  }
  return out;
}

/**
 * Ac/kapat metnini mantiksal degere cevirir.
 * @param {string} text true/false, 1/0, on/off.
 * @returns {boolean} Deger.
 * @throws {Error} Taninmayan metinde.
 */
function parseSwitch(text) {
  const value = String(text).trim().toLowerCase();
  if (['true', '1', 'on'].includes(value)) return true;
  if (['false', '0', 'off'].includes(value)) return false;
  throw new Error(`MOBILE_SERVER_MEDIA true/false olmali: ${text}`);
}

/**
 * Yalniz bos olmayan metin degerlerini tutar (tablet ekran metni degisiklikleri).
 * @param {object} raw Anahtar -> deger sozlugu.
 * @returns {object} Yalniz metin degerli girdiler.
 */
function stringEntries(raw) {
  return Object.fromEntries(Object.entries(raw || {})
    .filter(([, value]) => typeof value === 'string' && value !== ''));
}

/**
 * Ayar dosyasini okur, varsayilanlarla ve ortam degiskenleriyle birlestirir.
 * @param {string} [file] YAML yolu; verilmezse MOBILE_SERVER_CONFIG, yoksa config/mobile_server.yaml.
 * @param {object} [env] Ortam degiskenleri (test icin degistirilebilir).
 * @returns {object} Son ayar nesnesi; yollar genisletilmis.
 */
function loadConfig(file, env = process.env) {
  const target = file || env.MOBILE_SERVER_CONFIG ||
    path.join(PACKAGE_ROOT, 'config', 'mobile_server.yaml');
  const parsed = fs.existsSync(target) ? YAML.parse(fs.readFileSync(target, 'utf8')) : {};
  const cfg = merge(DEFAULTS, parsed || {});
  if (env.MOBILE_SERVER_PORT) cfg.server.port = Number(env.MOBILE_SERVER_PORT);
  if (env.MOBILE_SERVER_MEDIA) {
    cfg.media = { ...cfg.media, enabled: parseSwitch(env.MOBILE_SERVER_MEDIA) };
  }
  if (env.MOBILE_SERVER_VOICE) cfg.media = { ...cfg.media, voice: env.MOBILE_SERVER_VOICE };
  cfg.media = { ...cfg.media, dir: resolvePath(cfg.media.dir) };
  cfg.mock = { ...cfg.mock, addresses_file: resolvePath(cfg.mock.addresses_file) };
  cfg.ui = { texts: stringEntries(cfg.ui.texts) };
  return cfg;
}

module.exports = { loadConfig, expandHome, resolvePath, merge, DEFAULTS, PACKAGE_ROOT };
