'use strict';

const crypto = require('node:crypto');
const fs = require('node:fs');
const path = require('node:path');
const YAML = require('yaml');
const { parseRules, ROLES } = require('./rules');
const probe = require('./probe');

const KB = 1024;
const MB = 1024 * KB;
const MAX_FILE_BYTES = 50 * MB;
/** SoundPool cozulmus sesi 1 MB ile sinirlar; bundan buyuk sikistirilmis efekt buyuk olasilikla kesilir. */
const MAX_EFFECT_BYTES = 200 * KB;
/** Tabletin depolamasi kucuk: dongulu muzik kisa ve sikistirilmis olmali. */
const MAX_MUSIC_BYTES = 2 * MB;
const MAX_LONG_SIDE = 1280;
const MAX_SHORT_SIDE = 720;

const TYPES = {
  '.ogg': { type: 'audio', mime: 'audio/ogg' },
  '.mp3': { type: 'audio', mime: 'audio/mpeg' },
  '.wav': { type: 'audio', mime: 'audio/wav' },
  '.mp4': { type: 'video', mime: 'video/mp4' },
  '.jpg': { type: 'image', mime: 'image/jpeg' },
  '.jpeg': { type: 'image', mime: 'image/jpeg' },
  '.png': { type: 'image', mime: 'image/png' },
};

const EMPTY_RULES = parseRules(null, () => undefined);

/**
 * Klasoru ozyinelemeli listeler; gizli dosyalar ve sembolik baglar atlanir.
 * @param {string} root Kok klasor.
 * @param {string} [sub] Goreli alt klasor.
 * @returns {string[]} Goreli dosya yollari ("/" ayracli, sirali).
 */
function walk(root, sub = '') {
  let entries;
  try {
    entries = fs.readdirSync(path.join(root, sub), { withFileTypes: true });
  } catch (err) {
    return [];
  }
  return entries.filter((e) => !e.name.startsWith('.')).flatMap((e) => {
    const rel = sub ? `${sub}/${e.name}` : e.name;
    if (e.isDirectory()) return walk(root, rel);
    return e.isFile() ? [rel] : [];
  }).sort();
}

/**
 * Dosyanin degisip degismedigini anlamaya yarayan damga.
 * @param {string} file Dosya yolu.
 * @returns {string|null} "mtime:boyut"; dosya yoksa null.
 */
function stampOf(file) {
  try {
    const stat = fs.statSync(file);
    return `${stat.mtimeMs}:${stat.size}`;
  } catch (err) {
    return null;
  }
}

/**
 * media klasorunu (rules.yaml + files/) okur; dosyalarin ozetini ve kurallari tutar.
 * Asset kimligi, files/ altindaki goreli yolun uzantisiz halidir (ornek "varis/oda_205").
 */
class MediaCatalog {
  /**
   * @param {object} cfg media ayarlari.
   * @param {{warn:function}} [log] Gunluk hedefi.
   */
  constructor(cfg, log = console) {
    this.cfg = cfg;
    this.log = log;
    this.signature = null;
    this.hashes = new Map();
    this.assets = new Map();
    this.bySha = new Map();
    this.parsed = EMPTY_RULES;
    this.pinned = [];
    this.version = '';
  }

  /**
   * Uyari yazar.
   * @param {string} message Metin.
   * @returns {void}
   */
  warn(message) {
    this.log.warn(`media: ${message}`);
  }

  /**
   * Diskte degisiklik varsa yeniden okur.
   * @returns {boolean} Icerik yeniden yuklendiyse true.
   */
  refresh() {
    const filesDir = path.join(this.cfg.dir, 'files');
    const rulesFile = path.join(this.cfg.dir, 'rules.yaml');
    const listing = walk(filesDir).map((rel) => [rel, stampOf(path.join(filesDir, rel))]);
    const signature = JSON.stringify([stampOf(rulesFile), listing]);
    if (signature === this.signature) return false;
    if (this.signature === null && !fs.existsSync(this.cfg.dir)) {
      this.warn(`klasor yok: ${this.cfg.dir} (icerik gosterilmez)`);
    }
    this.signature = signature;
    this.loadRules(rulesFile);
    this.loadAssets(filesDir, listing);
    this.checkReferences();
    if (![...this.assets.keys()].some((id) => id.startsWith(`ses/${this.cfg.voice}/`)) &&
        JSON.stringify(this.parsed).includes('{voice}')) {
      this.warn(`secili ses icin dosya yok: files/ses/${this.cfg.voice}/`);
    }
    this.version = crypto.createHash('sha256')
      .update(JSON.stringify([this.parsed, [...this.bySha.keys()]])).digest('hex').slice(0, 12);
    return true;
  }

  /**
   * rules.yaml'i okur; hataliysa son gecerli kurallar korunur.
   * @param {string} file YAML yolu.
   * @returns {void}
   */
  loadRules(file) {
    if (!fs.existsSync(file)) {
      this.parsed = EMPTY_RULES;
      return;
    }
    try {
      this.parsed = parseRules(YAML.parse(fs.readFileSync(file, 'utf8')), (m) => this.warn(m));
    } catch (err) {
      this.warn(`rules.yaml okunamadi, onceki kurallar korunuyor: ${err.message}`);
    }
  }

  /**
   * files/ altindaki desteklenen dosyalari ozetleriyle kaydeder.
   * @param {string} filesDir Kok klasor.
   * @param {Array<[string,string]>} listing [goreli yol, damga] listesi.
   * @returns {void}
   */
  loadAssets(filesDir, listing) {
    const assets = new Map();
    const bySha = new Map();
    const hashes = new Map();
    for (const [rel, stamp] of listing) {
      const kind = TYPES[path.extname(rel).toLowerCase()];
      if (!kind) {
        this.warn(`desteklenmeyen dosya turu: ${rel}`);
        continue;
      }
      const id = rel.slice(0, -path.extname(rel).length);
      if (assets.has(id)) {
        this.warn(`ayni kimlikte iki dosya, ikincisi atlandi: ${rel}`);
        continue;
      }
      const file = path.join(filesDir, rel);
      try {
        let known = this.hashes.get(rel);
        if (!known || known.stamp !== stamp) known = { stamp, ...this.inspect(file, rel, kind) };
        if (!known.sha256) continue;
        hashes.set(rel, known);
        const asset = this.describe(id, kind, known);
        if (!asset) continue;
        assets.set(id, asset);
        bySha.set(asset.sha256, { path: file, size: asset.size, mime: kind.mime });
      } catch (err) {
        this.warn(`dosya okunamadi: ${rel}: ${err.message}`);
      }
    }
    Object.assign(this, { assets, bySha, hashes });
  }

  /**
   * Dosyayi bir kez okuyup ozet, boyut ve cozunurluk bilgisini cikarir.
   * @param {string} file Dosya yolu.
   * @param {string} rel Goreli yol (uyari metni icin).
   * @param {{type:string,mime:string}} kind Tur bilgisi.
   * @returns {{sha256?:string,size?:number,faststart?:boolean}} Bilgi; cok buyukse bos.
   */
  inspect(file, rel, kind) {
    const { size } = fs.statSync(file);
    if (size === 0 || size > MAX_FILE_BYTES) {
      this.warn(`bos ya da ${MAX_FILE_BYTES / MB} MB'tan buyuk, atlandi: ${rel}`);
      return {};
    }
    const data = fs.readFileSync(file);
    let info = null;
    if (kind.type === 'video') info = probe.mp4Info(data);
    else if (kind.mime === 'image/png') info = probe.pngSize(data);
    else if (kind.type === 'image') info = probe.jpegSize(data);
    if (info && (Math.max(info.width, info.height) > MAX_LONG_SIDE ||
        Math.min(info.width, info.height) > MAX_SHORT_SIDE)) {
      this.warn(`cozunurluk yuksek (${info.width}x${info.height}), en cok 720p onerilir: ${rel}`);
    }
    return {
      sha256: crypto.createHash('sha256').update(data).digest('hex'),
      size: data.length,
      faststart: info ? info.faststart : undefined,
    };
  }

  /**
   * Tablete gidecek asset kaydini uretir ve teslim yontemini (cache/stream) secer.
   * @param {string} id Kimlik.
   * @param {{type:string}} kind Tur.
   * @param {{sha256:string,size:number,faststart?:boolean}} known Dosya bilgisi.
   * @returns {object|null} Kayit; tablete sigmiyorsa null.
   */
  describe(id, kind, known) {
    const override = (this.parsed.assets[id] || {}).delivery;
    const tooBig = known.size > this.cfg.stream_over_mb * MB ||
      known.size > this.cfg.cache_limit_mb * MB;
    let delivery = 'cache';
    // Akis yalniz video icin anlamlidir; ses ve gorsel her zaman onbellekten oynar.
    if (kind.type === 'video') delivery = override || (tooBig ? 'stream' : 'cache');
    if (delivery !== 'stream' && known.size > this.cfg.cache_limit_mb * MB) {
      this.warn(`onbellek sinirindan buyuk, atlandi: ${id}`);
      return null;
    }
    if (delivery === 'stream' && known.faststart === false) {
      this.warn(`akisla oynayacak MP4 "faststart" degil, acilisi gecikir: ${id}`);
    }
    return {
      id, type: kind.type, sha256: known.sha256, size: known.size,
      delivery: delivery === 'stream' ? 'stream' : 'cache', url: `/media/files/${known.sha256}`,
    };
  }

  /**
   * Kurallarin gosterdigi eksik ya da yanlis turde dosyalari ve pinned boyutunu denetler.
   * @returns {void}
   */
  checkReferences() {
    const { rules, local, pinned } = this.parsed;
    for (const [owner, content] of [...rules.map((r) => [r.id, r]), ...Object.entries(local)]) {
      for (const role of ROLES) {
        const refs = (content[role] || []).map((ref) => ref.replace('{voice}', this.cfg.voice))
          .filter((ref) => !ref.includes('{'));
        for (const ref of refs) {
          const asset = this.assets.get(ref);
          if (!asset) this.warn(`${owner}: dosya yok: ${ref}`);
          else if (!this.fits(asset, role)) this.warn(`${owner}: "${ref}" ${role} icin uygun tur degil`);
          else if (role === 'sound' && asset.size > MAX_EFFECT_BYTES) {
            this.warn(`${owner}: efekt buyuk (${Math.round(asset.size / KB)} KB), uzunsa speech kullanin: ${ref}`);
          } else if (role === 'music' && asset.size > MAX_MUSIC_BYTES) {
            this.warn(`${owner}: muzik buyuk (${Math.round(asset.size / KB)} KB), kisaltin ya da sikistirin: ${ref}`);
          }
        }
      }
    }
    const found = new Map();
    const pin = (ref, role) => {
      const asset = this.assets.get(ref.replace('{voice}', this.cfg.voice));
      if (asset && asset.delivery === 'cache' && (!role || this.fits(asset, role))) {
        found.set(asset.sha256, { ...asset, role: role || (asset.type === 'audio' ? 'speech' : 'visual') });
      }
    };
    for (const content of Object.values(local)) {
      ROLES.forEach((role) => (content[role] || []).forEach((ref) => pin(ref, role)));
    }
    pinned.forEach((ref) => pin(ref));
    this.pinned = [...found.values()];
    const total = this.pinned.reduce((sum, a) => sum + a.size, 0);
    if (total > this.cfg.pinned_limit_kb * KB) {
      this.warn(`sabit (pinned) dosyalar ${Math.round(total / KB)} KB; sinir ${this.cfg.pinned_limit_kb} KB`);
    }
  }

  /**
   * Dosya turu role uygun mu.
   * @param {{type:string}} asset Kayit.
   * @param {string} role sound, speech, music veya visual.
   * @returns {boolean} Uygunsa true.
   */
  fits(asset, role) {
    return role === 'visual' ? asset.type !== 'audio' : asset.type === 'audio';
  }

  /**
   * Aday listesinden ilk bulunan uygun dosyayi secer; "{voice}" secili sese,
   * "{waypoint_id}" hedefe, "{floor}" asansor hedef katinin dosya anahtarina donusur.
   * @param {string[]|null} refs Aday kimlikleri.
   * @param {string} role Rol.
   * @param {string|null} waypointId Hedef kimligi.
   * @param {string|null} [floorKey] Kat anahtari (bkz. floorFileKey); yoksa "{floor}" adaylari atlanir.
   * @returns {object|null} Asset kaydi.
   */
  resolve(refs, role, waypointId, floorKey = null) {
    for (const ref of refs || []) {
      if (ref.includes('{waypoint_id}') && !waypointId) continue;
      if (ref.includes('{floor}') && !floorKey) continue;
      const asset = this.assets.get(ref.replace('{voice}', this.cfg.voice)
        .replace('{waypoint_id}', waypointId).replace('{floor}', floorKey));
      if (asset && this.fits(asset, role)) return asset;
    }
    return null;
  }

  /**
   * Ozetten dosya yolunu bulur; yalniz katalogdaki dosyalar sunulur.
   * @param {string} sha256 Ozet.
   * @returns {{path:string,size:number,mime:string}|undefined} Dosya.
   */
  fileBySha(sha256) {
    return this.bySha.get(sha256);
  }
}

/**
 * Kat adini konusma dosyasi anahtarina cevirir (-1 -> m1, 100 -> 100); tools/make_voices.py ile ayni.
 * @param {*} floor ManagerState.elevator_target_floor.
 * @returns {string|null} Anahtar; kat bos ya da dosya adina uygun degilse null.
 */
function floorFileKey(floor) {
  const key = String(floor ?? '').trim().toLowerCase().replace(/^-/, 'm');
  return /^[a-z0-9_]{1,16}$/.test(key) ? key : null;
}

module.exports = { MediaCatalog, floorFileKey };
