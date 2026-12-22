// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F1 robot profili: Nav2 param dosyasi yukleme, elle duzeltme, turetilen degerler.
 * Ust cubuktaki "Robot profili" diyalogunda gosterilir.
 * Dosya yoksa alanlar bos kalir; hicbir deger uydurulmaz.
 */

import * as api from '../api.mjs';
import { deriveProfile, emptyRawProfile } from '../filters/profile.mjs';
import { h } from './dom.mjs';

const NUMBER_FIELDS = [
  ['robot_radius', 'robot_radius [m]', 'Footprint yoksa dairesel robot yarıçapı'],
  ['inflation_radius', 'inflation_radius [m]', 'Costmap önizlemesi için şişirme yarıçapı'],
  ['cost_scaling_factor', 'cost_scaling_factor', 'Costmap önizlemesi için maliyet düşüş hızı'],
  ['unknown_cost_value', 'unknown_cost_value', 'Bilinmeyen hücrenin maliyeti; boşsa 255 varsayılır'],
  ['lethal_cost_threshold', 'lethal_cost_threshold', 'Bilgi amaçlı'],
];
const BOOLEAN_FIELDS = [
  ['track_unknown_space', 'track_unknown_space', 'Costmap bilinmeyen alanı izler mi'],
  ['allow_unknown', 'allow_unknown (planner)', 'Planner bilinmeyen alandan plan yapabilir mi'],
];
const DERIVED_HINTS = {
  inscribed: 'Merkezden en yakın kenara uzaklık',
  circumscribed: 'Merkezden en uzak köşeye uzaklık (pivot dönüş yarıçapı)',
  'en az genişlik': 'Robotun geçebileceği en dar açıklık (2 × inscribed)',
  'robot boyu': 'Footprint’in x yönündeki uzunluğu',
  'bilinmeyen = engel': 'Evet: track_unknown_space true ve allow_unknown false',
};

/** Sayi kutusu degerini sayiya veya null'a cevirir. */
function parseNumber(text) {
  const value = Number(text);
  return text.trim() === '' || !Number.isFinite(value) ? null : value;
}

/** Profil paneli. */
export class ProfileCard {
  /** Karti kurar; onChange(profile) her degisimde turetilmis profille cagrilir. */
  constructor({ onChange, onActivate }) {
    this.onChange = onChange;
    this.onActivate = onActivate;
    this.raw = emptyRawProfile();
    this.profile = deriveProfile(this.raw);
    this.source = 'none';
    this.inputs = {};
    this.element = this.build();
    this.footprintCursor = false;
  }

  /** Kartin DOM'unu kurar. */
  build() {
    this.status = h('p', { className: 'muted', text: 'Profil yükleniyor…' });
    this.footprintInput = h('textarea', {
      className: 'an-input', rows: 2, spellcheck: 'false',
      placeholder: '[[0.35, 0.35], [0.35, -0.35], [-0.35, -0.35], [-0.35, 0.35]]',
      onInput: () => this.readForm(),
    });
    const rows = [h('label', { className: 'stack', title: 'Robot gövdesinin base_link’e göre köşeleri [m]' },
      h('span', { text: 'footprint [m]' }), this.footprintInput)];
    for (const [key, label, title] of NUMBER_FIELDS) {
      this.inputs[key] = h('input', { className: 'an-input', type: 'number', step: 'any', title,
        onInput: () => this.readForm() });
      rows.push(h('label', { className: 'an-row', title }, h('span', { text: label }), this.inputs[key]));
    }
    for (const [key, label, title] of BOOLEAN_FIELDS) {
      this.inputs[key] = h('select', { className: 'an-input', onChange: () => this.readForm() },
        h('option', { value: '', text: '— bilinmiyor —' }), h('option', { value: 'true', text: 'true' }),
        h('option', { value: 'false', text: 'false' }));
      rows.push(h('label', { className: 'an-row', title }, h('span', { text: label }), this.inputs[key]));
    }
    this.fileInput = h('input', { type: 'file', accept: '.yaml,.yml', hidden: true,
      onChange: () => this.loadFile() });
    this.derived = h('dl', { className: 'info' });
    this.warning = h('p', { className: 'an-warning', hidden: true });
    return h('div', { className: 'an-profile' },
      this.status, this.warning,
      h('div', { className: 'row an-buttons' },
        h('button', { className: 'mini-btn', type: 'button', text: 'Nav2 dosyası yükle…',
          title: 'nav2_params.yaml dosyasından footprint ve costmap ayarlarını oku', onClick: () => this.fileInput.click() }),
        h('button', { className: 'mini-btn', type: 'button', text: 'Profili kaydet',
          title: 'Formdaki değerleri maps/robot_profile.yaml dosyasına yaz', onClick: () => this.save() }), this.fileInput),
      ...rows, this.derived);
  }

  /** Sunucudan etkin profili alir. */
  async load() {
    try {
      const data = await api.getProfile();
      this.setRaw(data.raw, data.source === 'manual' ? 'elle kaydedilmiş'
        : data.source === 'nav2_params' ? 'Nav2 dosyası' : 'yok', data.nav2_params_file);
    } catch (error) {
      this.status.textContent = error.message;
    }
  }

  /** Ham profili forma yazar ve turetilmis degerleri yeniler. */
  setRaw(raw, sourceText, detail = '') {
    this.raw = { ...emptyRawProfile(), ...raw };
    this.footprintInput.value = this.raw.footprint ? JSON.stringify(this.raw.footprint) : '';
    for (const [key] of NUMBER_FIELDS) {
      this.inputs[key].value = this.raw[key] ?? '';
    }
    for (const [key] of BOOLEAN_FIELDS) {
      this.inputs[key].value = this.raw[key] === null ? '' : String(this.raw[key]);
    }
    this.status.textContent = `Kaynak: ${sourceText}`;
    this.status.title = `${detail ? `${detail}\n` : ''}Varsayılan değer uydurulmaz; boş alan ilgili özelliği kapatır.`;
    this.refresh();
  }

  /** Formdaki degerleri ham profile okur. */
  readForm() {
    const raw = emptyRawProfile();
    let footprintError = false;
    const text = this.footprintInput.value.trim();
    if (text) {
      try {
        raw.footprint = JSON.parse(text);
      } catch (error) {
        footprintError = true;
      }
    }
    this.footprintInput.classList.toggle('invalid', footprintError);
    for (const [key] of NUMBER_FIELDS) {
      raw[key] = parseNumber(this.inputs[key].value);
    }
    for (const [key] of BOOLEAN_FIELDS) {
      const value = this.inputs[key].value;
      raw[key] = value === '' ? null : value === 'true';
    }
    this.raw = raw;
    this.refresh();
  }

  /** Turetilen degerleri yeniden hesaplar, gosterir ve degisikligi bildirir. */
  refresh() {
    this.profile = deriveProfile(this.raw);
    const p = this.profile;
    const meters = (value) => (value === null ? '—' : `${value.toFixed(3)} m`);
    const rows = [
      ['inscribed', meters(p.inscribed_radius_m)],
      ['circumscribed', meters(p.circumscribed_radius_m)],
      ['en az genişlik', meters(p.robot_min_width_m)],
      ['robot boyu', meters(p.robot_length_m)],
      ['bilinmeyen = engel', p.unknown_is_obstacle === null ? '—' : p.unknown_is_obstacle ? 'evet' : 'hayır'],
    ];
    this.derived.replaceChildren(...rows.flatMap(([term, value]) => [h('dt', { text: term, title: DERIVED_HINTS[term] }), h('dd', { text: value })]));
    this.warning.hidden = p.can_reach;
    this.warning.textContent = p.can_reach ? '' : `Analiz kapalı, eksik: ${p.missing.join('; ')}`;
    this.onChange(p);
  }

  /** Secilen Nav2 param dosyasini sunucuda cozdurup forma yazar. */
  async loadFile() {
    const [file] = this.fileInput.files;
    this.fileInput.value = '';
    if (!file) {
      return;
    }
    try {
      const data = await api.parseProfile(await file.text());
      this.setRaw(data.raw, `${file.name} (kaydedilmedi)`);
    } catch (error) {
      this.status.textContent = error.message;
    }
  }

  /** Formdaki profili sunucuya kaydeder. */
  async save() {
    try {
      await api.saveProfile(this.raw);
      this.status.textContent = 'Profil kaydedildi.';
      this.status.title = 'maps/robot_profile.yaml';
    } catch (error) {
      this.status.textContent = error.message;
    }
  }
}
