// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** F6 / F7 rapor karti: uyari listesi, durum ve katman gorunurlugu secimleri. */

import { h } from './dom.mjs';

/** Katman anahtarlari: anahtar, etiket, varsayilan gorunurluk, ipucu. */
export const LAYER_TOGGLES = [
  ['unreachable', 'Ulaşılamayan bölge', true, 'Ana bölge dışında kalan, robotun hiç gidemeyeceği boş alanlar'],
  ['access_loss', 'Erişim kaybı', true, 'Düzenlemeden önce gidilebilen, şimdi gidilemeyen alanlar'],
  ['dead_end', 'Çıkmaz sokak', true, 'Robotun girip dönemeyeceği kör koridorlar'],
  ['narrow', 'Dar geçit', true, 'Robotun güçlükle geçtiği koridorlar'],
  ['high_cost', 'Yüksek maliyet', false, 'Costmap maliyeti yüksek koridorlar (planner kaçınabilir)'],
  ['noturn', 'Dönemez bölge', false, 'Kare tabanın pivot dönüşte çarpacağı bölgeler (bilgi)'],
  ['diff', 'Fark', false, 'Orijinale göre: eklenen dolu yeşil, silinen dolu kırmızı, boş→unknown gri, unknown→boş mavi'],
  ['cost', 'Costmap önizleme', false, 'Nav2 inflation costmap önizlemesi (yaklaşık)'],
];

const LEVEL_TEXT = { red: 'KIRMIZI', yellow: 'SARI', ok: 'TEMİZ', none: '—' };

/** Rapor karti. */
export class ReportCard {
  /** onRun analiz istegi, onFlags katman secimi degisince cagrilir. */
  constructor({ onRun, onFlags, onAutoChange }) {
    this.onFlags = onFlags;
    this.flags = Object.fromEntries(LAYER_TOGGLES.map(([key, , on]) => [key, on]));
    this.pill = h('span', { className: 'an-pill none', text: LEVEL_TEXT.none, title: 'Kırmızı: kayıt için onay gerekir' });
    this.state = h('span', { className: 'muted' });
    this.list = h('ul', { className: 'an-report' });
    this.auto = h('input', { type: 'checkbox', checked: true, onChange: () => onAutoChange(this.auto.checked) });
    const toggles = LAYER_TOGGLES.map(([key, label, , hint]) => h('label', { className: 'an-inline', title: hint },
      h('input', { type: 'checkbox', checked: this.flags[key], onChange: (event) => {
        this.flags[key] = event.target.checked;
        this.onFlags({ ...this.flags });
      } }), ` ${label}`));
    this.element = h('details', { className: 'an-card', open: true },
      h('summary', {}, 'Rapor ', this.pill),
      h('div', { className: 'row an-buttons' },
        h('button', { className: 'mini-btn', type: 'button', text: 'Analiz et', title: 'Raporu şimdi yeniden hesapla', onClick: onRun }),
        h('label', { className: 'an-inline', title: 'Her düzenlemeden sonra raporu otomatik yenile' }, this.auto, ' otomatik')),
      this.state, this.list,
      h('details', { className: 'an-sub' }, h('summary', { text: 'Katmanlar' }),
        h('div', { className: 'an-toggles' }, ...toggles)));
  }

  /** Durum satirini yazar (calisiyor, eski, hata). */
  setState(text) {
    this.state.textContent = text;
  }

  /** Raporu gosterir; null ise bosaltir. */
  setReport(report, stale) {
    const level = report ? report.level : 'none';
    this.pill.className = `an-pill ${level}`;
    this.pill.textContent = LEVEL_TEXT[level];
    this.list.replaceChildren(...(report ? report.items.map((item) => h('li', { className: `lvl-${item.level}`, text: item.text })) : []));
    this.list.classList.toggle('stale', Boolean(stale));
  }
}
