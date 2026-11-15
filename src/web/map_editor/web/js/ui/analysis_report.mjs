// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** F6 / F7 rapor karti: uyari listesi, durum ve katman gorunurlugu secimleri. */

import { h } from './dom.mjs';

/** Katman anahtarlari ve etiketleri; ilk deger varsayilan gorunurluktur. */
export const LAYER_TOGGLES = [
  ['unreachable', 'Ulaşılamayan bölge', true],
  ['access_loss', 'Erişim kaybı', true],
  ['dead_end', 'Çıkmaz sokak', true],
  ['narrow', 'Dar geçit', true],
  ['high_cost', 'Yüksek maliyet', false],
  ['noturn', 'Dönemez bölge', false],
  ['diff', 'Fark (orijinal ↔ şimdi)', false],
  ['cost', 'Costmap önizleme', false],
];

const LEVEL_TEXT = { red: 'KIRMIZI', yellow: 'SARI', ok: 'TEMİZ', none: '—' };

/** Rapor karti. */
export class ReportCard {
  /** onRun analiz istegi, onFlags katman secimi degisince cagrilir. */
  constructor({ onRun, onFlags, onAutoChange }) {
    this.onFlags = onFlags;
    this.flags = Object.fromEntries(LAYER_TOGGLES.map(([key, , on]) => [key, on]));
    this.pill = h('span', { className: 'an-pill none', text: LEVEL_TEXT.none });
    this.state = h('span', { className: 'muted' });
    this.list = h('ul', { className: 'an-report' });
    this.auto = h('input', { type: 'checkbox', checked: true, onChange: () => onAutoChange(this.auto.checked) });
    this.element = h('details', { className: 'an-card', open: true },
      h('summary', {}, 'Erişilebilirlik ve güvenlik raporu ', this.pill),
      h('div', { className: 'row an-buttons' },
        h('button', { className: 'mini-btn', type: 'button', text: 'Analiz et', onClick: onRun }),
        h('label', { className: 'an-inline' }, this.auto, ' her düzenlemeden sonra')),
      this.state, this.list,
      h('div', { className: 'an-toggles' }, ...LAYER_TOGGLES.map(([key, label]) => h('label', { className: 'an-inline' },
        h('input', { type: 'checkbox', checked: this.flags[key], onChange: (event) => {
          this.flags[key] = event.target.checked;
          this.onFlags({ ...this.flags });
        } }), ` ${label}`))));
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
