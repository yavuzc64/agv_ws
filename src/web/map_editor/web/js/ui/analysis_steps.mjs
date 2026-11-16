// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F2-F5 adim kartlari: parametre formu (metre cinsinden), aday listesi, secim ve uygulama.
 * Kart hesap yapmaz; istekleri yoneticiye (AnalysisPanel) iletir ve sonucu gosterir.
 */

import { h } from './dom.mjs';

/** Her kategoride listelenen en cok aday satiri (uzun listelerde arayuz yavaslamasin). */
const MAX_ROWS_PER_CATEGORY = 200;

/** Tek bir filtre adiminin karti. */
export class StepCard {
  /** step: STEPS kaydi; handlers: {onFind, onApply, onFocus, onSelection}. */
  constructor(step, handlers) {
    this.step = step;
    this.handlers = handlers;
    this.params = { ...step.defaults };
    this.candidates = [];
    this.extras = {};
    this.selected = new Set();
    this.stale = false;
    this.status = h('p', { className: 'muted' });
    this.list = h('div', { className: 'an-candidates' });
    this.applyButton = h('button', { className: 'mini-btn primary', type: 'button', disabled: true,
      title: 'İşaretli adayları haritaya yaz; her aday ayrı bir adımda geri alınır', onClick: () => handlers.onApply(this) });
    this.element = this.build();
    this.updateApply();
  }

  /** Kartin DOM'unu kurar: dugmeler ve liste ustte, ayarlar katlanmis. */
  build() {
    const rows = this.step.params.map((spec) => {
      const input = spec.type === 'boolean'
        ? h('input', { type: 'checkbox', checked: Boolean(this.params[spec.key]),
          onChange: (event) => { this.params[spec.key] = event.target.checked; } })
        : h('input', { className: 'an-input', type: 'number', step: spec.step, min: spec.min,
          value: this.params[spec.key], onChange: (event) => {
            const value = Number(event.target.value);
            if (Number.isFinite(value)) this.params[spec.key] = value;
          } });
      return h('label', { className: 'an-row', title: spec.hint },
        h('span', { text: `${spec.label}${spec.unit ? ` [${spec.unit}]` : ''}` }), input);
    });
    return h('details', { className: 'an-card step-card', dataset: { step: this.step.id } },
      h('summary', { text: this.step.title, title: this.step.help }),
      h('div', { className: 'row an-buttons' },
        h('button', { className: 'mini-btn', type: 'button', text: 'Aday bul',
          title: 'Adayları hesapla (harita değişmez)', onClick: () => this.handlers.onFind(this) }),
        this.applyButton),
      this.status, this.list,
      h('details', { className: 'an-sub' }, h('summary', { text: 'Ayarlar' }), ...rows));
  }

  /** Durum satirini yazar. */
  setStatus(text) {
    this.status.textContent = text;
  }

  /** Yeni sonucu yerlestirir; varsayilan secimler uygulanir. */
  setResult({ candidates, extras }) {
    this.candidates = candidates;
    this.extras = extras ?? {};
    this.selected = new Set(candidates.filter((c) => c.defaultSelected).map((c) => c.id));
    this.stale = false;
    this.renderList();
    this.handlers.onSelection(this);
  }

  /** Harita degisti: adaylar gecersiz, listeyi bosaltir. */
  invalidate() {
    if (this.candidates.length === 0 && !this.stale) {
      return;
    }
    this.candidates = [];
    this.extras = {};
    this.selected = new Set();
    this.stale = true;
    this.list.replaceChildren();
    this.setStatus('Adaylar eski; yeniden bul.');
    this.updateApply();
  }

  /** Secili aday listesi. */
  selectedCandidates() {
    return this.candidates.filter((candidate) => this.selected.has(candidate.id));
  }

  /** Uygula dugmesinin yazisini ve durumunu yeniler. */
  updateApply() {
    const count = this.selectedCandidates().length;
    this.applyButton.disabled = count === 0;
    this.applyButton.textContent = `Seçilenleri uygula (${count})`;
  }

  /** Aday listesini kategorilere ayirarak cizer. */
  renderList() {
    const total = this.candidates.length;
    this.setStatus(total === 0 ? 'Aday yok.' : `${total} aday`);
    const groups = Object.entries(this.step.categories).map(([key, label]) => this.renderGroup(key, label));
    const bar = total === 0 ? null : h('div', { className: 'an-listbar' },
      h('button', { className: 'link-btn', type: 'button', text: 'Tümünü seç', title: 'Listedeki tüm adayları işaretle', onClick: () => this.setAll(() => true) }),
      ' · ',
      h('button', { className: 'link-btn', type: 'button', text: 'Hiçbiri', title: 'Tüm işaretleri kaldır', onClick: () => this.setAll(() => false) }),
      ' · ',
      h('button', { className: 'link-btn', type: 'button', text: 'Tersine çevir', title: 'İşaretli olanları bırak, olmayanları işaretle',
        onClick: () => this.setAll((candidate) => !this.selected.has(candidate.id)) }));
    this.list.replaceChildren(...[bar, ...groups].filter(Boolean));
    this.updateApply();
  }

  /** Tek kategorinin basligini ve satirlarini kurar. */
  renderGroup(key, label) {
    const items = this.candidates.filter((candidate) => candidate.category === key);
    if (items.length === 0) {
      return null;
    }
    const checkboxes = [];
    const rows = items.slice(0, MAX_ROWS_PER_CATEGORY).map((candidate, k) => {
      const box = h('input', { type: 'checkbox', checked: this.selected.has(candidate.id), onChange: (event) => {
        if (event.target.checked) this.selected.add(candidate.id); else this.selected.delete(candidate.id);
        this.updateApply();
        this.handlers.onSelection(this);
      } });
      checkboxes.push([candidate, box]);
      return h('li', { onClick: (event) => { if (event.target !== box) this.handlers.onFocus(candidate); } },
        box, h('span', { text: ` ${k + 1}. ${describeCandidate(candidate)}` }));
    });
    const bulk = Object.keys(this.step.categories).length > 1 ? h('span', { className: 'an-bulk' },
      h('button', { className: 'link-btn', type: 'button', text: 'hepsi', onClick: () => this.setGroup(items, checkboxes, true) }),
      ' · ',
      h('button', { className: 'link-btn', type: 'button', text: 'hiçbiri', onClick: () => this.setGroup(items, checkboxes, false) })) : null;
    const more = items.length > MAX_ROWS_PER_CATEGORY
      ? h('li', { className: 'muted', text: `… ve ${items.length - MAX_ROWS_PER_CATEGORY} aday daha (yalnız ilk ${MAX_ROWS_PER_CATEGORY} listelenir)` }) : null;
    return h('div', { className: 'an-group' }, h('h4', {}, `${label} (${items.length}) `, bulk), h('ul', {}, ...rows, more));
  }

  /** Tum adaylarin secimini kural fonksiyonuna gore yeniden belirler ve listeyi tazeler. */
  setAll(rule) {
    const next = new Set(this.candidates.filter(rule).map((candidate) => candidate.id));
    this.selected = next;
    this.renderList();
    this.handlers.onSelection(this);
  }

  /** Bir kategorideki tum adaylari secer veya birakir. */
  setGroup(items, checkboxes, value) {
    for (const candidate of items) {
      if (value) this.selected.add(candidate.id); else this.selected.delete(candidate.id);
    }
    for (const [, box] of checkboxes) box.checked = value;
    this.updateApply();
    this.handlers.onSelection(this);
  }
}

/** Adayin kisa aciklamasi: alan, konum ve one cikan ozellik. */
function describeCandidate(candidate) {
  const box = candidate.bbox;
  const area = candidate.area_m2 >= 0.1 ? `${candidate.area_m2.toFixed(2)} m²` : `${Math.round(candidate.area_m2 * 10000)} cm²`;
  const f = candidate.features;
  const extra = f.neighbors !== undefined ? `, komşu ${f.neighbors}`
    : f.gap_m !== undefined ? `, boşluk ${f.gap_m} m`
      : f.free_border_ratio !== undefined ? `, boş sınır %${Math.round(f.free_border_ratio * 100)}` : '';
  return `${area} @ (${box.x0}, ${box.y0})${extra}`;
}
