// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * "Sec ve donustur" aracinin KENDI sag paneli: arac secilince panelde yalnizca bu bolum
 * gorunur. Bolumler yapilacak isin sirasiyla: Sec, Dondur, Tasi, Cevir/Hizala, Adimlar
 * (her adim ayri geri alinir), Secenekler, Pano, Tuval. Panel arac durumunu okur ve
 * komutlarini cagirir; hesap yapmaz.
 */

import { formatLength } from '../measure.mjs';
import { maskBounds, maskCount } from '../selection.mjs';
import { h } from './dom.mjs';

/** Secim alt araclari: anahtar, ad ve ipucu. */
const SUBS = [
  ['rect', 'Dikdörtgen', 'Sürükle: dikdörtgen seç (görünüm dönükse eğik olur)'],
  ['lasso', 'Kement', 'Tıkla: köşe koy, çift tık veya Enter: bitir'],
  ['wand', 'Değnek', 'Tıkla: aynı değerdeki bağlı bölgeyi seç (duvar, boş alan)'],
];

/** Ok tusu dizilimi: etiket, hucre yonu. */
const PAD = [['↖', -1, -1], ['↑', 0, -1], ['↗', 1, -1], ['←', -1, 0], null, ['→', 1, 0], ['↙', -1, 1], ['↓', 0, 1], ['↘', 1, 1]];

/** Ok adimi secenekleri [hucre]. */
const STEPS = [1, 5, 20];

/** Secim panelinin denetleyicisi. */
export class SelectionPanel {
  /** Bolumu kurar. */
  constructor(tool, section) {
    this.tool = tool;
    this.status = h('p', { className: 'selection-status' });
    this.note = h('p', { className: 'muted selection-note' });
    this.subButtons = SUBS.map(([key, label, title]) => h('button', {
      type: 'button', text: label, title, dataset: { sub: key },
      onClick: () => { tool.sub = key; tool.lasso = []; this.refresh(); },
    }));
    this.angle = this.numberInput('Toplam açı [°]', 0.1, 'Saat yönünün tersi pozitif. Yazıp Enter: o açıya getirir (tek adım).', (v) => tool.rotateTo(v));
    this.dx = this.numberInput('Toplam Δx [m]', 0.05, 'Sağa pozitif. Yazıp Enter: o konuma getirir (tek adım).', (v) => tool.moveTo(v, this.totalY()));
    this.dy = this.numberInput('Toplam Δy [m]', 0.05, 'Yukarı pozitif. Yazıp Enter: o konuma getirir (tek adım).', (v) => tool.moveTo(this.totalX(), v));
    this.rotateButtons = [[-90, '⟲ 90°'], [-15, '⟲ 15°'], [-1, '⟲ 1°'], [1, '⟳ 1°'], [15, '⟳ 15°'], [90, '⟳ 90°']].map(([degrees, label]) =>
      this.button(label, `${Math.abs(degrees)}° ${degrees < 0 ? 'saat yönünün tersine' : 'saat yönünde'} döndür (tek adım)`,
        () => tool.rotateBy(-degrees)));
    this.pad = h('div', { className: 'nudge-pad' }, ...PAD.map((entry) => (entry
      ? this.button(entry[0], 'Seçimi bir adım kaydır (tek adım). Shift+ok tuşu: 10 kat', () => tool.nudge(entry[1] * this.stepCells(), entry[2] * this.stepCells()))
      : h('span', {}))));
    this.stepSelect = h('select', { title: 'Ok düğmelerinin ve ok tuşlarının adımı', onChange: () => { tool.settings.step = Number(this.stepSelect.value); } },
      ...STEPS.map((cells) => h('option', { value: cells, text: `${cells} hücre` })));
    this.vacate = h('select', {
      title: 'Seçili bölge taşınınca/kesilince eski yerinde kalacak değer (ilk adımdan sonra değişmez)',
      onChange: () => { tool.settings.vacate = this.vacate.value; tool.refresh(); },
    }, h('option', { value: 'unknown', text: 'Eski yer: bilinmeyen' }),
    h('option', { value: 'free', text: 'Eski yer: boş' }),
    h('option', { value: 'keep', text: 'Eski yere dokunma (kopya)' }));
    this.walls = this.checkbox('Duvarları koru', 'Eğik döndürmede 1 hücrelik duvar kopmaz (en fazla 1 hücre kalınlaşır)', (v) => {
      tool.settings.preserveWalls = v;
      if (tool.session) tool.session.preserveWalls = v;
    });
    this.zones = this.checkbox('İçindeki bölgeleri de taşı', 'Tamamen seçimin içindeki bölge çokgenleri aynı dönüşümle taşınır (ilk adımdan önce işaretle)', (v) => { tool.settings.moveZones = v; });
    this.buttons = {
      pivotPick: this.button('Merkezi haritadan seç', 'Haritada bir noktaya tıkla: döndürme o noktanın etrafında olur (kısayol: Ctrl+tık)', () => tool.startPivotPick()),
      pivotReset: this.button('Merkeze al', 'Dönme merkezini seçimin ortasına geri koy', () => tool.resetPivot()),
      flipH: this.button('Yatay çevir', 'Seçimi sol-sağ aynala (haritanın eksenine göre)', () => tool.flip('h')),
      flipV: this.button('Dikey çevir', 'Seçimi üst-alt aynala (haritanın eksenine göre)', () => tool.flip('v')),
      align: this.button('2 nokta ile hizala', 'Seçimde 2 nokta, sonra olması gereken 2 nokta (kaymış duvarı doğru hatta oturtur)', () => tool.startAlign()),
      undo: this.button('Son adımı geri al', 'Ctrl+Z', () => tool.editor.undo()),
      redo: this.button('Yinele', 'Ctrl+Shift+Z', () => tool.editor.redo()),
      copy: this.button('Kopyala', 'Ctrl+C', () => tool.copy()),
      cut: this.button('Kes', 'Ctrl+X', () => tool.cut()),
      paste: this.button('Yapıştır', 'Ctrl+V (imleçte); Ctrl+Shift+V aynı yere', () => tool.pasteClipboard(false)),
      delete: this.button('Sil', 'Delete', () => tool.paintSelection(tool.settings.vacate === 'free' ? 254 : 205, 'delete')),
      toRef: this.button('Öbür kata kopyala', 'Seçimi (veya panoyu) referans haritaya aynı dünya konumunda kopyalar', () => tool.copyToReference()),
      clear: this.button('Seçimi bırak', 'Esc', () => tool.clearSelection()),
    };
    this.stepList = h('ol', { className: 'step-list' });
    this.margin = h('input', { type: 'number', step: 0.1, min: 0, value: '0.5', title: 'Kırpma/genişletme kenar payı [m]' });
    const heading = (text, title = '') => h('h3', { className: 'sel-h', text, title });
    const canvasBox = h('details', {},
      h('summary', { text: 'Tuval (kırp / genişlet)', title: 'Haritanın boyutunu değiştirir; hücrelerin dünya koordinatı aynı kalır, origin yeniden hesaplanır' }),
      h('label', { className: 'selection-field' }, h('span', { text: 'Kenar payı [m]' }), this.margin),
      h('div', { className: 'row' },
        this.button('Seçime kırp', 'Haritayı seçimin sınır kutusuna (+pay) kırp', () => tool.cropToSelection(this.marginValue())),
        this.button('İç alana kırp', 'F4 iç alanını (T ile koyduğun tohumlar, yoksa en büyük boş bölge) +pay ile kapsayacak şekilde kırp', () => tool.editor.cropToInner(this.marginValue())),
        this.button('Bilinen alana kırp', 'Bilinmeyen olmayan tüm hücreleri (+pay) kapsayacak şekilde kırp', () => tool.editor.cropToKnown(this.marginValue())),
        this.button('Genişlet', 'Her kenardan pay kadar bilinmeyen alan ekle', () => tool.editor.expandCanvas(this.marginValue()))));
    section.append(
      h('h2', { text: 'Seç ve dönüştür', title: 'J' }),
      h('p', { className: 'muted sel-intro', text: 'Önce alanı seç; sonra sürükleyerek taşı, mavi yuvarlak tutamaçla döndür ya da aşağıdaki düğmeleri kullan. Yaptığın her adım ayrı geri alınır.' }),
      heading('1 · Seç', 'Dikdörtgen/kement/değnek. Shift: ekle, Alt: çıkar'),
      h('div', { className: 'segmented' }, ...this.subButtons),
      this.status,
      heading('2 · Döndür', 'Seçimin üstündeki mavi yuvarlak tutamacı da sürükleyebilirsin (Shift: 5° adım)'),
      h('div', { className: 'row' }, ...this.rotateButtons),
      h('div', { className: 'selection-grid two' }, this.angle.row),
      h('div', { className: 'row' }, this.buttons.pivotPick, this.buttons.pivotReset),
      heading('3 · Taşı', 'Seçimi sürükleyerek de taşıyabilirsin'),
      h('div', { className: 'move-block' }, this.pad, h('label', { className: 'selection-field' }, h('span', { text: 'Adım' }), this.stepSelect)),
      h('div', { className: 'selection-grid two' }, this.dx.row, this.dy.row),
      heading('4 · Çevir / hizala'),
      h('div', { className: 'row' }, this.buttons.flipH, this.buttons.flipV, this.buttons.align),
      heading('Adımlar', 'Her satır ayrı bir geri alma adımıdır'),
      this.stepList,
      h('div', { className: 'row' }, this.buttons.undo, this.buttons.redo),
      heading('Seçenekler'),
      this.vacate, this.walls.row, this.zones.row,
      heading('Pano'),
      h('div', { className: 'row' }, this.buttons.copy, this.buttons.cut, this.buttons.paste, this.buttons.delete),
      h('div', { className: 'row' }, this.buttons.toRef, this.buttons.clear),
      canvasBox,
      this.note);
  }

  /** Toplam x oteleme [m] (alan degeri). */
  totalX() {
    return Number(this.dx.input.value) || 0;
  }

  /** Toplam y oteleme [m] (alan degeri). */
  totalY() {
    return Number(this.dy.input.value) || 0;
  }

  /** Ok adimi [hucre]. */
  stepCells() {
    return this.tool.settings.step;
  }

  /** Kenar payi degeri [m]. */
  marginValue() {
    const value = Number(this.margin.value);
    return Number.isFinite(value) ? value : 0;
  }

  /** Etiketli sayi girisi olusturur; Enter veya odak kaybinda onInput cagrilir. */
  numberInput(label, step, title, onInput) {
    const input = h('input', { type: 'number', step, title, value: '0' });
    input.addEventListener('change', () => {
      const value = Number(input.value);
      if (Number.isFinite(value)) onInput(value);
    });
    return { input, row: h('label', { className: 'selection-field', title }, h('span', { text: label }), input) };
  }

  /** Etiketli onay kutusu olusturur. */
  checkbox(label, title, onChange) {
    const input = h('input', { type: 'checkbox', title });
    input.addEventListener('change', () => onChange(input.checked));
    return { input, row: h('label', { className: 'check-row', title }, input, h('span', { text: label })) };
  }

  /** Dugme olusturur. */
  button(label, title, onClick, extra = '') {
    return h('button', { type: 'button', className: `mini-btn ${extra}`.trim(), text: label, title, onClick });
  }

  /** Kullaniciya kisa not yazar. */
  notify(text) {
    this.note.textContent = text;
  }

  /** Paneli arac durumuna gore yeniler. */
  refresh() {
    const { tool } = this;
    const { grid, view, clipboard, history } = tool.editor;
    for (const button of this.subButtons) {
      button.classList.toggle('active', button.dataset.sub === tool.sub);
    }
    this.vacate.value = tool.settings.vacate;
    this.walls.input.checked = tool.settings.preserveWalls;
    this.zones.input.checked = tool.settings.moveZones;
    this.stepSelect.value = String(tool.settings.step);
    const has = tool.hasSelection() || Boolean(tool.mask);
    const rendered = Boolean(tool.session && tool.session.state.rendered);
    for (const element of [this.angle.input, this.dx.input, this.dy.input, this.stepSelect, ...this.rotateButtons]) {
      element.disabled = !has;
    }
    for (const button of this.pad.querySelectorAll('button')) {
      button.disabled = !has;
    }
    this.vacate.disabled = rendered;
    this.zones.input.disabled = rendered;
    if (!grid || !view.meta) {
      return;
    }
    const { resolution } = view.meta;
    const state = tool.currentState();
    this.angle.input.value = ((-state.theta * 180) / Math.PI).toFixed(2);
    this.dx.input.value = (state.dx * resolution).toFixed(3);
    this.dy.input.value = (-state.dy * resolution).toFixed(3);
    const mask = tool.activeMask();
    if (mask) {
      const bounds = maskBounds(mask, grid.width, grid.height);
      this.status.textContent = `Seçim: ${maskCount(mask)} hücre · ${formatLength((bounds.x1 - bounds.x0 + 1) * resolution)} × ${formatLength((bounds.y1 - bounds.y0 + 1) * resolution)}`;
    } else {
      this.status.textContent = 'Seçim yok. Haritada bir alan seç.';
    }
    this.stepList.replaceChildren(...tool.log.map((label) => h('li', { text: label })),
      ...(tool.redoLog.length ? [h('li', { className: 'redo', text: `(${tool.redoLog.length} adım geri alındı, Yinele ile döner)` })] : []));
    if (tool.log.length === 0 && tool.redoLog.length === 0) {
      this.stepList.replaceChildren(h('li', { className: 'muted', text: 'Henüz adım yok.' }));
    }
    for (const key of ['pivotPick', 'pivotReset', 'flipH', 'flipV', 'align', 'clear']) {
      this.buttons[key].disabled = !has;
    }
    this.buttons.copy.disabled = !has;
    this.buttons.cut.disabled = !tool.mask && !rendered;
    this.buttons.delete.disabled = !has;
    this.buttons.paste.disabled = !clipboard;
    this.buttons.toRef.disabled = !tool.editor.compare.refId || !(has || clipboard);
    this.buttons.undo.disabled = !history.canUndo();
    this.buttons.redo.disabled = !history.canRedo();
  }
}
