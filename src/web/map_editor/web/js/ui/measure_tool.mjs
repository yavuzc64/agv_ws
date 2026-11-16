// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Olcum araci ve sabitlenmis olcumler. Arac tek bir "Olc" dugmesidir (her kipte acik);
 * alt araclar sahnenin ustunde kucuk bir seritte durur, panel degismez. Olcumler map
 * cercevesinde metredir (measure.mjs); haritaya ve revizyona yazilmaz, harita basina
 * tarayicida saklanir. Sabitlenenler tum kiplerde ve tum araclarla gorunur.
 */

import {
  circleFromThreePoints, describeMeasurement, MEASURE_KINDS, narrowestOpening, parseLengthInput,
  pointAtDistance,
} from '../measure.mjs';
import { lockAngle, snapPoint, SNAP_MODES } from '../snap.mjs';
import { Tool } from '../tools.mjs';
import { applyTransform } from '../transform2d.mjs';
import { h } from './dom.mjs';

/** Kayitli olcumlerin yerel depolama anahtari oneki (harita kimligi eklenir). */
const STORAGE_PREFIX = 'map_editor.measure.v1:';
/** Shift ile aci kilidinin adimi [rad]. */
const ANGLE_LOCK_STEP_RAD = (15 * Math.PI) / 180;
/** Aciklik olcumunde isinin en fazla gidecegi mesafe [m]. */
const CLEARANCE_MAX_M = 8;
/** Olcum cizim renkleri. */
const COLOR_LIVE = '#38bdf8';
const COLOR_PINNED = '#fbbf24';
const COLOR_PINNED_DIM = 'rgba(251, 191, 36, 0.55)';
/** Referans (ust uste) katin sabitlenmis olcumleri. */
const COLOR_REFERENCE = 'rgba(236, 72, 153, 0.75)';

/** Alt araclar: tur, ad, gereken nokta sayisi (0: Enter/cift tikla biter) ve ipucu. */
const SUB_TOOLS = [
  { kind: 'distance', label: 'Mesafe', need: 2, hint: '2 tık: mesafe, Δx/Δy ve açı. İlk noktadan sonra uzunluk yaz (örn. 1.25) + Enter: o uzaklığa ikinci nokta' },
  { kind: 'path', label: 'Çoklu', need: 0, hint: 'Tık tık ilerle, çift tık veya Enter ile bitir: toplam uzunluk' },
  { kind: 'circle', label: 'Yarıçap', need: 3, hint: 'Çember üzerinde 3 nokta: yarıçap, çap ve merkez' },
  { kind: 'angle', label: 'Açı', need: 3, hint: '3 tık: kol, tepe, kol' },
  { kind: 'area', label: 'Alan', need: 0, hint: 'Köşeleri tıkla, çift tık veya Enter ile bitir: alan ve çevre' },
  { kind: 'clearance', label: 'Açıklık', need: 1, hint: 'Boş alana tek tık: en dar açıklık; robot geçer mi?' },
];

/** Yakalama kiplerinin Turkce adlari. */
const SNAP_LABELS = { auto: 'Otomatik', center: 'Hücre merkezi', corner: 'Hücre köşesi', edge: 'Duvar kenarı', none: 'Serbest' };

/** map cercevesindeki metre noktasinin ekran konumu. */
function toScreen(view, point) {
  const cell = view.worldToCell(point[0], point[1]);
  return view.cellToScreen(cell.x, cell.y);
}

/** Kucuk olcum etiketi cizer (koyu zemin, acik yazi). */
function drawTag(ctx, x, y, text) {
  ctx.font = '12px system-ui, sans-serif';
  const width = ctx.measureText(text).width + 10;
  ctx.fillStyle = 'rgba(15, 20, 28, 0.88)';
  ctx.fillRect(x, y - 14, width, 20);
  ctx.fillStyle = '#e2e8f0';
  ctx.fillText(text, x + 5, y + 1);
}

/** Etiket satirlarini ust uste cizer. */
function drawTags(ctx, x, y, lines) {
  lines.forEach((line, k) => drawTag(ctx, x, y + k * 22, line));
}

/** Noktalari ekranda birlestiren cizgi/cokgen yolu cizer. */
function strokePath(ctx, screen, closed) {
  ctx.beginPath();
  screen.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
  if (closed) {
    ctx.closePath();
  }
  ctx.stroke();
}

/** Noktalari kucuk daire olarak isaretler. */
function dots(ctx, screen, radius = 3.5) {
  for (const p of screen) {
    ctx.beginPath();
    ctx.arc(p.x, p.y, radius, 0, 2 * Math.PI);
    ctx.fill();
  }
}

/**
 * Tek olcumu ekrana cizer; color cizgi rengi, profile aciklik yargisi icindir.
 */
export function drawMeasurement(ctx, view, measurement, { color, profile = null } = {}) {
  const { kind, points } = measurement;
  const screen = points.map((point) => toScreen(view, point));
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([]);
  if (kind === 'circle' && screen.length === 3) {
    const circle = circleFromThreePoints(points[0], points[1], points[2]);
    if (circle) {
      const center = toScreen(view, circle.center);
      const radiusPx = (circle.radius / view.meta.resolution) * view.scale;
      ctx.beginPath();
      ctx.arc(center.x, center.y, radiusPx, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(center.x - 6, center.y);
      ctx.lineTo(center.x + 6, center.y);
      ctx.moveTo(center.x, center.y - 6);
      ctx.lineTo(center.x, center.y + 6);
      ctx.stroke();
    }
  } else if (kind === 'angle' && screen.length === 3) {
    strokePath(ctx, [screen[0], screen[1], screen[2]], false);
    const a = Math.atan2(screen[0].y - screen[1].y, screen[0].x - screen[1].x);
    const b = Math.atan2(screen[2].y - screen[1].y, screen[2].x - screen[1].x);
    let sweep = b - a;
    while (sweep > Math.PI) sweep -= 2 * Math.PI;
    while (sweep < -Math.PI) sweep += 2 * Math.PI;
    ctx.beginPath();
    ctx.arc(screen[1].x, screen[1].y, 22, a, a + sweep, sweep < 0);
    ctx.stroke();
  } else if (kind === 'area') {
    if (screen.length >= 3) {
      ctx.globalAlpha = 0.12;
      ctx.beginPath();
      screen.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
      ctx.closePath();
      ctx.fill();
      ctx.globalAlpha = 1;
    }
    strokePath(ctx, screen, screen.length >= 3);
  } else if (kind === 'clearance') {
    ctx.setLineDash([6, 4]);
    strokePath(ctx, screen, false);
    ctx.setLineDash([]);
  } else {
    strokePath(ctx, screen, false);
  }
  dots(ctx, screen);
  if (screen.length < minPoints(kind)) {
    return;
  }
  const anchor = labelAnchor(kind, screen);
  drawTags(ctx, anchor.x + 10, anchor.y - 10, describeMeasurement(measurement, profile));
}

/** Etiket gostermek icin gereken en az nokta sayisi. */
function minPoints(kind) {
  return { distance: 2, path: 2, circle: 3, angle: 3, area: 3, clearance: 2 }[kind];
}

/** Etiketin baglanacagi ekran noktasi. */
function labelAnchor(kind, screen) {
  if (kind === 'angle') {
    return screen[1];
  }
  if (kind === 'circle' || kind === 'area') {
    const sum = screen.reduce((acc, p) => ({ x: acc.x + p.x, y: acc.y + p.y }), { x: 0, y: 0 });
    return { x: sum.x / screen.length, y: sum.y / screen.length };
  }
  const first = screen[0];
  const last = screen.at(-1);
  return { x: (first.x + last.x) / 2, y: (first.y + last.y) / 2 };
}

/** Sabitlenmis olcumlerin harita basina deposu ve gorunurlugu. */
export class MeasureStore {
  /** Bos depo kurar; degisince onChange cagrilir. */
  constructor(onChange) {
    this.onChange = onChange;
    this.mapId = null;
    this.items = [];
    this.visible = true;
    this.refMapId = null;
    this.refItems = [];
  }

  /** Haritanin kayitli olcumlerini okur (depo kullanilamazsa veya bozuksa bos). */
  read(mapId) {
    try {
      const raw = localStorage.getItem(STORAGE_PREFIX + mapId);
      const parsed = raw ? JSON.parse(raw) : [];
      return Array.isArray(parsed) ? parsed.filter((item) => item && item.kind in MEASURE_KINDS) : [];
    } catch {
      return [];
    }
  }

  /** Haritaya gecer ve kayitli olcumleri yukler. */
  setMap(mapId) {
    this.mapId = mapId;
    this.items = this.read(mapId);
    this.onChange();
  }

  /** Ust uste gosterilen referans haritanin sabit olcumlerini yukler (null: yok). */
  setReference(mapId) {
    this.refMapId = mapId;
    this.refItems = mapId ? this.read(mapId) : [];
    this.onChange();
  }

  /** Referans katin olcumlerini hizalama donusumuyle (referans -> etkin, metre) etkin haritada cizer. */
  drawReference(ctx, view, world) {
    if (!this.visible || this.refItems.length === 0 || !view.meta) {
      return false;
    }
    for (const item of this.refItems) {
      const points = item.points.map(([x, y]) => {
        const moved = applyTransform(world, x, y);
        return [moved.x, moved.y];
      });
      drawMeasurement(ctx, view, { ...item, points }, { color: COLOR_REFERENCE });
    }
    return true;
  }

  /** Olcumu sabitler ve kaydeder. */
  add(measurement) {
    const next = Math.max(0, ...this.items.map((item) => Number(String(item.id).slice(1)) || 0)) + 1;
    this.items.push({ id: `m${next}`, kind: measurement.kind, points: measurement.points });
    this.save();
  }

  /** Tek olcumu siler. */
  remove(id) {
    this.items = this.items.filter((item) => item.id !== id);
    this.save();
  }

  /** Hepsini siler. */
  clear() {
    this.items = [];
    this.save();
  }

  /** Gorunurlugu degistirir (kaydedilmez). */
  setVisible(visible) {
    this.visible = visible;
    this.onChange();
  }

  /** Olcumleri yerel depoya yazar; depo yoksa sessizce gecer. */
  save() {
    try {
      localStorage.setItem(STORAGE_PREFIX + this.mapId, JSON.stringify(this.items));
    } catch {
      // Depo kapali (gizli pencere vb.): olcumler yalnizca oturum boyunca kalir.
    }
    this.onChange();
  }

  /** Sabitlenmis olcumleri cizer; arac etkinse biraz daha belirgindir. */
  draw(ctx, view, { toolActive, profile }) {
    if (!this.visible || this.items.length === 0 || !view.meta) {
      return false;
    }
    for (const item of this.items) {
      drawMeasurement(ctx, view, item, { color: toolActive ? COLOR_PINNED : COLOR_PINNED_DIM, profile });
    }
    return true;
  }
}

/** Olcum araci. */
export class MeasureTool extends Tool {
  /** Alt arac "Mesafe", yakalama "Otomatik" ile baslar. */
  constructor(editor) {
    super(editor);
    this.sub = 'distance';
    this.snapMode = 'auto';
    this.points = [];
    this.hover = null;
    this.last = null;
    this.strip = null;
    // Mesafe/cizgide klavyeden yazilan uzunluk [m]; Enter bir sonraki noktayi o uzakliga koyar.
    this.typed = '';
  }

  /** Etkin belgenin robot profili (yoksa null). */
  profile() {
    return this.editor.analysis ? this.editor.analysis.profileCard.profile : null;
  }

  /** Alt arac tanimi. */
  subTool() {
    return SUB_TOOLS.find((entry) => entry.kind === this.sub);
  }

  /** Serit ve imleci gosterir. */
  activate() {
    this.buildStrip();
    this.strip.hidden = false;
    this.updateStrip();
  }

  /** Serit gizlenir; yarim kalan olcum birakilir. */
  deactivate() {
    this.cancel();
    this.last = null;
    if (this.strip) {
      this.strip.hidden = true;
    }
  }

  /** Yarim olcumu birakir. */
  cancel() {
    this.points = [];
    this.hover = null;
    this.typed = '';
    this.editor.requestRender();
  }

  /** Alt arac secer ve yarim isi birakir. */
  setSub(kind) {
    this.sub = kind;
    this.points = [];
    this.last = null;
    this.updateStrip();
    this.editor.requestRender();
  }

  /** Alt araclari sirayla dolasir. */
  cycleSub() {
    const index = SUB_TOOLS.findIndex((entry) => entry.kind === this.sub);
    this.setSub(SUB_TOOLS[(index + 1) % SUB_TOOLS.length].kind);
  }

  /** Alt arac seridini bir kez kurar. */
  buildStrip() {
    if (this.strip) {
      return;
    }
    this.readout = h('span', { className: 'measure-readout' });
    this.snapSelect = h('select', {
      title: 'Nokta yakalama: duvar kenarına, hücre merkezine veya köşesine yapışır',
      onChange: () => { this.snapMode = this.snapSelect.value; },
    }, ...SNAP_MODES.map((mode) => h('option', { value: mode, text: SNAP_LABELS[mode] })));
    this.buttons = SUB_TOOLS.map((entry) => h('button', {
      type: 'button', className: 'mini-btn', text: entry.label, title: entry.hint,
      dataset: { kind: entry.kind }, onClick: () => this.setSub(entry.kind),
    }));
    this.strip = h('div', { className: 'measure-strip', hidden: true },
      h('div', { className: 'measure-row' }, ...this.buttons, this.snapSelect),
      this.readout);
    document.getElementById('stage').append(this.strip);
  }

  /** Seridin secili alt arac ve ipucu gostergesini yeniler. */
  updateStrip() {
    if (!this.strip) {
      return;
    }
    for (const button of this.buttons) {
      button.classList.toggle('active', button.dataset.kind === this.sub);
    }
    this.snapSelect.value = this.snapMode;
    this.readout.textContent = this.subTool().hint;
  }

  /** Tiklanan noktayi (yakalama ve Shift kilidiyle) map cercevesinde metre olarak verir. */
  pickPoint(cell, args) {
    const { grid, view } = this.editor;
    let target = snapPoint(grid, cell.point, { mode: this.snapMode });
    const previous = this.points.at(-1);
    if (args.shift && previous && ['distance', 'path'].includes(this.sub)) {
      const from = view.worldToCell(previous[0], previous[1]);
      target = lockAngle(from, target, ANGLE_LOCK_STEP_RAD, view.rotation);
    }
    const world = view.cellToWorld(target.x, target.y);
    return [world.x, world.y];
  }

  /** Nokta ekler; olcum tamamlandiysa sonuca cevirir. */
  onDown(cell, args) {
    if (this.sub === 'clearance') {
      this.measureClearance(cell);
      return;
    }
    this.last = null;
    this.points.push(this.pickPoint(cell, args));
    const need = this.subTool().need;
    if (need > 0 && this.points.length === need) {
      this.complete();
    } else {
      this.showProgress();
    }
    this.editor.requestRender();
  }

  /** Imlecin altindaki en dar acikligi olcer. */
  measureClearance(cell) {
    const { grid, view } = this.editor;
    const maxCells = CLEARANCE_MAX_M / view.meta.resolution;
    const opening = narrowestOpening(grid, cell.point.x, cell.point.y, maxCells);
    if (!opening) {
      this.readout.textContent = 'Bu noktadan iki yöne duvar bulunamadı.';
      return;
    }
    const a = view.cellToWorld(opening.a[0], opening.a[1]);
    const b = view.cellToWorld(opening.b[0], opening.b[1]);
    this.points = [[a.x, a.y], [b.x, b.y]];
    this.complete();
    this.editor.requestRender();
  }

  /** Tamamlanan olcumu "son olcum" yapar (Enter ile sabitlenir). */
  complete() {
    this.last = { kind: this.sub, points: this.points.slice() };
    this.points = [];
    this.hover = null;
    const lines = describeMeasurement(this.last, this.profile());
    this.readout.textContent = `${lines.join(' · ')} — Enter: sabitle`;
  }

  /** Cok noktali olcumu (Enter veya cift tik) tamamlar. */
  finish() {
    if (this.points.length >= minPoints(this.sub)) {
      this.complete();
      this.editor.requestRender();
    }
  }

  /** Cift tik: cok noktali olcumu bitirir; cift tikin ikinci basisi eklenen kopya nokta atilir. */
  onDoubleClick() {
    const kind = this.sub;
    if (kind === 'path' || kind === 'area') {
      const [a, b] = [this.points.at(-2), this.points.at(-1)];
      if (a && b && a[0] === b[0] && a[1] === b[1]) {
        this.points.pop();
      }
      this.finish();
    }
  }

  /** Imlec hareketi: onizleme ve anlik deger. */
  onMove(cell, args) {
    if (this.points.length === 0) {
      return;
    }
    this.hover = this.pickPoint(cell, args);
    this.showProgress();
    this.editor.requestRender();
  }

  /** Olcum surerken anlik degeri seritte gosterir. */
  showProgress() {
    if (!this.readout || this.points.length === 0) {
      return;
    }
    const points = this.hover ? [...this.points, this.hover] : this.points;
    const need = minPoints(this.sub);
    if (points.length < need) {
      this.readout.textContent = `${this.subTool().label}: ${points.length}/${need} nokta`;
      return;
    }
    const lines = describeMeasurement({ kind: this.sub, points }, this.profile());
    this.readout.textContent = lines.join(' · ');
  }

  /** Yazilan uzunlukla son noktadan imlec yonunde yeni nokta ekler. */
  addTypedPoint() {
    const length = parseLengthInput(this.typed);
    this.typed = '';
    if (length === null) {
      this.showProgress();
      return;
    }
    this.points.push(pointAtDistance(this.points.at(-1), this.hover, length));
    const need = this.subTool().need;
    if (need > 0 && this.points.length === need) {
      this.complete();
    } else {
      this.showProgress();
    }
    this.editor.requestRender();
  }

  /** Klavye: sayilar, Esc, Enter, Backspace, Tab. */
  onKey(event) {
    const numeric = this.points.length > 0 && ['distance', 'path'].includes(this.sub);
    if (numeric && /^[0-9.,]$/.test(event.key)) {
      this.typed += event.key === ',' ? '.' : event.key;
      this.readout.textContent = `Uzunluk: ${this.typed} m — Enter: o uzaklığa nokta koy`;
      return true;
    }
    if (numeric && this.typed && event.key === 'Backspace') {
      this.typed = this.typed.slice(0, -1);
      this.readout.textContent = `Uzunluk: ${this.typed} m`;
      return true;
    }
    if (numeric && this.typed && event.key === 'Enter') {
      this.addTypedPoint();
      return true;
    }
    if (event.key === 'Escape' && this.typed) {
      this.typed = '';
      this.showProgress();
      return true;
    }
    if (event.key === 'Escape') {
      if (this.points.length > 0 || this.last) {
        this.points = [];
        this.last = null;
        this.updateStrip();
        this.editor.requestRender();
      } else {
        this.editor.selectPreviousTool();
      }
      return true;
    }
    if (event.key === 'Enter') {
      if (this.points.length > 0) {
        this.finish();
      } else if (this.last) {
        this.editor.measure.add(this.last);
        this.last = null;
        this.updateStrip();
        this.editor.requestRender();
      }
      return true;
    }
    if (event.key === 'Backspace' && this.points.length > 0) {
      this.points.pop();
      this.showProgress();
      this.editor.requestRender();
      return true;
    }
    if (event.key === 'Tab') {
      this.cycleSub();
      return true;
    }
    return false;
  }

  /** Surmekte olan ve son olcumu cizer. */
  drawOverlay(ctx, view) {
    const points = this.hover && this.points.length > 0 ? [...this.points, this.hover] : this.points;
    if (points.length > 0) {
      drawMeasurement(ctx, view, { kind: this.sub, points }, { color: COLOR_LIVE, profile: this.profile() });
    }
    if (this.last) {
      drawMeasurement(ctx, view, this.last, { color: COLOR_LIVE, profile: this.profile() });
    }
    return points.length > 0 || Boolean(this.last);
  }

  /** Ipucu. */
  hint() {
    return 'Mesafe, yarıçap, açı, alan, açıklık ölçer. Tab: alt araç, Shift: 15° kilit, '
      + 'Enter: sabitle, Esc: çık. Sabitlenenler her kipte görünür.';
  }
}

/** Sabitlenmis olcumlerin listesini gosteren dugme ve acilir kutu. */
export class MeasureListView {
  /** Dugmeyi sahneye ekler; depo degisince kendini yeniler. */
  constructor(store, stage) {
    this.store = store;
    this.open = false;
    this.button = h('button', { type: 'button', className: 'measure-list-btn', hidden: true,
      title: 'Sabitlenmiş ölçümler', onClick: () => { this.open = !this.open; this.render(); } });
    this.popup = h('div', { className: 'measure-list', hidden: true });
    stage.append(this.button, this.popup);
  }

  /** Listeyi depodan yeniden cizer. */
  render() {
    const items = this.store.items;
    this.button.hidden = items.length === 0;
    this.button.textContent = `Ölçüler (${items.length})`;
    this.popup.hidden = !this.open || items.length === 0;
    if (this.popup.hidden) {
      return;
    }
    const rows = items.map((item) => h('div', { className: 'measure-item' },
      h('span', { className: 'measure-name', text: MEASURE_KINDS[item.kind] }),
      h('span', { className: 'measure-value', text: describeMeasurement(item)[0] }),
      h('button', { type: 'button', className: 'mini-btn', text: 'Sil', onClick: () => this.store.remove(item.id) })));
    this.popup.replaceChildren(...rows, h('div', { className: 'measure-foot' },
      h('button', { type: 'button', className: 'mini-btn', text: this.store.visible ? 'Gizle' : 'Göster',
        onClick: () => this.store.setVisible(!this.store.visible) }),
      h('button', { type: 'button', className: 'mini-btn', text: 'Tümünü sil',
        onClick: () => this.store.clear() })));
  }
}
