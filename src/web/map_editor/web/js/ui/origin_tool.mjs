// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Origin araci (tek harita): haritayi dunyaya (map cercevesi) gore tasir ve dondurur. Turuncu
 * isaret haritada yeni (0, 0) olacak noktadir; x ekseni (kirmizi) yeni +x yonudur.
 * Sol surukle: isareti tasir; Alt+sol tik: isareti tiklanan yere koyar; sag surukle: ekseni
 * isaret etrafinda dondurur (Shift: 10 kat ince); Alt+tekerlek ve Q/W: 0.5 derece (Shift 0.1).
 * Her adim geri alinir (Ctrl+Z). "Uygula" yeni revizyon yazar: aci 0 ise pikseller aynen
 * kalir (yalniz origin), aci varsa pikseller dondurulur (Nav2 origin yaw'i yok sayar).
 */

import { normalizeAngle } from '../waypoints.mjs';
import { isPureTranslation } from '../realign.mjs';
import { Tool } from '../tools.mjs';
import { applyTransform, cellTransformFromWorld, invertTransform } from '../transform2d.mjs';
import { h } from './dom.mjs';
import { describeTransform, saveRealignedRevision } from './realign_save.mjs';

/** Q/W ve Alt+tekerlek donme adimlari [derece]. */
const ROTATE_STEP_DEG = 0.5;
const ROTATE_FINE_STEP_DEG = 0.1;
/** Sag surukleme sirasinda Shift ile duyarlilik carpani. */
const FINE_DRAG_FACTOR = 0.1;
/** Yeni origin eksenlerinin ekrandaki uzunlugu [piksel]. */
const AXIS_LENGTH_PX = 70;
/** Geri alinabilir adim sayisi. */
const MAX_STEPS = 200;
/** Ozdes sayma toleransi [m, rad]. */
const IDENTITY_TOLERANCE = 1e-9;
/** Yeni origin isaretinin rengi. */
const MARKER_COLOR = '#f97316';

/** Tek haritanin origin/yon ayari araci. */
export class OriginTool extends Tool {
  /** Ozdes hedefle baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'move';
    this.acceptsRightClick = true;
    this.mapId = null;
    this.drag = null;
    this.reset();
  }

  /** Hedefi (mevcut origin) ve adim gecmisini sifirlar. */
  reset() {
    this.target = { x: 0, y: 0, phi: 0 };
    this.undoStack = [];
    this.redoStack = [];
  }

  /** Paneli kurar. */
  attachPanel(section) {
    const button = (label, onClick, extra = '') => h('button', { type: 'button', className: `mini-btn ${extra}`.trim(), text: label, onClick });
    this.fields = ['x', 'y', 'phi'].map(() => {
      const input = h('input', { type: 'number', step: 0.01 });
      input.addEventListener('change', () => this.fieldsChanged());
      return input;
    });
    this.fields[2].step = 0.5;
    this.buttons = {
      undo: button('↶ Geri al', () => this.undo()),
      redo: button('↷ Yinele', () => this.redo()),
      reset: button('Sıfırla', () => this.resetTarget()),
      apply: button('Origin\'i uygula (yeni revizyon)', () => this.apply(), 'primary'),
      done: button('Bitir', () => this.editor.selectPreviousTool()),
    };
    this.summary = h('p', { className: 'muted' });
    section.append(
      h('h2', { text: 'Origin ve yön' }),
      h('p', { className: 'muted', text: 'Haritayı dünyaya (map çerçevesi) göre konumlandırır. Turuncu işaret yeni (0, 0) noktasıdır: sol sürükle taşır, Alt+tık oraya koyar, sağ sürükle x eksenini (kırmızı) döndürür. Kırmızı-yeşil ince işaret mevcut origin\'dir.' }),
      h('div', { className: 'selection-grid' },
        ...['Yeni origin x [m]', 'y [m]', 'x ekseni [°]'].map((label, k) => h('label', { className: 'selection-field', title: k < 2 ? 'Yeni (0, 0) noktasının mevcut çerçevedeki konumu' : 'Yeni +x ekseninin mevcut çerçevedeki açısı (saat yönünün tersi +)' }, h('span', { text: label }), this.fields[k]))),
      this.summary,
      h('div', { className: 'compare-group' }, h('h3', { text: '1 · Ayarla' }),
        h('div', { className: 'row' }, this.buttons.undo, this.buttons.redo, this.buttons.reset)),
      h('div', { className: 'compare-group' }, h('h3', { text: '2 · Kalıcı yap' }),
        h('p', { className: 'muted', text: 'Haritanın yeni revizyonunu yazar; bölgeler ve noktalar da taşınır. Nav2 için sonra "Etkinleştir".' }),
        h('div', { className: 'row' }, this.buttons.apply)),
      h('div', { className: 'row' }, this.buttons.done));
  }

  /** Arac secilince: baska haritaya gecildiyse hedef sifirlanir, panel tazelenir. */
  activate() {
    if (this.mapId !== this.editor.mapId) {
      this.mapId = this.editor.mapId;
      this.reset();
    }
    this.refresh();
  }

  /** Yarim suruklemeyi birakir. */
  cancel() {
    this.drag = null;
    this.editor.requestRender();
  }

  /** Hedefin karsiligi olan donusum W: eski cerceve -> yeni cerceve. */
  world() {
    const { x, y, phi } = this.target;
    const moved = applyTransform({ tx: 0, ty: 0, theta: -phi }, x, y);
    return { tx: -moved.x, ty: -moved.y, theta: -phi };
  }

  /** Hedef mevcut origin'e esitse true. */
  isIdentity() {
    const { x, y, phi } = this.target;
    return Math.abs(x) < IDENTITY_TOLERANCE && Math.abs(y) < IDENTITY_TOLERANCE && Math.abs(phi) < IDENTITY_TOLERANCE;
  }

  /** Hedef degismeden hemen once cagrilir: onceki hali geri alma yiginina koyar. */
  checkpoint() {
    this.undoStack.push({ ...this.target });
    if (this.undoStack.length > MAX_STEPS) {
      this.undoStack.shift();
    }
    this.redoStack = [];
  }

  /** Hedefi degistirir ve ekrani/paneli yeniler. */
  setTarget(target) {
    this.target = { ...target, phi: normalizeAngle(target.phi) };
    this.refresh();
    this.editor.requestRender();
  }

  /** Ctrl+Z: son adimi geri alir. */
  undo() {
    this.step(this.undoStack, this.redoStack, 'Geri alınacak origin adımı yok.');
  }

  /** Ctrl+Shift+Z / Ctrl+Y: adimi yineler. */
  redo() {
    this.step(this.redoStack, this.undoStack, 'Yinelenecek origin adımı yok.');
  }

  /** Yigindan bir hedef alir; degistirmeyen (yalniz tiklanan) adimlari atlar. */
  step(from, to, emptyMessage) {
    const same = (a) => a.x === this.target.x && a.y === this.target.y && a.phi === this.target.phi;
    while (from.length && same(from.at(-1))) {
      from.pop();
    }
    if (!from.length) {
      this.editor.compare.toast(emptyMessage, 'info');
      return;
    }
    to.push({ ...this.target });
    this.setTarget(from.pop());
  }

  /** Hedefi mevcut origin'e dondurur (geri alinabilir). */
  resetTarget() {
    this.checkpoint();
    this.setTarget({ x: 0, y: 0, phi: 0 });
  }

  /** Panel alanlari degisince hedefi gunceller. */
  fieldsChanged() {
    const [x, y, phiDeg] = this.fields.map((input) => Number(input.value));
    if (![x, y, phiDeg].every(Number.isFinite)) {
      this.refresh();
      return;
    }
    this.checkpoint();
    this.setTarget({ x, y, phi: (phiDeg * Math.PI) / 180 });
  }

  /** Imlecin dunya konumu. */
  worldOf(cell) {
    return this.editor.view.cellToWorld(cell.point.x, cell.point.y);
  }

  /** Sol: isareti tasi (Alt: tiklanan yere koy); sag: ekseni dondur. */
  onDown(cell, args) {
    const point = this.worldOf(cell);
    this.checkpoint();
    if (args.button === 2) {
      this.drag = { mode: 'spin', start: Math.atan2(point.y - this.target.y, point.x - this.target.x), phi: this.target.phi };
    } else if (args.alt) {
      this.setTarget({ ...this.target, x: point.x, y: point.y });
    } else {
      this.drag = { mode: 'move', start: point, x: this.target.x, y: this.target.y };
    }
  }

  /** Surukleme: isaret kayar veya eksen doner. */
  onMove(cell, args) {
    const drag = this.drag;
    if (!drag) {
      return;
    }
    const point = this.worldOf(cell);
    if (drag.mode === 'move') {
      this.setTarget({ ...this.target, x: drag.x + point.x - drag.start.x, y: drag.y + point.y - drag.start.y });
      return;
    }
    const angle = Math.atan2(point.y - this.target.y, point.x - this.target.x);
    const delta = normalizeAngle(angle - drag.start) * (args.shift ? FINE_DRAG_FACTOR : 1);
    this.setTarget({ ...this.target, phi: drag.phi + delta });
  }

  /** Surukleme biter. */
  onUp() {
    this.drag = null;
  }

  /** Alt+tekerlek: ekseni 0.5 derece (Shift 0.1) dondurur. */
  onAltWheel(deltaY, shift) {
    this.rotateBy((shift ? ROTATE_FINE_STEP_DEG : ROTATE_STEP_DEG) * (deltaY > 0 ? -1 : 1));
  }

  /** Ekseni derece cinsinden dondurur (tek adim). */
  rotateBy(degrees) {
    this.checkpoint();
    this.setTarget({ ...this.target, phi: this.target.phi + (degrees * Math.PI) / 180 });
  }

  /** Q/W dondurur, Esc araci kapatir. */
  onKey(event) {
    if (event.code === 'KeyQ' || event.code === 'KeyW') {
      const step = event.shiftKey ? ROTATE_FINE_STEP_DEG : ROTATE_STEP_DEG;
      this.rotateBy(event.code === 'KeyQ' ? step : -step);
      return true;
    }
    if (event.key === 'Escape') {
      this.editor.selectPreviousTool();
      return true;
    }
    return false;
  }

  /** Dunya noktasinin ekran konumu. */
  screenOf(view, x, y) {
    const cell = view.worldToCell(x, y);
    return view.cellToScreen(cell.x, cell.y);
  }

  /** Yeni origin isaretini, eksenlerini ve mevcut origin'den kesik cizgiyi cizer. */
  drawOverlay(ctx, view) {
    const { x, y, phi } = this.target;
    const o = this.screenOf(view, x, y);
    const current = this.screenOf(view, 0, 0);
    const axis = (dx, dy) => {
      const p = this.screenOf(view, x + dx, y + dy);
      const length = Math.hypot(p.x - o.x, p.y - o.y) || 1;
      return { x: o.x + ((p.x - o.x) / length) * AXIS_LENGTH_PX, y: o.y + ((p.y - o.y) / length) * AXIS_LENGTH_PX };
    };
    ctx.save();
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = MARKER_COLOR;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(current.x, current.y);
    ctx.lineTo(o.x, o.y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.font = '600 13px system-ui, sans-serif';
    for (const [color, label, end] of [['#ef4444', 'x', axis(Math.cos(phi), Math.sin(phi))], ['#22c55e', 'y', axis(-Math.sin(phi), Math.cos(phi))]]) {
      ctx.strokeStyle = color;
      ctx.fillStyle = color;
      ctx.lineWidth = 4;
      ctx.beginPath();
      ctx.moveTo(o.x, o.y);
      ctx.lineTo(end.x, end.y);
      ctx.stroke();
      ctx.fillText(label, end.x + 4, end.y - 4);
    }
    ctx.fillStyle = MARKER_COLOR;
    ctx.beginPath();
    ctx.arc(o.x, o.y, 7, 0, 2 * Math.PI);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.restore();
    return true;
  }

  /** Paneli hedefe ve kurallara gore yeniler. */
  refresh() {
    if (!this.fields) {
      return;
    }
    const { x, y, phi } = this.target;
    const values = [x.toFixed(3), y.toFixed(3), ((phi * 180) / Math.PI).toFixed(2)];
    this.fields.forEach((input, k) => {
      if (document.activeElement !== input) {
        input.value = values[k];
      }
    });
    const world = this.world();
    this.summary.textContent = this.isIdentity() ? 'Değişiklik yok: harita mevcut origin\'inde.'
      : `Harita dünyada şöyle taşınacak: ${describeTransform(world)}${isPureTranslation(world) ? ' (pikseller aynen kalır)' : ' (açı var: pikseller döndürülür)'}.`;
    const doc = this.editor.doc;
    const dirty = doc && doc.isDirty();
    const rules = {
      undo: [this.undoStack.length > 0, 'Geri alınacak adım yok.', 'Son origin adımını geri alır (Ctrl+Z).'],
      redo: [this.redoStack.length > 0, 'Yinelenecek adım yok.', 'Geri alınan adımı yineler (Ctrl+Shift+Z).'],
      reset: [!this.isIdentity(), 'İşaret zaten mevcut origin\'de.', 'İşareti mevcut origin\'e döndürür (geri alınabilir).'],
      apply: [!this.isIdentity() && !dirty, this.isIdentity() ? 'Uygulanacak değişiklik yok.' : 'Haritada kaydedilmemiş değişiklik var; önce kaydet.',
        'Haritanın YENİ revizyonunu yazar: turuncu nokta (0, 0), turuncu x ekseni +x olur. Açı varsa pikseller döndürülür (duvarlar korunur). Bölge ve noktalar da taşınır, diğer haritalarla hizalamalar güncellenir. Eski revizyonlar kalır.'],
      done: [true, '', 'Aracı kapatır; uygulanmamış ayar bu oturumda kalır.'],
    };
    for (const [key, [enabled, reason, text]] of Object.entries(rules)) {
      this.buttons[key].disabled = !enabled;
      this.buttons[key].title = enabled ? text : `${text}\n\nŞu an kapalı: ${reason}`;
    }
  }

  /** Ayari haritanin yeni revizyonu olarak yazar ve haritayi ekranda yerinde tutarak yeniden yukler. */
  async apply() {
    const editor = this.editor;
    const doc = editor.doc;
    if (this.isIdentity() || doc.isDirty()) {
      return;
    }
    const world = this.world();
    const detail = isPureTranslation(world) ? 'Pikseller aynen kalır, yalnız origin değişir.'
      : 'Açı var: pikseller yeniden örneklenerek döndürülür (duvarlar korunur, en çok 1 hücre kalınlaşabilir).';
    if (!window.confirm(`${doc.mapId} haritasının yeni revizyonu yazılacak (${describeTransform(world)}). ${detail}\nBölgeler ve noktalar da taşınır; eski revizyonlar silinmez. Devam edilsin mi?`)) {
      return;
    }
    try {
      const oldMeta = doc.meta;
      const oldHeight = doc.grid.height;
      const previousMatrix = editor.view.cameraMatrix();
      const record = await saveRealignedRevision(doc, world, {
        note: `Origin ayarı (${describeTransform(world)})`,
        latticeMeta: { resolution: oldMeta.resolution, origin: [0, 0, 0] }, latticeHeight: oldHeight,
      });
      await editor.compare.rebasePairs(doc.mapId, null, world);
      await editor.openMap(doc.mapId, record.revision);
      // Harita ekranda yerinde kalir: yeni hucre -> eski hucre donusumu W'nin tersidir.
      const pose = cellTransformFromWorld(invertTransform(world), oldMeta, oldHeight, editor.doc.meta, editor.grid.height);
      if (pose) {
        Object.assign(editor.view, editor.cameraKeepingScreen(previousMatrix, pose));
        editor.view.cameraChanged();
      }
      await editor.compare.loadAlignments();
      this.mapId = editor.mapId;
      this.reset();
      this.refresh();
      editor.requestRender();
      editor.compare.toast(`${doc.mapId} ${record.revision} olarak kaydedildi (yeni origin). Nav2 için bu revizyonu "Etkinleştir".`, 'success');
    } catch (error) {
      editor.compare.toast(error.message, 'error');
    }
  }

  /** Ipucu. */
  hint() {
    return 'Sol sürükle: yeni origin işaretini taşı (Alt+tık: oraya koy). Sağ sürükle: x eksenini döndür (Shift: ince). Q/W, Alt+tekerlek: 0.5°. Ctrl+Z: adım geri. Esc: çık.';
  }
}
