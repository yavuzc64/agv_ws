// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Duzenleme araclari. Her arac editor nesnesi uzerinden calisir:
 *   editor.grid, editor.view, editor.settings {value, width, filled},
 *   editor.beginEdit() -> EditRecorder, editor.flush(recorder),
 *   editor.commit(recorder, operation), editor.requestRender().
 * Isaretci olaylari tamsayi hucre ve surekli hucre koordinatiyla gelir:
 *   {x, y, shift, point: {x, y}}.
 * Gorunum donukken sekiller ve Shift kilitleri ekran eksenlerine gore calisir.
 */

import { FREE } from './grid.mjs';
import {
  drawLine, fillPolygon, fillPolygonContinuous, fillRect, floodFill, snapToAngle, snapToSquare,
  stampDisc, strokePolygon, strokeRect,
} from './raster.mjs';
import { VALUE_COLORS } from './view.mjs';

/** Cokgeni kapatmak icin ilk koseye tiklama yaricapi [ekran pikseli]. */
const CLOSE_RADIUS_PX = 10;

/** Hucre degerinin yari saydam onizleme rengi. */
function previewFill(value, alpha = 0.55) {
  const [r, g, b] = VALUE_COLORS[value] ?? [value, value, value];
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

/** Onizleme cizgilerinin vurgu rengi. */
const ACCENT = '#38bdf8';

/** Hucre merkezinin ekran konumu. */
function cellCenter(view, cell) {
  return view.cellToScreen(cell[0] + 0.5, cell[1] + 0.5);
}

/** Bitis hucresini baslangica gore ekranda en yakin 45 derecelik yone yaslar. */
function snapAngleInView(view, start, end) {
  if (!view.isRotated()) {
    return snapToAngle(start[0], start[1], end[0], end[1]);
  }
  // Fark vektoru ekran eksenlerine dondurulur, aci 45 derecenin katina yuvarlanir
  // (uzunluk korunur), geri dondurulup en yakin hucreye oturtulur.
  const d = view.toViewFrame(end[0] - start[0], end[1] - start[1]);
  const step = Math.PI / 4;
  const angle = Math.round(Math.atan2(d.y, d.x) / step) * step;
  const length = Math.hypot(d.x, d.y);
  const back = view.fromViewFrame(Math.cos(angle) * length, Math.sin(angle) * length);
  return [start[0] + Math.round(back.x), start[1] + Math.round(back.y)];
}

/** Bitis noktasini ekranda kare olusturacak sekilde ayarlar (surekli hucre koordinati). */
function snapSquareInView(view, start, end) {
  const d = view.toViewFrame(end.x - start.x, end.y - start.y);
  const side = Math.max(Math.abs(d.x), Math.abs(d.y));
  const back = view.fromViewFrame(Math.sign(d.x || 1) * side, Math.sign(d.y || 1) * side);
  return { x: start.x + back.x, y: start.y + back.y };
}

/** Ekrana hizali dikdortgenin dort kosesini surekli hucre koordinatinda verir. */
function viewAlignedCorners(view, start, end) {
  const a = view.toViewFrame(start.x, start.y);
  const b = view.toViewFrame(end.x, end.y);
  return [[a.x, a.y], [b.x, a.y], [b.x, b.y], [a.x, b.y]]
    .map(([x, y]) => view.fromViewFrame(x, y))
    .map((p) => [p.x, p.y]);
}

/** Tum araclarin ortak, bos davranisli tabani. */
class Tool {
  /** Araci editore baglar. */
  constructor(editor) {
    this.editor = editor;
  }

  /** Arac secilince cagrilir. */
  activate() {}

  /** Arac birakilinca veya Esc ile yarim is iptal edilir. */
  cancel() {}

  /** Baska araca gecilirken cagrilir (imlec gibi ogeleri gizlemek icin). */
  deactivate() {}

  /** Kamera veya ayar degisince imleci yeniler. */
  refreshCursor() {}

  /** Isaretci basildi. */
  onDown() {}

  /** Isaretci hareket etti. */
  onMove() {}

  /** Isaretci birakildi. */
  onUp() {}

  /** Cift tiklama. */
  onDoubleClick() {}

  /** Klavye tusu; arac kullandiysa true dondurur. */
  onKey() {
    return false;
  }

  /** Arac onizlemesini ekran koordinatinda cizer; bir sey cizdiyse true dondurur. */
  drawOverlay() {
    return false;
  }

  /** Kenar panelinde gosterilecek kisa kullanim ipucu. */
  hint() {
    return '';
  }
}

/** Surukleyerek gorunumu kaydirir. */
export class PanTool extends Tool {
  /** Kaydirma icin son ekran konumunu tutar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'grab';
    this.last = null;
  }

  /** Surukleme baslar. */
  onDown(cell, event) {
    this.last = { x: event.screenX, y: event.screenY };
  }

  /** Surukleme kadar kaydirir. */
  onMove(cell, event) {
    if (!this.last) {
      return;
    }
    this.editor.view.panBy(event.screenX - this.last.x, event.screenY - this.last.y);
    this.last = { x: event.screenX, y: event.screenY };
  }

  /** Surukleme biter. */
  onUp() {
    this.last = null;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükleyerek kaydır. Her araçta Boşluk tuşu basılıyken veya orta tuşla da kaydırabilirsin.';
  }
}

/** Serbest el fircasi; silgi kipi her zaman bos deger yazar. */
export class BrushTool extends Tool {
  /** Firca veya silgi kurar. */
  constructor(editor, { eraser = false } = {}) {
    super(editor);
    this.eraser = eraser;
    this.cursor = 'none';
    this.recorder = null;
    this.points = [];
    this.hover = null;
  }

  /** Yazilacak deger. */
  value() {
    return this.eraser ? FREE : this.editor.settings.value;
  }

  /** Vurus baslar; ilk iz basilir. */
  onDown(cell) {
    this.recorder = this.editor.beginEdit();
    this.points = [[cell.x, cell.y]];
    stampDisc(this.recorder, cell.x, cell.y, this.editor.settings.width, this.value());
    this.editor.flush(this.recorder);
  }

  /** Son noktadan yeni noktaya kalin cizgi cekerek bosluksuz iz birakir. */
  onMove(cell) {
    this.hover = cell;
    this.refreshCursor();
    if (!this.recorder) {
      return;
    }
    const [lastX, lastY] = this.points.at(-1);
    if (lastX === cell.x && lastY === cell.y) {
      return;
    }
    drawLine(this.recorder, lastX, lastY, cell.x, cell.y, this.editor.settings.width, this.value());
    this.points.push([cell.x, cell.y]);
    this.editor.flush(this.recorder);
  }

  /** Vurusu tek bir geri alinabilir islem olarak kaydeder. */
  onUp() {
    if (!this.recorder) {
      return;
    }
    this.editor.commit(this.recorder, {
      tool: this.eraser ? 'eraser' : 'brush',
      value: this.value(),
      width: this.editor.settings.width,
      points: this.points,
    });
    this.recorder = null;
  }

  /** Yarim vurus da kaydedilir; ciziminin yarisi kaybolmasin. */
  cancel() {
    this.onUp();
  }

  /** Firca izini imlecin altinda daire olarak gosterir (HTML ogesi; canvas boyanmaz). */
  refreshCursor() {
    const view = this.editor.view;
    if (!this.hover || !view.grid) {
      view.hideBrushCursor();
      return;
    }
    const center = cellCenter(view, [this.hover.x, this.hover.y]);
    view.placeBrushCursor(center.x, center.y, this.editor.settings.width * view.scale,
      previewFill(this.value(), 0.35));
  }

  /** Araci birakinca imleci gizler. */
  deactivate() {
    this.hover = null;
    this.editor.view.hideBrushCursor();
  }

  /** Ipucu. */
  hint() {
    return this.eraser
      ? 'Sürükleyerek sil. Silgi hücreleri her zaman “Boş” yapar. Boyut: [ ve ]'
      : 'Sürükleyerek seçili değeri boya. Boyut: [ ve ]';
  }
}

/** Iki nokta arasinda surukleyerek sekil cizen araclarin tabani. */
class DragShapeTool extends Tool {
  /** Baslangic ve bitis hucresini tutar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
    this.start = null;
    this.end = null;
  }

  /** Sekil baslar. */
  onDown(cell) {
    this.start = [cell.x, cell.y];
    this.end = [cell.x, cell.y];
    this.editor.requestRender();
  }

  /** Bitis noktasini gunceller; Shift kisitlamasi alt sinifta. */
  onMove(cell) {
    if (!this.start) {
      return;
    }
    this.end = this.constrain(this.start, [cell.x, cell.y], cell.shift);
    this.editor.requestRender();
  }

  /** Bitis noktasina Shift kisitlamasi uygular. */
  constrain(start, end) {
    return end;
  }

  /** Sekli izgaraya yazar ve kaydeder. */
  onUp() {
    if (!this.start) {
      return;
    }
    const recorder = this.editor.beginEdit();
    const operation = this.rasterize(recorder, this.start, this.end);
    this.editor.commit(recorder, operation);
    this.start = null;
    this.end = null;
  }

  /** Yarim sekli iptal eder. */
  cancel() {
    this.start = null;
    this.end = null;
    this.editor.requestRender();
  }

  /** Esc ile iptal. */
  onKey(event) {
    if (event.key === 'Escape' && this.start) {
      this.cancel();
      return true;
    }
    return false;
  }
}

/** Duz cizgi araci; Shift 45 derecelik yonlere yaslar. */
export class LineTool extends DragShapeTool {
  /** Shift ile aciyi ekran eksenlerine gore yaslar. */
  constrain(start, end, shift) {
    return shift ? snapAngleInView(this.editor.view, start, end) : end;
  }

  /** Cizgiyi secili kalinlikta yazar. */
  rasterize(recorder, start, end) {
    const { width, value } = this.editor.settings;
    drawLine(recorder, start[0], start[1], end[0], end[1], width, value);
    return { tool: 'line', value, width, points: [start, end] };
  }

  /** Cizgi onizlemesi ve uzunlugu. */
  drawOverlay(ctx, view) {
    if (!this.start) {
      return;
    }
    const a = cellCenter(view, this.start);
    const b = cellCenter(view, this.end);
    ctx.lineCap = 'round';
    ctx.strokeStyle = previewFill(this.editor.settings.value);
    ctx.lineWidth = Math.max(1, this.editor.settings.width * view.scale);
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
    ctx.strokeStyle = ACCENT;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.lineCap = 'butt';
    const resolution = view.meta.resolution;
    const length = Math.hypot(this.end[0] - this.start[0], this.end[1] - this.start[1]) * resolution;
    drawLabel(ctx, b.x + 12, b.y - 12, `${length.toFixed(2)} m`);
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükleyerek çizgi çek. Shift: 45° yönlere kilitle. Kalınlık: [ ve ]';
  }
}

/**
 * Dikdortgen araci; dolu veya cerceve, Shift kare yapar.
 * Gorunum donuk degilse kenarlar hucre sinirlarina oturur (tamsayi yol). Donukse
 * dikdortgen ekran eksenlerine hizalanir ve haritaya egik bir dortgen olarak yazilir.
 */
export class RectTool extends DragShapeTool {
  /** Surekli koordinatli baslangic ve bitisi de tutar. */
  onDown(cell) {
    this.startPoint = { ...cell.point };
    this.endPoint = { ...cell.point };
    super.onDown(cell);
  }

  /** Bitisi gunceller; donuk gorunumde surekli koordinat kullanilir. */
  onMove(cell) {
    if (!this.start) {
      return;
    }
    this.endPoint = cell.shift
      ? snapSquareInView(this.editor.view, this.startPoint, cell.point)
      : { ...cell.point };
    super.onMove(cell);
  }

  /** Shift ile kareye cevirir (donuk olmayan gorunum). */
  constrain(start, end, shift) {
    return shift ? snapToSquare(start[0], start[1], end[0], end[1]) : end;
  }

  /** Donuk gorunumde koseleri, degilse null verir. */
  rotatedCorners() {
    const view = this.editor.view;
    return view.isRotated() ? viewAlignedCorners(view, this.startPoint, this.endPoint) : null;
  }

  /** Dikdortgeni ayara gore dolu veya cerceve olarak yazar. */
  rasterize(recorder, start, end) {
    const { width, value, filled } = this.editor.settings;
    const corners = this.rotatedCorners();
    if (corners) {
      if (filled) {
        fillPolygonContinuous(recorder, corners, value);
      } else {
        const cells = corners.map(([x, y]) => [Math.floor(x), Math.floor(y)]);
        strokePolygon(recorder, cells, width, value, true);
      }
      const rounded = corners.map(([x, y]) => [+x.toFixed(2), +y.toFixed(2)]);
      return { tool: 'rect', value, width, filled, corners: rounded };
    }
    if (filled) {
      fillRect(recorder, start[0], start[1], end[0], end[1], value);
    } else {
      strokeRect(recorder, start[0], start[1], end[0], end[1], width, value);
    }
    return { tool: 'rect', value, width, filled, points: [start, end] };
  }

  /** Onizlemenin ekran koselerini verir: hucre sinirli veya ekran hizali. */
  screenCorners(view) {
    const corners = this.rotatedCorners();
    if (corners) {
      return corners.map(([x, y]) => view.cellToScreen(x, y));
    }
    const left = Math.min(this.start[0], this.end[0]);
    const top = Math.min(this.start[1], this.end[1]);
    const right = Math.max(this.start[0], this.end[0]) + 1;
    const bottom = Math.max(this.start[1], this.end[1]) + 1;
    return [[left, top], [right, top], [right, bottom], [left, bottom]]
      .map(([x, y]) => view.cellToScreen(x, y));
  }

  /** Dikdortgen onizlemesi ve metre cinsinden olculeri. */
  drawOverlay(ctx, view) {
    if (!this.start) {
      return;
    }
    const corners = this.screenCorners(view);
    const { filled, value, width } = this.editor.settings;
    ctx.beginPath();
    corners.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
    ctx.closePath();
    if (filled) {
      ctx.fillStyle = previewFill(value);
      ctx.fill();
    } else {
      ctx.strokeStyle = previewFill(value);
      ctx.lineWidth = Math.max(1, width * view.scale);
      ctx.stroke();
    }
    ctx.strokeStyle = ACCENT;
    ctx.lineWidth = 1;
    ctx.stroke();
    const resolution = view.meta.resolution;
    const sideA = Math.hypot(corners[1].x - corners[0].x, corners[1].y - corners[0].y);
    const sideB = Math.hypot(corners[2].x - corners[1].x, corners[2].y - corners[1].y);
    const toMeters = (px) => ((px / view.scale) * resolution).toFixed(2);
    drawLabel(ctx, Math.max(...corners.map((p) => p.x)) + 8,
      Math.max(...corners.map((p) => p.y)) + 8, `${toMeters(sideA)} × ${toMeters(sideB)} m`);
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükleyerek dikdörtgen çiz. Shift: kare. X: dolu / çerçeve. Görünüm döndürülmüşse '
      + 'dikdörtgen ekrana hizalı çizilir (önce "Hizala" ile duvara hizala).';
  }
}

/** Tiklayarak kose eklenen cokgen araci. */
export class PolygonTool extends Tool {
  /** Bos kose listesiyle baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
    this.points = [];
    this.hover = null;
  }

  /** Kose ekler; ilk koseye tiklanirsa kapatir. */
  onDown(cell, event) {
    if (event.button === 2) {
      this.finish();
      return;
    }
    let point = [cell.x, cell.y];
    if (this.points.length >= 3 && this.isNearFirst(point)) {
      this.finish();
      return;
    }
    if (cell.shift && this.points.length > 0) {
      point = snapAngleInView(this.editor.view, this.points.at(-1), point);
    }
    this.points.push(point);
    this.editor.requestRender();
  }

  /** Imlec ilk koseye kapatma mesafesindeyse true. */
  isNearFirst(point) {
    const view = this.editor.view;
    const first = cellCenter(view, this.points[0]);
    const here = cellCenter(view, point);
    return Math.hypot(first.x - here.x, first.y - here.y) <= CLOSE_RADIUS_PX;
  }

  /** Onizleme icin imlec konumunu tutar. */
  onMove(cell) {
    this.hover = cell;
    if (this.points.length > 0) {
      this.editor.requestRender();
    }
  }

  /** Cift tiklama cokgeni kapatir. */
  onDoubleClick() {
    this.finish();
  }

  /** Enter kapatir, Esc iptal eder, Backspace son koseyi siler. */
  onKey(event) {
    if (this.points.length === 0) {
      return false;
    }
    if (event.key === 'Enter') {
      this.finish();
    } else if (event.key === 'Escape') {
      this.cancel();
    } else if (event.key === 'Backspace') {
      this.points.pop();
      this.editor.requestRender();
    } else {
      return false;
    }
    return true;
  }

  /** Cokgeni yazar; cift tiklamanin ekledigi tekrar eden koseleri ayiklar. */
  finish() {
    const points = this.points.filter((p, k, all) =>
      k === 0 || p[0] !== all[k - 1][0] || p[1] !== all[k - 1][1]);
    this.points = [];
    if (points.length < 2) {
      this.editor.requestRender();
      return;
    }
    const { width, value, filled } = this.editor.settings;
    const recorder = this.editor.beginEdit();
    if (filled && points.length >= 3) {
      fillPolygon(recorder, points, value);
    } else {
      strokePolygon(recorder, points, width, value, points.length >= 3);
    }
    this.editor.commit(recorder, { tool: 'polygon', value, width, filled, points });
  }

  /** Yarim cokgeni siler. */
  cancel() {
    this.points = [];
    this.editor.requestRender();
  }

  /** Koseleri, kenarlari ve imlece giden kenari cizer. */
  drawOverlay(ctx, view) {
    if (this.points.length === 0) {
      return;
    }
    const screen = this.points.map((p) => cellCenter(view, p));
    const hover = this.hover ? cellCenter(view, [this.hover.x, this.hover.y]) : null;
    ctx.beginPath();
    ctx.moveTo(screen[0].x, screen[0].y);
    for (const p of screen.slice(1)) {
      ctx.lineTo(p.x, p.y);
    }
    if (hover) {
      ctx.lineTo(hover.x, hover.y);
    }
    if (this.editor.settings.filled) {
      ctx.fillStyle = previewFill(this.editor.settings.value, 0.4);
      ctx.fill();
    }
    ctx.strokeStyle = ACCENT;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.fillStyle = ACCENT;
    for (const [k, p] of screen.entries()) {
      ctx.beginPath();
      ctx.arc(p.x, p.y, k === 0 ? 5 : 3, 0, 2 * Math.PI);
      ctx.fill();
    }
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Tıklayarak köşe ekle. Bitirmek için ilk köşeye tıkla, çift tıkla, sağ tıkla '
      + 'veya Enter’a bas. Backspace: son köşeyi sil. Esc: iptal. Shift: 45°.';
  }
}

/** Kova: tiklanan hucreyle ayni degerdeki bitisik bolgeyi doldurur. */
export class FillTool extends Tool {
  /** Kova kurar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
  }

  /** Tiklanan bolgeyi doldurur. */
  onDown(cell) {
    const recorder = this.editor.beginEdit();
    const value = this.editor.settings.value;
    floodFill(recorder, cell.x, cell.y, value);
    this.editor.commit(recorder, { tool: 'fill', value, points: [[cell.x, cell.y]] });
  }

  /** Ipucu. */
  hint() {
    return 'Tıkla: aynı değerdeki bitişik bölgeyi seçili değerle doldur. '
      + 'Dikkat: duvarda boşluk varsa dolgu taşabilir, Ctrl+Z ile geri al.';
  }
}

/**
 * Hizala: bir duvar boyunca iki noktaya tiklanir, gorunum o cizgi yatay veya dikey
 * olacak sekilde doner. Mevcut aciya en yakin cozum secilir. Harita degismez.
 */
export class AlignTool extends Tool {
  /** Bos durumla baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
    this.first = null;
    this.hover = null;
  }

  /** Ilk tiklama baslangici, ikincisi hizalamayi yapar. */
  onDown(cell) {
    if (!this.first) {
      this.first = { ...cell.point };
      return;
    }
    const second = { ...cell.point };
    const first = this.first;
    this.first = null;
    if (Math.hypot(second.x - first.x, second.y - first.y) < 1) {
      this.editor.requestRender();
      return;
    }
    this.align(first, second);
    this.editor.selectPreviousTool();
  }

  /** Gorunumu iki noktadan gecen cizgi ekranda yatay/dikey olacak sekilde dondurur. */
  align(first, second) {
    // Cizginin hucre cercevesindeki acisi phi ise ekranda yatay olmasi icin donus -phi
    // olmalidir; 90 derecenin her kati da cizgiyi eksene oturtur. Gorunumun mevcut
    // acisina en yakin aday secilir ki harita gereksiz ters donmesin.
    const view = this.editor.view;
    const quarter = Math.PI / 2;
    const candidate = -Math.atan2(second.y - first.y, second.x - first.x);
    const angle = candidate - Math.round((candidate - view.rotation) / quarter) * quarter;
    const mid = view.cellToScreen((first.x + second.x) / 2, (first.y + second.y) / 2);
    view.setRotation(angle, mid.x, mid.y);
  }

  /** Onizleme icin imleci tutar. */
  onMove(cell) {
    this.hover = { ...cell.point };
    if (this.first) {
      this.editor.requestRender();
    }
  }

  /** Esc iptal eder. */
  onKey(event) {
    if (event.key === 'Escape' && this.first) {
      this.cancel();
      return true;
    }
    return false;
  }

  /** Yarim hizalamayi iptal eder. */
  cancel() {
    this.first = null;
    this.editor.requestRender();
  }

  /** Ilk noktadan imlece kesikli cizgi cizer. */
  drawOverlay(ctx, view) {
    if (!this.first || !this.hover) {
      return;
    }
    const a = view.cellToScreen(this.first.x, this.first.y);
    const b = view.cellToScreen(this.hover.x, this.hover.y);
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = ACCENT;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = ACCENT;
    ctx.beginPath();
    ctx.arc(a.x, a.y, 4, 0, 2 * Math.PI);
    ctx.fill();
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Bir duvar veya koridor kenarı boyunca iki noktaya tıkla; görünüm o kenar yatay '
      + '(ya da dikey) olacak şekilde döner. Harita değişmez, yalnızca bakış açısı. '
      + 'Döndürme: , ve . (Shift ile 15°), sıfırla: 0';
  }
}

/** Onizleme olculeri icin kucuk etiket cizer. */
function drawLabel(ctx, x, y, text) {
  ctx.font = '12px system-ui, sans-serif';
  const width = ctx.measureText(text).width + 10;
  ctx.fillStyle = 'rgba(15, 20, 28, 0.85)';
  ctx.fillRect(x, y - 14, width, 20);
  ctx.fillStyle = '#e2e8f0';
  ctx.fillText(text, x + 5, y + 1);
}
