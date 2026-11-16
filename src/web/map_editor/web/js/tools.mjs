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
import { formatLength, parseLengthInput, parseSizeInput } from './measure.mjs';
import {
  drawLine, fillEllipse, fillPolygon, fillPolygonContinuous, fillRect, floodFill, snapToAngle, snapToSquare,
  stampDisc, strokePolygon, strokeRect,
} from './raster.mjs';
import { VALUE_COLORS } from './view.mjs';
import { hitTestZone, nearestEdge } from './zones.mjs';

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
export class Tool {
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
    return 'Sürükle: kaydır. Boşluk veya orta tuş her araçta kaydırır.';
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
      ? 'Sürükle: “Boş” yap. Boyut: ↑ ↓'
      : 'Sürükle: seçili değeri boya. Boyut: ↑ ↓';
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
    // Surukleme sirasinda klavyeden yazilan olcu ("1.25" veya "1.2x0.8" [m]); Enter uygular.
    this.typed = '';
  }

  /** Sekil baslar. */
  onDown(cell) {
    this.typed = '';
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
    this.typed = '';
    this.editor.requestRender();
  }

  /** Esc ile iptal. */
  onKey(event) {
    if (event.key === 'Escape' && this.start) {
      this.cancel();
      return true;
    }
    if (!this.start) {
      return false;
    }
    if (/^[0-9.,xX*]$/.test(event.key)) {
      this.typed += event.key === ',' ? '.' : event.key.toLowerCase();
      this.editor.requestRender();
      return true;
    }
    if (event.key === 'Backspace' && this.typed) {
      this.typed = this.typed.slice(0, -1);
      this.editor.requestRender();
      return true;
    }
    if (event.key === 'Enter' && this.typed) {
      this.applyTyped();
      return true;
    }
    return false;
  }

  /** Yazilan olcuyle bitis noktasini belirleyip sekli hemen yazar (fare hala basili olsa da). */
  applyTyped() {
    const end = this.typedEnd(this.typed);
    this.typed = '';
    if (!end) {
      this.editor.requestRender();
      return;
    }
    this.end = end;
    // Fare birakilinca ikinci kez islenmesin.
    this.editor.drawingButton = null;
    this.onUp();
  }

  /** Alt sinif: yazilan metinden bitis hucresini hesaplar; gecersizse null. */
  typedEnd() {
    return null;
  }

  /** Yazilan olcuyu imlecin yaninda gosterir. */
  drawTyped(ctx, x, y) {
    if (this.typed) {
      drawLabel(ctx, x, y, `yazılan: ${this.typed} m (Enter)`);
    }
  }
}

/** Duz cizgi araci; Shift 45 derecelik yonlere yaslar. */
export class LineTool extends DragShapeTool {
  /** Shift ile aciyi ekran eksenlerine gore yaslar. */
  constrain(start, end, shift) {
    return shift ? snapAngleInView(this.editor.view, start, end) : end;
  }

  /** Yazilan uzunluk [m]: mevcut yonde baslangictan o uzaklikta bitis hucresi. */
  typedEnd(text) {
    const length = parseLengthInput(text);
    if (length === null) {
      return null;
    }
    const cells = length / this.editor.view.meta.resolution;
    let dx = this.end[0] - this.start[0];
    let dy = this.end[1] - this.start[1];
    const norm = Math.hypot(dx, dy);
    if (norm === 0) {
      dx = 1;
      dy = 0;
    } else {
      dx /= norm;
      dy /= norm;
    }
    return [Math.round(this.start[0] + dx * cells), Math.round(this.start[1] + dy * cells)];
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
    const dx = this.end[0] - this.start[0];
    const dy = this.end[1] - this.start[1];
    // Hucre y ekseni asagi bakar; map cercevesindeki aci icin y ters cevrilir.
    const angle = (Math.atan2(-dy, dx) * 180) / Math.PI;
    drawLabel(ctx, b.x + 12, b.y - 12, `${formatLength(Math.hypot(dx, dy) * resolution)} · ${angle.toFixed(1)}°`);
    this.drawTyped(ctx, b.x + 12, b.y + 12);
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükle: çizgi. Shift: 45°. Kalınlık: ↑ ↓. Sürüklerken uzunluk yaz (örn. 1.25) ve Enter: tam ölçü.';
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

  /**
   * Yazilan "en x boy" [m] (tek sayi = kare): fare yonunun yarim duzlemlerinde, baslangic hucresi
   * dahil tam o olcude hucre sayisiyla bitis hucresini verir; surekli bitis noktasini da gunceller.
   */
  typedEnd(text) {
    const size = parseSizeInput(text);
    if (size === null) {
      return null;
    }
    const resolution = this.editor.view.meta.resolution;
    const view = this.editor.view;
    const d = view.toViewFrame(this.endPoint.x - this.startPoint.x, this.endPoint.y - this.startPoint.y);
    const sx = d.x < 0 ? -1 : 1;
    const sy = d.y < 0 ? -1 : 1;
    const widthCells = Math.max(1, Math.round(size.a / resolution));
    const heightCells = Math.max(1, Math.round(size.b / resolution));
    if (view.isRotated()) {
      const back = view.fromViewFrame(sx * widthCells, sy * heightCells);
      this.endPoint = { x: this.startPoint.x + back.x, y: this.startPoint.y + back.y };
      return [Math.floor(this.endPoint.x), Math.floor(this.endPoint.y)];
    }
    const end = [this.start[0] + sx * (widthCells - 1), this.start[1] + sy * (heightCells - 1)];
    this.endPoint = { x: end[0] + 0.5, y: end[1] + 0.5 };
    return end;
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
    const toMeters = (px) => formatLength((px / view.scale) * resolution);
    drawLabel(ctx, Math.max(...corners.map((p) => p.x)) + 8,
      Math.max(...corners.map((p) => p.y)) + 8, `${toMeters(sideA)} × ${toMeters(sideB)}`);
    this.drawTyped(ctx, Math.max(...corners.map((p) => p.x)) + 8, Math.max(...corners.map((p) => p.y)) + 30);
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükle: dikdörtgen. Shift: kare. C: dolu / çerçeve. Ekrana hizalı çizilir (önce A ile hizala). Sürüklerken "1.2x0.8" yaz ve Enter: tam ölçü [m].';
  }
}

/** Tiklayarak kose eklenen cokgen araci. */
/**
 * Elips araci: sinir dikdortgenini surukle; Shift daire yapar; C dolu / cerceve; sirasinda
 * "en x boy" [m] yazilip Enter ile tam olcu verilir. Elips ekran eksenlerine hizalidir; donuk
 * gorunumde haritaya egik yazilir.
 */
export class EllipseTool extends RectTool {
  /** Merkezi (hucre koordinati) ve yari eksenleri [hucre] sinir dikdortgeninden hesaplar. */
  geometry() {
    const view = this.editor.view;
    const a = view.toViewFrame(this.startPoint.x, this.startPoint.y);
    const b = view.toViewFrame(this.endPoint.x, this.endPoint.y);
    let radiusA = Math.abs(b.x - a.x) / 2;
    let radiusB = Math.abs(b.y - a.y) / 2;
    const center = view.fromViewFrame((a.x + b.x) / 2, (a.y + b.y) / 2);
    if (this.circle) {
      radiusA = radiusB = Math.max(radiusA, radiusB);
    }
    return { center, radiusA, radiusB };
  }

  /** Yazilan "en x boy" [m] elipsin tam eksen uzunluklaridir (surekli koordinatta, hucre yuvarlamasiz). */
  typedEnd(text) {
    const size = parseSizeInput(text);
    if (size === null) {
      return null;
    }
    const view = this.editor.view;
    const resolution = view.meta.resolution;
    const d = view.toViewFrame(this.endPoint.x - this.startPoint.x, this.endPoint.y - this.startPoint.y);
    const back = view.fromViewFrame((d.x < 0 ? -1 : 1) * (size.a / resolution), (d.y < 0 ? -1 : 1) * (size.b / resolution));
    this.circle = false;
    this.endPoint = { x: this.startPoint.x + back.x, y: this.startPoint.y + back.y };
    return [Math.floor(this.endPoint.x), Math.floor(this.endPoint.y)];
  }

  /** Surukleme: Shift daire yapar (ekran eksenlerinde esit yari eksen). */
  onMove(cell) {
    if (!this.start) {
      return;
    }
    this.circle = cell.shift;
    this.endPoint = { ...cell.point };
    this.end = [cell.x, cell.y];
    this.editor.requestRender();
  }

  /** Elipsi ayara gore dolu veya halka olarak yazar. */
  rasterize(recorder) {
    const { value, width, filled } = this.editor.settings;
    const { center, radiusA, radiusB } = this.geometry();
    const rotation = this.editor.view.rotation;
    if (radiusA < 0.5 || radiusB < 0.5) {
      return null;
    }
    fillEllipse(recorder, center.x, center.y, radiusA, radiusB, rotation, value, filled ? 0 : width);
    return {
      tool: 'ellipse', value, width, filled,
      center: [+center.x.toFixed(2), +center.y.toFixed(2)], radii: [+radiusA.toFixed(2), +radiusB.toFixed(2)],
      rotation: +rotation.toFixed(4),
    };
  }

  /** Elips onizlemesi ve eksen olculeri. */
  drawOverlay(ctx, view) {
    if (!this.start) {
      return;
    }
    const { center, radiusA, radiusB } = this.geometry();
    const screen = view.cellToScreen(center.x, center.y);
    ctx.beginPath();
    ctx.ellipse(screen.x, screen.y, Math.max(1, radiusA * view.scale), Math.max(1, radiusB * view.scale), 0, 0, 2 * Math.PI);
    if (this.editor.settings.filled) {
      ctx.fillStyle = previewFill(this.editor.settings.value);
      ctx.fill();
    }
    ctx.strokeStyle = ACCENT;
    ctx.lineWidth = 1;
    ctx.stroke();
    const resolution = view.meta.resolution;
    drawLabel(ctx, screen.x + radiusA * view.scale + 8, screen.y + radiusB * view.scale + 8,
      `${formatLength(2 * radiusA * resolution)} × ${formatLength(2 * radiusB * resolution)}`);
    this.drawTyped(ctx, screen.x + radiusA * view.scale + 8, screen.y + radiusB * view.scale + 30);
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükle: elips (sınır dikdörtgeni). Shift: daire. C: dolu / çerçeve. Sürüklerken "1.2x0.8" yaz ve Enter: tam ölçü [m].';
  }
}

/** Cokgen araci: tiklayarak kose koyar; ilk koseye tiklama, cift tik veya Enter ile kapanir. */
export class PolygonTool extends Tool {
  /** Bos kose listesiyle baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
    this.acceptsRightClick = true;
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
    // Son kenarin uzunlugu: imlece kadar olan parca (yoksa son iki kose arasi).
    const tail = hover ?? screen.at(-1);
    const previous = hover ? screen.at(-1) : screen.at(-2);
    if (previous) {
      const edgeCells = Math.hypot(tail.x - previous.x, tail.y - previous.y) / view.scale;
      drawLabel(ctx, tail.x + 12, tail.y - 12, formatLength(edgeCells * view.meta.resolution));
    }
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Tık: köşe. Bitir: ilk köşe, çift tık, sağ tık veya Enter. Backspace: geri. Esc: iptal. Shift: 45°.';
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
    return 'Tık: bitişik aynı değerli alanı doldur. Duvarda boşluk varsa taşar (Ctrl+Z).';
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
    return 'Duvar kenarında iki noktaya tık: görünüm o kenar yatay olacak şekilde döner. Harita değişmez. ← →: döndür, 0: sıfırla.';
  }
}

/** Onizleme olculeri icin kucuk etiket cizer. */
export function drawLabel(ctx, x, y, text) {
  ctx.font = '12px system-ui, sans-serif';
  const width = ctx.measureText(text).width + 10;
  ctx.fillStyle = 'rgba(15, 20, 28, 0.85)';
  ctx.fillRect(x, y - 14, width, 20);
  ctx.fillStyle = '#e2e8f0';
  ctx.fillText(text, x + 5, y + 1);
}

// ---- Bolge araclari ------------------------------------------------------------------
//
// Bolge araclari izgarayi degistirmez; editor uzerinden bolge belgesini degistirir:
//   editor.zones, editor.activeZoneLayer(), editor.addZone(polygonMeters),
//   editor.updateZone(ref, polygonMeters, action), editor.deleteZone(ref),
//   editor.selectedZone, editor.selectZone(ref), editor.setDraggedZone(ref | null).
// Koseler map cercevesinde metredir; ekrana view.worldToCell + cellToScreen ile cevrilir.

/** Secim tutamaci yakalama yaricapi [ekran pikseli]. */
const HANDLE_RADIUS_PX = 8;
/** Kenara cift tiklayarak kose ekleme yakalama mesafesi [ekran pikseli]. */
const EDGE_PICK_PX = 8;

/** Surekli hucre noktasini map cercevesinde [x, y] metreye cevirir. */
function cellPointToWorld(view, point) {
  const world = view.cellToWorld(point.x, point.y);
  return [world.x, world.y];
}

/** map cercevesindeki [x, y] metre noktasinin ekran konumunu verir. */
function worldToScreen(view, [x, y]) {
  const cell = view.worldToCell(x, y);
  return view.cellToScreen(cell.x, cell.y);
}

/** Bolge cizim araclarinin ortak tabani: aktif katman yoksa uyarir. */
class ZoneDrawTool extends Tool {
  /** Arac imlecini ayarlar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
  }

  /** Aktif katmani verir; yoksa kullaniciyi uyarir ve null dondurur. */
  requireLayer() {
    return this.editor.activeZoneLayer({ warn: true });
  }
}

/** Tiklayarak kose eklenen bolge cokgeni. */
export class ZonePolygonTool extends ZoneDrawTool {
  /** Bos kose listesiyle baslar. */
  constructor(editor) {
    super(editor);
    this.points = [];
    this.hover = null;
  }

  /** Kose ekler; ilk koseye tiklama veya sag tik bitirir. */
  onDown(cell, event) {
    if (this.points.length === 0 && !this.requireLayer()) {
      return;
    }
    if (event.button === 2) {
      this.finish();
      return;
    }
    let point = { ...cell.point };
    if (this.points.length >= 3 && this.isNearFirst(point)) {
      this.finish();
      return;
    }
    if (cell.shift && this.points.length > 0) {
      point = snapPointInView(this.editor.view, this.points.at(-1), point);
    }
    this.points.push(point);
    this.editor.requestRender();
  }

  /** Imlec ilk koseye yakinsa true. */
  isNearFirst(point) {
    const view = this.editor.view;
    const first = view.cellToScreen(this.points[0].x, this.points[0].y);
    const here = view.cellToScreen(point.x, point.y);
    return Math.hypot(first.x - here.x, first.y - here.y) <= CLOSE_RADIUS_PX;
  }

  /** Onizleme icin imleci tutar. */
  onMove(cell) {
    this.hover = { ...cell.point };
    if (this.points.length > 0) {
      this.editor.requestRender();
    }
  }

  /** Cift tiklama bitirir. */
  onDoubleClick() {
    this.finish();
  }

  /** Enter bitirir, Esc iptal eder, Backspace son koseyi siler. */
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

  /** Cokgeni aktif katmana bolge olarak ekler; cift tiklamanin tekrar koselerini ayiklar. */
  finish() {
    const view = this.editor.view;
    const points = this.points.filter((p, k, all) => k === 0
      || Math.hypot(p.x - all[k - 1].x, p.y - all[k - 1].y) > 0.25);
    this.points = [];
    this.editor.requestRender();
    if (points.length < 3) {
      return;
    }
    this.editor.addZone(points.map((p) => cellPointToWorld(view, p)));
  }

  /** Yarim cokgeni siler. */
  cancel() {
    this.points = [];
    this.editor.requestRender();
  }

  /** Koseleri ve imlece giden kenari katman renginde cizer. */
  drawOverlay(ctx, view) {
    if (this.points.length === 0) {
      return false;
    }
    const layer = this.editor.activeZoneLayer();
    const color = layer ? layer.color : ACCENT;
    const screen = this.points.map((p) => view.cellToScreen(p.x, p.y));
    if (this.hover) {
      screen.push(view.cellToScreen(this.hover.x, this.hover.y));
    }
    ctx.beginPath();
    screen.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
    ctx.globalAlpha = 0.25;
    ctx.fillStyle = color;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.fillStyle = color;
    for (const [k, p] of screen.slice(0, this.points.length).entries()) {
      ctx.beginPath();
      ctx.arc(p.x, p.y, k === 0 ? 5 : 3.5, 0, 2 * Math.PI);
      ctx.fill();
    }
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Tık: köşe. Bitir: ilk köşe, çift tık, sağ tık veya Enter. Backspace: geri. Esc: iptal. Shift: 45°.';
  }
}

/** Surukleyerek ekrana hizali dikdortgen bolge cizer; Shift kare yapar. */
export class ZoneRectTool extends ZoneDrawTool {
  /** Bos durumla baslar. */
  constructor(editor) {
    super(editor);
    this.start = null;
    this.end = null;
  }

  /** Dikdortgen baslar. */
  onDown(cell) {
    if (!this.requireLayer()) {
      return;
    }
    this.start = { ...cell.point };
    this.end = { ...cell.point };
  }

  /** Bitis kosesini gunceller. */
  onMove(cell) {
    if (!this.start) {
      return;
    }
    this.end = cell.shift
      ? snapSquareInView(this.editor.view, this.start, cell.point)
      : { ...cell.point };
    this.editor.requestRender();
  }

  /** Dikdortgeni aktif katmana ekler; cok kucukse yok sayar. */
  onUp() {
    if (!this.start) {
      return;
    }
    const view = this.editor.view;
    const corners = viewAlignedCorners(view, this.start, this.end);
    this.start = null;
    this.end = null;
    this.editor.requestRender();
    const a = view.cellToScreen(...corners[0]);
    const c = view.cellToScreen(...corners[2]);
    if (Math.abs(a.x - c.x) < 3 || Math.abs(a.y - c.y) < 3) {
      return;
    }
    this.editor.addZone(corners.map(([x, y]) => cellPointToWorld(view, { x, y })));
  }

  /** Yarim dikdortgeni iptal eder. */
  cancel() {
    this.start = null;
    this.end = null;
    this.editor.requestRender();
  }

  /** Esc iptal eder. */
  onKey(event) {
    if (event.key === 'Escape' && this.start) {
      this.cancel();
      return true;
    }
    return false;
  }

  /** Dikdortgen onizlemesi ve olculeri. */
  drawOverlay(ctx, view) {
    if (!this.start) {
      return false;
    }
    const layer = this.editor.activeZoneLayer();
    const corners = viewAlignedCorners(view, this.start, this.end);
    const polygon = corners.map(([x, y]) => cellPointToWorld(view, { x, y }));
    view.drawZone(ctx, polygon, layer ? layer.color : ACCENT, { width: 2 });
    const screen = corners.map(([x, y]) => view.cellToScreen(x, y));
    const resolution = view.meta.resolution;
    const side = (p, q) => ((Math.hypot(q.x - p.x, q.y - p.y) / view.scale) * resolution).toFixed(2);
    drawLabel(ctx, Math.max(...screen.map((p) => p.x)) + 8, Math.max(...screen.map((p) => p.y)) + 8,
      `${side(screen[0], screen[1])} × ${side(screen[1], screen[2])} m`);
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükle: dikdörtgen bölge. Shift: kare.';
  }
}

/**
 * Secim araci: bolge secer, koselerini veya tamamini surukler, kose ekler/siler.
 * Surukleme sirasinda bolge belgesi degismez; onizleme ciziliyor, birakinca tek bir
 * geri alinabilir islem olarak yazilir.
 */
export class SelectTool extends Tool {
  /** Bos secim durumuyla baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'default';
    this.acceptsRightClick = true;
    this.drag = null;
  }

  /** Secili bolgenin koselerinin ekran konumlari. */
  selectedScreenPoints() {
    const zone = this.editor.selectedZoneObject();
    return zone ? zone.polygon.map((p) => worldToScreen(this.editor.view, p)) : [];
  }

  /** Ekran noktasina yakin kosenin indeksini verir; yoksa -1. */
  vertexAt(screenX, screenY) {
    const points = this.selectedScreenPoints();
    for (let k = points.length - 1; k >= 0; k--) {
      if (Math.hypot(points[k].x - screenX, points[k].y - screenY) <= HANDLE_RADIUS_PX) {
        return k;
      }
    }
    return -1;
  }

  /** Kose tutar, bolge secer/tasir veya secimi kaldirir; sag tik kose siler. */
  onDown(cell, event) {
    const editor = this.editor;
    const world = cellPointToWorld(editor.view, cell.point);
    const vertex = this.vertexAt(event.screenX, event.screenY);
    if (event.button === 2) {
      if (vertex >= 0) {
        this.removeVertex(vertex);
      }
      return;
    }
    const selected = editor.selectedZoneObject();
    if (vertex >= 0) {
      this.drag = { mode: 'vertex', index: vertex, start: world, polygon: selected.polygon, moved: false };
      return;
    }
    const hit = hitTestZone(editor.visibleZones(), world);
    if (!hit) {
      editor.selectZone(null);
      return;
    }
    editor.selectZone(hit);
    this.drag = {
      mode: 'move', start: world, polygon: editor.selectedZoneObject().polygon, moved: false,
    };
  }

  /** Surukleme onizlemesini gunceller; suruklemiyorsa imleci uygun simgeye cevirir. */
  onMove(cell, event) {
    const editor = this.editor;
    if (!this.drag) {
      this.updateHoverCursor(cell, event);
      return;
    }
    const world = cellPointToWorld(editor.view, cell.point);
    const dx = world[0] - this.drag.start[0];
    const dy = world[1] - this.drag.start[1];
    if (!this.drag.moved) {
      this.drag.moved = true;
      editor.setDraggedZone(editor.selectedZone);
    }
    if (this.drag.mode === 'vertex') {
      this.drag.preview = this.drag.polygon.map((p, k) => (k === this.drag.index ? world : p));
    } else {
      this.drag.preview = this.drag.polygon.map(([x, y]) => [x + dx, y + dy]);
    }
    editor.requestRender();
  }

  /** Imlec kose uzerindeyse arti, bolge icindeyse tasima simgesi gosterir. */
  updateHoverCursor(cell, event) {
    let cursor = 'default';
    if (this.vertexAt(event.screenX, event.screenY) >= 0) {
      cursor = 'crosshair';
    } else if (hitTestZone(this.editor.visibleZones(),
      cellPointToWorld(this.editor.view, cell.point))) {
      cursor = 'move';
    }
    if (cursor !== this.cursor) {
      this.cursor = cursor;
      this.editor.updateCursor();
    }
  }

  /** Suruklemeyi tek islem olarak yazar. */
  onUp() {
    const drag = this.drag;
    this.drag = null;
    if (!drag || !drag.moved) {
      return;
    }
    const editor = this.editor;
    editor.setDraggedZone(null);
    editor.updateZone(editor.selectedZone, drag.preview,
      drag.mode === 'vertex' ? 'zone-vertex' : 'zone-move');
  }

  /** Secili bolgenin kenarina cift tiklama o noktaya kose ekler. */
  onDoubleClick(cell, event) {
    const zone = this.editor.selectedZoneObject();
    if (!zone || !event) {
      return;
    }
    const points = this.selectedScreenPoints().map((p) => [p.x, p.y]);
    const edge = nearestEdge([event.screenX, event.screenY], points);
    if (edge.distance > EDGE_PICK_PX) {
      return;
    }
    const a = zone.polygon[edge.index];
    const b = zone.polygon[(edge.index + 1) % zone.polygon.length];
    const inserted = [a[0] + (b[0] - a[0]) * edge.t, a[1] + (b[1] - a[1]) * edge.t];
    const polygon = [...zone.polygon];
    polygon.splice(edge.index + 1, 0, inserted);
    this.editor.updateZone(this.editor.selectedZone, polygon, 'zone-add-vertex');
  }

  /** Koseyi siler; ucgenden kucuk bolge birakmaz. */
  removeVertex(index) {
    const zone = this.editor.selectedZoneObject();
    if (!zone || zone.polygon.length <= 3) {
      return;
    }
    const polygon = zone.polygon.filter((_, k) => k !== index);
    this.editor.updateZone(this.editor.selectedZone, polygon, 'zone-remove-vertex');
  }

  /** Delete/Backspace secili bolgeyi siler, Esc secimi kaldirir. */
  onKey(event) {
    if (!this.editor.selectedZone) {
      return false;
    }
    if (event.key === 'Delete' || event.key === 'Backspace') {
      this.editor.deleteZone(this.editor.selectedZone);
      return true;
    }
    if (event.key === 'Escape') {
      this.cancel();
      this.editor.selectZone(null);
      return true;
    }
    return false;
  }

  /** Yarim suruklemeyi iptal eder. */
  cancel() {
    if (this.drag && this.drag.moved) {
      this.editor.setDraggedZone(null);
    }
    this.drag = null;
    this.editor.requestRender();
  }

  /** Secili bolgeyi (surukleniyorsa yeni haliyle) vurgular ve kose tutamaclarini cizer. */
  drawOverlay(ctx, view) {
    const editor = this.editor;
    const zone = editor.selectedZoneObject();
    if (!zone) {
      return false;
    }
    const layer = editor.selectedLayerObject();
    const polygon = this.drag && this.drag.preview ? this.drag.preview : zone.polygon;
    view.drawZone(ctx, polygon, layer.color, { width: 2.5, label: zone.name || layer.name });
    view.drawZone(ctx, polygon, '#ffffff', { width: 1, dash: [5, 4] });
    for (const point of polygon) {
      const p = worldToScreen(view, point);
      ctx.fillStyle = '#ffffff';
      ctx.strokeStyle = layer.color;
      ctx.lineWidth = 2;
      ctx.fillRect(p.x - 4, p.y - 4, 8, 8);
      ctx.strokeRect(p.x - 4, p.y - 4, 8, 8);
    }
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Tık: seç. İçinden sürükle: taşı. Köşeyi sürükle: şekil. Kenara çift tık: köşe ekle. Köşeye sağ tık: sil. Delete: bölgeyi sil.';
  }
}

/** Surekli noktayi ekranda en yakin 45 derecelik yone yaslar. */
function snapPointInView(view, start, end) {
  const d = view.toViewFrame(end.x - start.x, end.y - start.y);
  const step = Math.PI / 4;
  const angle = Math.round(Math.atan2(d.y, d.x) / step) * step;
  const length = Math.hypot(d.x, d.y);
  const back = view.fromViewFrame(Math.cos(angle) * length, Math.sin(angle) * length);
  return { x: start.x + back.x, y: start.y + back.y };
}
