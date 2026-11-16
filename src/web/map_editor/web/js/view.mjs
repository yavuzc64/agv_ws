// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Haritayi gosterir: kamera (yakinlastirma, kaydirma, dondurme), hucre renkleri, ince
 * izgara, harita siniri, map cercevesi orijin eksenleri ve arac onizlemeleri.
 *
 * Kamera donusumu: ekran = offset + R(rotation) * (hucre * scale).
 *   scale [ekran pikseli/hucre], rotation [rad, ekranda saat yonu pozitif],
 *   offset hucre (0,0) kosesinin ekran konumu [CSS pikseli]. Hucre y ekseni asagi bakar.
 * Dondurme yalnizca gorunumdur; harita pikselleri ve map cercevesi degismez.
 *
 * Katmanlar ve neden: hicbir islem her karede ekran boyutunda bir canvas boyamaz.
 * Donanim hizlandirmasi olmayan tarayicilarda tam ekran canvas'i her karede boyamak
 * silgiyi kare hizini sifira yaklastiracak kadar yavaslatiyordu.
 *   1. Harita parcalari (tile): her biri kendi canvas'i, hepsi tek bir kapta. Kamera
 *      degisince yalnizca kabin CSS donusumu degisir (yeniden boyama yok); duzenleme
 *      yalnizca dokundugu parcalari gunceller.
 *   2. Izgara/sinir/eksen canvas'i: yalnizca kamera degisince cizilir.
 *   3. Bolge canvas'i: yalnizca kamera veya bolgeler degisince cizilir; surukleme
 *      sirasinda tasinan bolge bu katmandan cikarilip onizlemede cizilir.
 *   4. Onizleme canvas'i: yalnizca arac istediginde cizilir.
 *   5. Firca imleci: CSS ile tasinan bir HTML ogesi; imlec hareketi hicbir sey boyamaz.
 */

import { buildPalette, TileLayer, VALUE_COLORS } from './tile_layer.mjs';
import { cellToWorldPoint, multiplyCssMatrices, toCssMatrix, worldToCellPoint } from './transform2d.mjs';

export { VALUE_COLORS };

/** Izgara cizgilerinin gorunmeye basladigi yakinlik [piksel/hucre]. */
const GRID_LINE_MIN_SCALE = 10;
/** En uzak ve en yakin yakinlik [piksel/hucre]. */
const MIN_SCALE = 0.05;
const MAX_SCALE = 80;
/** Sigdirma sirasinda kenarlarda birakilan bosluk [piksel]. */
const FIT_MARGIN_PX = 24;
/** Orijin eksen okunun uzunlugu [m]. */
const AXIS_LENGTH_M = 1.0;
/** Uzak goruntude eksen okunun kaybolmamasi icin en kisa boyu [piksel]. */
const AXIS_MIN_LENGTH_PX = 18;
/** Bolge dolgusunun saydamligi (0-1). */
const ZONE_FILL_ALPHA = 0.28;
/** Bolge adinin yazilacagi en kucuk ekran boyu [piksel]. */
const ZONE_LABEL_MIN_PX = 60;
/** Bu acidan kucuk dondurme sifir sayilir [rad]; tamsayi hucre yolu kullanilir. */
export const ROTATION_EPSILON_RAD = 1e-6;

/** Aciyi (-pi, pi] araligina getirir. */
export function normalizeAngle(angle) {
  let result = angle % (2 * Math.PI);
  if (result <= -Math.PI) result += 2 * Math.PI;
  if (result > Math.PI) result -= 2 * Math.PI;
  return result;
}

/** Harita katmanlari ve kamerasi. */
export class MapView {
  /**
   * Gorunumu sahne ogelerine baglar.
   *
   * surface: isaretci olaylarini alan, sahneyi kaplayan oge (boyut buradan okunur).
   * layer: parca canvas'larinin kabi. extraLayers: ayni kamera donusumunu alan ek kaplar (analiz). gridCanvas: izgara/sinir/eksen. overlayCanvas:
   * sekil onizlemeleri. cursorElement: firca imleci.
   */
  constructor({ surface, layer, refContainer, gridCanvas, zonesCanvas, overlayCanvas, cursorElement, extraLayers = [] }) {
    this.surface = surface;
    this.layer = layer;
    this.extraLayers = extraLayers;
    this.gridCanvas = gridCanvas;
    this.gridCtx = gridCanvas.getContext('2d');
    this.zonesCanvas = zonesCanvas;
    this.zonesCtx = zonesCanvas.getContext('2d');
    this.zonesSource = null;
    this.zonesDirty = true;
    this.overlayCanvas = overlayCanvas;
    this.overlayCtx = overlayCanvas.getContext('2d');
    this.cursorElement = cursorElement;
    this.mapLayer = new TileLayer(layer, buildPalette());
    // Ustte yari saydam gosterilen referans (baska kat) veya fark katmani.
    this.refLayer = new TileLayer(refContainer, buildPalette());
    this.grid = null;
    this.meta = null;
    this.cameraDirty = true;
    this.overlayDirty = false;
    this.overlayHasContent = false;
    this.stats = { frames: 0, paintMs: 0, cameraUpdates: 0, overlayDraws: 0 };
    this.scale = 1;
    this.rotation = 0;
    this.offsetX = 0;
    this.offsetY = 0;
    this.drawOverlay = null;
    this.frameQueued = false;
    this.onCameraChange = null;
    new ResizeObserver(() => this.resize()).observe(surface);
    this.resize();
  }

  /** Yeni haritayi yukler, parcalari olusturup boyar ve ekrana sigdirir; donus korunur. */
  setMap(grid, meta) {
    this.grid = grid;
    this.meta = meta;
    this.mapLayer.setGrid(grid);
    this.fit();
  }

  /**
   * Hucre dikdortgenini (dahil) yeniden renklendirilmek uzere isaretler.
   * Asil boyama bir sonraki karede bir kez yapilir; bir karede gelen cok sayida
   * hareket tek bir guncellemeye iner.
   */
  updateRegion(bounds) {
    if (!bounds || !this.grid) {
      return;
    }
    this.mapLayer.markDirty(bounds);
    this.scheduleFrame();
  }

  /** Cizim canvas'larinin fiziksel boyutunu sahne boyutu ve ekran yogunluguna gore ayarlar. */
  resize() {
    const ratio = window.devicePixelRatio || 1;
    this.updateCanvasRect();
    for (const canvas of [this.gridCanvas, this.zonesCanvas, this.overlayCanvas]) {
      canvas.width = Math.max(1, Math.round(this.canvasRect.width * ratio));
      canvas.height = Math.max(1, Math.round(this.canvasRect.height * ratio));
    }
    this.overlayHasContent = true;
    this.cameraDirty = true;
    this.scheduleFrame();
  }

  /**
   * Sahnenin sayfadaki yerini onbellege alir. Her isaretci olayinda
   * getBoundingClientRect okumak, araya giren DOM yazimlari yuzunden tarayiciyi her
   * olayda zorunlu sayfa duzeni hesabina sokuyordu.
   */
  updateCanvasRect() {
    const rect = this.surface.getBoundingClientRect();
    this.canvasRect = { left: rect.left, top: rect.top, width: rect.width, height: rect.height };
  }

  /** CSS piksel cinsinden sahne boyutu. */
  viewportSize() {
    return { width: this.canvasRect.width, height: this.canvasRect.height };
  }

  /** Vektoru hucre cercevesinden gorunum cercevesine (ekran eksenleri, olceksiz) dondurur. */
  toViewFrame(x, y) {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    return { x: c * x - s * y, y: s * x + c * y };
  }

  /** Vektoru gorunum cercevesinden hucre cercevesine dondurur. */
  fromViewFrame(x, y) {
    const c = Math.cos(this.rotation);
    const s = Math.sin(this.rotation);
    return { x: c * x + s * y, y: -s * x + c * y };
  }

  /** Gorunum donukse true. */
  isRotated() {
    return Math.abs(this.rotation) > ROTATION_EPSILON_RAD;
  }

  /** Haritanin tamamini mevcut aciyla ekrana ortalayarak sigdirir. */
  fit() {
    if (!this.grid) {
      return;
    }
    const { width, height } = this.viewportSize();
    const corners = [[0, 0], [this.grid.width, 0], [this.grid.width, this.grid.height],
      [0, this.grid.height]].map(([x, y]) => this.toViewFrame(x, y));
    const spanX = Math.max(...corners.map((p) => p.x)) - Math.min(...corners.map((p) => p.x));
    const spanY = Math.max(...corners.map((p) => p.y)) - Math.min(...corners.map((p) => p.y));
    this.scale = clamp(Math.min((width - 2 * FIT_MARGIN_PX) / spanX,
      (height - 2 * FIT_MARGIN_PX) / spanY), MIN_SCALE, MAX_SCALE);
    this.placeCell(this.grid.width / 2, this.grid.height / 2, width / 2, height / 2);
  }

  /** Kamerayi, verilen hucre noktasi verilen ekran noktasina dusecek sekilde kaydirir. */
  placeCell(cellX, cellY, screenX, screenY) {
    const v = this.toViewFrame(cellX * this.scale, cellY * this.scale);
    this.offsetX = screenX - v.x;
    this.offsetY = screenY - v.y;
    this.cameraChanged();
  }

  /** Ekran noktasini sabit tutarak yakinlastirir. */
  zoomAt(screenX, screenY, factor) {
    const cell = this.screenToCell(screenX, screenY);
    this.scale = clamp(this.scale * factor, MIN_SCALE, MAX_SCALE);
    this.placeCell(cell.x, cell.y, screenX, screenY);
  }

  /** Gorunumu verilen aciya (rad) dondurur; ekran merkezi veya verilen nokta sabit kalir. */
  setRotation(angle, pivotX = null, pivotY = null) {
    const { width, height } = this.viewportSize();
    const px = pivotX ?? width / 2;
    const py = pivotY ?? height / 2;
    const cell = this.screenToCell(px, py);
    this.rotation = normalizeAngle(angle);
    this.placeCell(cell.x, cell.y, px, py);
  }

  /** Gorunumu ekran pikseli cinsinden kaydirir. */
  panBy(dx, dy) {
    this.offsetX += dx;
    this.offsetY += dy;
    this.cameraChanged();
  }

  /** Kamera degisince katman donusumunu ve izgarayi yeniler, dinleyiciye haber verir. */
  cameraChanged() {
    this.cameraDirty = true;
    this.scheduleFrame();
    if (this.onCameraChange) {
      this.onCameraChange();
    }
  }

  /** Ekran noktasini surekli hucre koordinatina cevirir (y asagi). */
  screenToCell(screenX, screenY) {
    const v = this.fromViewFrame(screenX - this.offsetX, screenY - this.offsetY);
    return { x: v.x / this.scale, y: v.y / this.scale };
  }

  /** Surekli hucre koordinatini ekran noktasina cevirir. */
  cellToScreen(cellX, cellY) {
    const v = this.toViewFrame(cellX * this.scale, cellY * this.scale);
    return { x: this.offsetX + v.x, y: this.offsetY + v.y };
  }

  /** Surekli hucre koordinatini map cercevesinde metreye cevirir (origin yaw 0 varsayilir). */
  cellToWorld(cellX, cellY) {
    return cellToWorldPoint(this.meta, this.grid.height, cellX, cellY);
  }

  /** map cercevesindeki metre noktasini surekli hucre koordinatina cevirir. */
  worldToCell(worldX, worldY) {
    return worldToCellPoint(this.meta, this.grid.height, worldX, worldY);
  }

  /** Firca imlecini ekran noktasina verilen capta ve renkte yerlestirir; hicbir sey boyanmaz. */
  placeBrushCursor(screenX, screenY, diameterPx, fill) {
    const style = this.cursorElement.style;
    const size = Math.max(4, diameterPx);
    style.width = `${size}px`;
    style.height = `${size}px`;
    style.background = fill;
    style.transform = `translate(${screenX - size / 2}px, ${screenY - size / 2}px)`;
    this.cursorElement.hidden = false;
  }

  /** Firca imlecini gizler. */
  hideBrushCursor() {
    this.cursorElement.hidden = true;
  }

  /** Bolge katmaninin bir sonraki karede yeniden cizilmesini ister. */
  requestZonesRender() {
    this.zonesDirty = true;
    this.scheduleFrame();
  }

  /** Onizleme katmaninin bir sonraki karede yeniden cizilmesini ister. */
  requestRender() {
    this.overlayDirty = true;
    this.scheduleFrame();
  }

  /** Bir sonraki animasyon karesinde bekleyen isleri yapar; ayni karedeki istekler birlesir. */
  scheduleFrame() {
    if (this.frameQueued) {
      return;
    }
    this.frameQueued = true;
    requestAnimationFrame(() => {
      this.frameQueued = false;
      this.render();
    });
  }

  /** Bekleyen parca boyamasini, kamera guncellemesini ve onizlemeyi yapar. */
  render() {
    this.stats.frames += 1;
    if (!this.grid) {
      return;
    }
    this.stats.paintMs += this.mapLayer.flush() + this.refLayer.flush();
    if (this.cameraDirty) {
      this.cameraDirty = false;
      this.stats.cameraUpdates += 1;
      this.applyLayerTransform();
      this.drawGridLayer();
      this.zonesDirty = true;
      this.overlayDirty = true;
    }
    if (this.zonesDirty) {
      this.zonesDirty = false;
      this.drawZonesLayer();
    }
    if (this.overlayDirty) {
      this.overlayDirty = false;
      this.drawOverlayLayer();
    }
  }

  /** Parca kabina kamera donusumunu CSS matrisi olarak uygular. */
  /** Referans/fark katmanini gosterir: izgara, palet ve hucre cercevesindeki konum (pose). */
  setReference(grid, palette, pose) {
    this.refLayer.palette = palette;
    this.refLayer.pose = { ...pose };
    this.refLayer.setGrid(grid);
    this.cameraDirty = true;
    this.scheduleFrame();
  }

  /** Referans katmaninin konumunu degistirir (izgara ayni kalir). */
  setReferencePose(pose) {
    this.refLayer.pose = { ...pose };
    this.cameraDirty = true;
    this.scheduleFrame();
  }

  /** Referans/fark katmanini kaldirir. */
  clearReference() {
    this.refLayer.grid = null;
    this.refLayer.tiles = [];
    this.refLayer.pendingBounds = null;
    this.refLayer.container.replaceChildren();
  }

  /** Kamera donusumunun CSS matrisi [a, b, c, d, e, f]: hucre koordinati -> ekran (CSS pikseli). */
  cameraMatrix() {
    const c = Math.cos(this.rotation) * this.scale;
    const s = Math.sin(this.rotation) * this.scale;
    return [c, s, -s, c, this.offsetX, this.offsetY];
  }

  /** Parca kabina kamera donusumunu CSS matrisi olarak uygular. */
  applyLayerTransform() {
    const camera = this.cameraMatrix();
    // Katman konumu hucre cercevesinde once uygulanir, sonra kamera (referans katman icin).
    this.mapLayer.setTransform(multiplyCssMatrices(camera, toCssMatrix(this.mapLayer.pose)));
    if (this.refLayer.grid) {
      this.refLayer.setTransform(multiplyCssMatrices(camera, toCssMatrix(this.refLayer.pose)));
    }
    const transform = `matrix(${camera.join(', ')})`;
    for (const extra of this.extraLayers) {
      extra.style.transform = transform;
    }
  }



  /** Kamera donusumunu (piksel orani dahil) baglama uygular. */
  applyCameraTransform(ctx) {
    const ratio = window.devicePixelRatio || 1;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.translate(this.offsetX, this.offsetY);
    ctx.rotate(this.rotation);
    ctx.scale(this.scale, this.scale);
  }

  /** Izgara cizgilerini, harita sinirini ve orijin eksenlerini cizer. */
  drawGridLayer() {
    const ctx = this.gridCtx;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, this.gridCanvas.width, this.gridCanvas.height);
    this.applyCameraTransform(ctx);
    if (this.scale >= GRID_LINE_MIN_SCALE) {
      this.drawGridLines(ctx, this.visibleCellBounds());
    }
    ctx.strokeStyle = 'rgba(120, 160, 255, 0.55)';
    ctx.lineWidth = 1 / this.scale;
    ctx.strokeRect(0, 0, this.grid.width, this.grid.height);
    const ratio = window.devicePixelRatio || 1;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    this.drawOriginAxes(ctx);
  }

  /** Gorunur katmanlardaki bolgeleri cizer; surukleme sirasinda tasinan bolgeyi atlar. */
  drawZonesLayer() {
    const ctx = this.zonesCtx;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, this.zonesCanvas.width, this.zonesCanvas.height);
    const source = this.zonesSource ? this.zonesSource() : null;
    if (!source || !this.meta) {
      return;
    }
    const ratio = window.devicePixelRatio || 1;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    for (const layer of source.zones.layers) {
      if (layer.visible === false) {
        continue;
      }
      const dimmed = Boolean(source.activeLayerId) && layer.id !== source.activeLayerId;
      for (const zone of layer.zones) {
        const hidden = source.hidden && source.hidden.layerId === layer.id
          && source.hidden.zoneId === zone.id;
        if (!hidden) {
          this.drawZone(ctx, zone.polygon, layer.color, { dimmed, label: zone.name || layer.name });
        }
      }
    }
  }

  /** Tek bir bolgeyi (metre koseleriyle) verilen renkte doldurur, kenarlar ve adini yazar. */
  drawZone(ctx, polygon, color, { dimmed = false, label = '', width = 1.5, dash = null } = {}) {
    const points = polygon.map(([x, y]) => {
      const cell = this.worldToCell(x, y);
      return this.cellToScreen(cell.x, cell.y);
    });
    ctx.beginPath();
    points.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
    ctx.closePath();
    ctx.globalAlpha = dimmed ? ZONE_FILL_ALPHA / 2 : ZONE_FILL_ALPHA;
    ctx.fillStyle = color;
    ctx.fill();
    ctx.globalAlpha = dimmed ? 0.5 : 1;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash ?? []);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;
    const xs = points.map((p) => p.x);
    const ys = points.map((p) => p.y);
    const spanX = Math.max(...xs) - Math.min(...xs);
    const spanY = Math.max(...ys) - Math.min(...ys);
    if (label && spanX >= ZONE_LABEL_MIN_PX && spanY >= ZONE_LABEL_MIN_PX / 3) {
      const cx = xs.reduce((a, v) => a + v, 0) / xs.length;
      const cy = ys.reduce((a, v) => a + v, 0) / ys.length;
      ctx.font = '600 12px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.lineWidth = 3;
      ctx.strokeStyle = 'rgba(10, 14, 20, 0.75)';
      ctx.strokeText(label, cx, cy);
      ctx.fillStyle = '#ffffff';
      ctx.fillText(label, cx, cy);
      ctx.textAlign = 'start';
      ctx.textBaseline = 'alphabetic';
    }
  }

  /** Onizleme katmanini temizler ve aracin onizlemesini cizer; bos katmani tekrar silmez. */
  drawOverlayLayer() {
    const ctx = this.overlayCtx;
    if (this.overlayHasContent) {
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.clearRect(0, 0, this.overlayCanvas.width, this.overlayCanvas.height);
      this.overlayHasContent = false;
    }
    if (!this.drawOverlay) {
      return;
    }
    const ratio = window.devicePixelRatio || 1;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    if (this.drawOverlay(ctx, this) === true) {
      this.overlayHasContent = true;
      this.stats.overlayDraws += 1;
    }
  }

  /** Ekranda gorunen hucre dikdortgeni (donuk gorunumde kapsayan kutu). */
  visibleCellBounds() {
    const { width, height } = this.viewportSize();
    const corners = [[0, 0], [width, 0], [width, height], [0, height]]
      .map(([x, y]) => this.screenToCell(x, y));
    return {
      x0: Math.floor(Math.min(...corners.map((p) => p.x))),
      y0: Math.floor(Math.min(...corners.map((p) => p.y))),
      x1: Math.ceil(Math.max(...corners.map((p) => p.x))),
      y1: Math.ceil(Math.max(...corners.map((p) => p.y))),
    };
  }

  /** Yakin goruntude gorunen hucre sinirlarini kamera donusumu altinda cizer. */
  drawGridLines(ctx, visible) {
    const x0 = Math.max(0, visible.x0);
    const y0 = Math.max(0, visible.y0);
    const x1 = Math.min(this.grid.width, visible.x1);
    const y1 = Math.min(this.grid.height, visible.y1);
    ctx.beginPath();
    for (let x = x0; x <= x1; x++) {
      ctx.moveTo(x, y0);
      ctx.lineTo(x, y1);
    }
    for (let y = y0; y <= y1; y++) {
      ctx.moveTo(x0, y);
      ctx.lineTo(x1, y);
    }
    ctx.strokeStyle = 'rgba(90, 110, 140, 0.35)';
    ctx.lineWidth = 1 / this.scale;
    ctx.stroke();
  }

  /** map cercevesinin orijinini RViz renkleriyle (x kirmizi, y yesil) gosterir. */
  drawOriginAxes(ctx) {
    const origin = this.worldToCell(0, 0);
    const o = this.cellToScreen(origin.x, origin.y);
    const lengthPx = Math.max(AXIS_MIN_LENGTH_PX, (AXIS_LENGTH_M / this.meta.resolution) * this.scale);
    // map +x hucre +x, map +y hucre -y yonundedir; ekrana kamera acisiyla donerler.
    const axes = [['#ef4444', this.toViewFrame(1, 0)], ['#22c55e', this.toViewFrame(0, -1)]];
    ctx.lineWidth = 2;
    for (const [color, direction] of axes) {
      ctx.strokeStyle = color;
      ctx.beginPath();
      ctx.moveTo(o.x, o.y);
      ctx.lineTo(o.x + direction.x * lengthPx, o.y + direction.y * lengthPx);
      ctx.stroke();
    }
  }
}

/** Degeri [low, high] araligina kirpar. */
export function clamp(value, low, high) {
  return Math.min(high, Math.max(low, value));
}
