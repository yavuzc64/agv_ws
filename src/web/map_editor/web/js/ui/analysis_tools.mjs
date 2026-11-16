// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Analiz kipi araclari: koruma fircasi, F4 tohum / dis nokta, F3 sanal duvar ve
 * footprint imleci. Hicbiri tek basina haritayi degistirmez; sanal duvar yalniz kullanici
 * onayindan sonra editor uzerinden yazilir.
 */

import { drawLine, stampDisc } from '../raster.mjs';
import { Tool } from '../tools.mjs';

/** Seri tohum silme yakalama yaricapi [hucre]. */
const SEED_PICK_CELLS = 6;
const ACCENT = '#22c55e';
/** Footprint imlecinin donus adimlari [derece]. */
const FOOTPRINT_STEP_DEG = 15;
const FOOTPRINT_FINE_STEP_DEG = 1;

/** Hucre merkezinin ekran konumu. */
function cellCenter(view, x, y) {
  return view.cellToScreen(x + 0.5, y + 0.5);
}

/** Koruma maskesine boyayan firca; Shift silgi olur. Harita degismez, geri alma gerekmez. */
export class ProtectTool extends Tool {
  /** Firca durumunu hazirlar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'none';
    this.drawing = false;
    this.value = 1;
    this.last = null;
    this.hover = null;
  }

  /** Maskeye yazan, EditRecorder gibi davranan sade nesne. */
  sink() {
    const { width, height } = this.editor.grid;
    const mask = this.editor.analysis.protectMask();
    return {
      set: (x, y, value) => {
        if (x >= 0 && y >= 0 && x < width && y < height) mask[y * width + x] = value;
      },
    };
  }

  /** Vurus baslar. */
  onDown(cell) {
    this.drawing = true;
    this.value = cell.shift ? 0 : 1;
    this.last = [cell.x, cell.y];
    stampDisc(this.sink(), cell.x, cell.y, this.editor.settings.width, this.value);
    this.editor.analysis.onProtectChanged();
  }

  /** Iz uzar; imleci gunceller. */
  onMove(cell) {
    this.hover = cell;
    this.refreshCursor();
    if (!this.drawing || (this.last[0] === cell.x && this.last[1] === cell.y)) {
      return;
    }
    drawLine(this.sink(), this.last[0], this.last[1], cell.x, cell.y, this.editor.settings.width, this.value);
    this.last = [cell.x, cell.y];
    this.editor.analysis.onProtectChanged();
  }

  /** Vurus biter. */
  onUp() {
    this.drawing = false;
  }

  /** Firca izini imlecin altinda daire olarak gosterir. */
  refreshCursor() {
    const view = this.editor.view;
    if (!this.hover || !view.grid) {
      view.hideBrushCursor();
      return;
    }
    const center = cellCenter(view, this.hover.x, this.hover.y);
    view.placeBrushCursor(center.x, center.y, this.editor.settings.width * view.scale,
      'rgba(34, 197, 94, 0.35)');
  }

  /** Araci birakinca imleci gizler. */
  deactivate() {
    this.hover = null;
    this.editor.view.hideBrushCursor();
  }

  /** Ipucu. */
  hint() {
    return 'Haritayı koru: boyadığın alandaki hücreler F2–F5 filtrelerinde asla aday olmaz '
      + '(gerçek kolon, direk, ince engel için). Shift+sürükle: boyamayı sil. Boyut: ↑ ↓';
  }
}

/** Tiklanan hucreyi bir hucre listesine ekler (Shift: yakin olani cikarir). */
class PointListTool extends Tool {
  /** listName: analysis nesnesindeki dizi adi (seeds veya outsideSeeds). */
  constructor(editor, listName) {
    super(editor);
    this.cursor = 'crosshair';
    this.listName = listName;
  }

  /** Hucreyi ekler veya yakin olani siler. */
  onDown(cell) {
    const { grid } = this.editor;
    const list = this.editor.analysis[this.listName];
    if (cell.shift) {
      const index = list.findIndex((item) => Math.hypot(item % grid.width - cell.x,
        Math.floor(item / grid.width) - cell.y) <= SEED_PICK_CELLS);
      if (index >= 0) list.splice(index, 1);
    } else if (grid.inBounds(cell.x, cell.y)) {
      list.push(cell.y * grid.width + cell.x);
    }
    this.editor.analysis.onPointsChanged();
  }
}

/** F4 ic alan tohumu. */
export class SeedTool extends PointListTool {
  /** Tohum listesine baglanir. */
  constructor(editor) {
    super(editor, 'seeds');
  }

  /** Ipucu. */
  hint() {
    return 'F4 için iç alanı göster: bina içinde boş bir noktaya tıkla; ona bağlı boş alan “iç” sayılır, '
      + 'bağlı olmayan boş bölgeler dışarı sızıntısı adayı olur. Shift+tık: noktayı sil. '
      + 'Nokta koymazsan en büyük boş bölge iç alan sayılır.';
  }
}

/** F4 sizinti yolu icin "burasi dis" noktasi. */
export class OutsideTool extends PointListTool {
  /** Dis nokta listesine baglanir. */
  constructor(editor) {
    super(editor, 'outsideSeeds');
  }

  /** Ipucu. */
  hint() {
    return 'F4 için sızıntıyı bul: bina dışında kalması gereken boş bir noktaya tıkla. İç alanla bağlıysa '
      + 'aradaki en kısa boş yol cyan çizilir; bu yol duvardaki kapatılmamış açıklığı gösterir. Shift+tık: noktayı sil.';
  }
}

/** F3 elle sanal duvar: iki tik, uclar en yakin duvara yapisir. */
export class WallTool extends Tool {
  /** Bos durumla baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
    this.first = null;
    this.hover = null;
  }

  /** Ilk tik baslangic, ikincisi plan ve onay. */
  onDown(cell) {
    if (!this.first) {
      this.first = [cell.x, cell.y];
      return;
    }
    const first = this.first;
    this.first = null;
    this.editor.requestRender();
    if (first[0] !== cell.x || first[1] !== cell.y) {
      this.editor.analysis.proposeWall(first, [cell.x, cell.y]);
    }
  }

  /** Onizleme icin imleci tutar. */
  onMove(cell) {
    this.hover = [cell.x, cell.y];
    if (this.first) {
      this.editor.requestRender();
    }
  }

  /** Esc yarim cizgiyi iptal eder. */
  onKey(event) {
    if (event.key === 'Escape' && this.first) {
      this.cancel();
      return true;
    }
    return false;
  }

  /** Yarim cizgiyi birakir. */
  cancel() {
    this.first = null;
    this.editor.requestRender();
  }

  /** Ilk noktadan imlece cizgi cizer. */
  drawOverlay(ctx, view) {
    if (!this.first || !this.hover) {
      return false;
    }
    const a = cellCenter(view, this.first[0], this.first[1]);
    const b = cellCenter(view, this.hover[0], this.hover[1]);
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = ACCENT;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
    ctx.setLineDash([]);
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Duvar çiz (elle F3): iki noktaya tıkla, uçlar en yakın duvara yapışır. Robotun geçebileceği '
      + 'genişlikte (kapı olabilecek) açıklığı kapatıyorsan uyarır. Yazmadan önce haritaya mı keepout bölgesine mi '
      + 'ekleneceği sorulur. Esc: iptal.';
  }
}

/** Robot footprint'ini imlecin altinda cizer (olcek kontrolu); sol / sag tikla doner. */
export class FootprintTool extends Tool {
  /** Imlec konumunu ve robotun duruş acisini tutar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'none';
    this.acceptsRightClick = true;
    this.hover = null;
    this.angleDeg = 0;
  }

  /** Sol tik saga (saat yonu tersi) 15 derece, sag tik tersine doner; Shift: 1 derece. */
  onDown(cell, args) {
    const step = args.shift ? FOOTPRINT_FINE_STEP_DEG : FOOTPRINT_STEP_DEG;
    this.angleDeg += args.button === 2 ? -step : step;
    this.angleDeg = ((this.angleDeg % 360) + 360) % 360;
    this.editor.requestRender();
  }

  /** Imleci izler. */
  onMove(cell) {
    this.hover = cell.point;
    this.editor.requestRender();
  }

  /** Footprint cokgenini (donmus), icteki ve distaki daireleri ve acisini cizer. */
  drawOverlay(ctx, view) {
    const profile = this.editor.analysis.profileCard.profile;
    if (!this.hover || !profile.can_reach) {
      return false;
    }
    const resolution = view.meta.resolution;
    const theta = this.angleDeg * Math.PI / 180;
    const cos = Math.cos(theta);
    const sin = Math.sin(theta);
    // Robot cercevesindeki (x ileri, y sol) nokta map cercevesine donuyor, sonra hucreye (y asagi).
    const toScreen = (x, y) => view.cellToScreen(
      this.hover.x + (x * cos - y * sin) / resolution, this.hover.y - (x * sin + y * cos) / resolution);
    const polygon = profile.raw.footprint;
    ctx.lineWidth = 2;
    ctx.strokeStyle = ACCENT;
    ctx.fillStyle = 'rgba(34, 197, 94, 0.15)';
    ctx.beginPath();
    if (polygon) {
      polygon.forEach(([x, y], k) => {
        const p = toScreen(x, y);
        if (k === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
      });
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    const center = toScreen(0, 0);
    const front = toScreen(profile.inscribed_radius_m, 0);
    ctx.beginPath();
    ctx.moveTo(center.x, center.y);
    ctx.lineTo(front.x, front.y);
    ctx.stroke();
    ctx.setLineDash([5, 4]);
    for (const radius of [profile.inscribed_radius_m, profile.circumscribed_radius_m]) {
      ctx.beginPath();
      ctx.arc(center.x, center.y, radius / resolution * view.scale, 0, 2 * Math.PI);
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.fillStyle = ACCENT;
    ctx.font = '12px system-ui, sans-serif';
    ctx.fillText(`${Math.round(this.angleDeg)}°`, center.x + 8, center.y - 8);
    return true;
  }

  /** Imleci birakinca cizimi temizler. */
  deactivate() {
    this.hover = null;
    this.editor.requestRender();
  }

  /** Ipucu. */
  hint() {
    return 'Robotun footprint’ini imlecin altında haritayla aynı ölçekte gösterir; koridor, kapı ve '
      + 'dönüş payını gözle ölçmek için. İç çember inscribed, dış çember circumscribed yarıçap, çizgi robotun '
      + 'önü. Sol tık: 15° sola, sağ tık: 15° sağa döndür (Shift: 1°).';
  }
}
