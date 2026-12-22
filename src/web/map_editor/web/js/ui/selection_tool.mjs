// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Hucre secimi ve donusumu araci ("Sec ve donustur", J). Dikdortgen (gorunum donukse egik),
 * kement ve sihirli degnekle secim yapilir; secim hemen cercevesi, donme tutamaci ve donme
 * merkeziyle gorunur. Tasima, donme, cevirme, ok tuslari ve sayisal giris ANINDA izgaraya
 * uygulanir ve her biri AYRI bir geri alma adimidir (selection_session.mjs: her adim orijinal
 * parcadan yeniden cizilir, bu yuzden art arda donmeler kalite kaybettirmez).
 * Hesaplar selection.mjs ve selection_session.mjs'te (DOM'suz); burasi etkilesim ve cizimdir.
 */

import { clampRectToGrid } from '../canvas.mjs';
import { EditRecorder, FREE, UNKNOWN } from '../grid.mjs';
import { formatLength } from '../measure.mjs';
import {
  applyPatchTransform, combineMasks, extractPatch, fillMask, maskBounds, maskCount, maskFromIndices,
  maskFromPolygon, patchCount, wandMask,
} from '../selection.mjs';
import { INITIAL_STATE, TransformSession } from '../selection_session.mjs';
import { snapPoint } from '../snap.mjs';
import { Tool } from '../tools.mjs';
import {
  applyTransform, composeTransforms, fromPointPairs, invertTransform, multiplyCssMatrices, toCssMatrix,
} from '../transform2d.mjs';
import { SelectionPanel } from './selection_panel.mjs';

/** Tutamak yakalama yaricapi ve cerceveden uzakligi [ekran pikseli]. */
const HANDLE_RADIUS_PX = 10;
const HANDLE_OFFSET_PX = 32;
/** Cizim renkleri. */
const ACCENT = '#38bdf8';
const PIVOT_COLOR = '#fbbf24';
const MASK_FILL = [56, 189, 248, 90];
/** Ok tuslarinin buyuk adim carpani ve donme adimlari [derece]. */
const BIG_STEP_FACTOR = 10;
const ROTATE_STEP_DEG = 0.5;
const ROTATE_FINE_STEP_DEG = 0.1;
/** Shift ile tutamacla donmede aci kilidi [derece]. */
const ROTATE_SNAP_DEG = 5;
/** Surukleme bu kadar ekran pikselinden fazla gidince tasima baslar (tik ile ayirmak icin). */
const DRAG_START_PX = 4;
/** Aci degerleri bu kadar kucukse (rad) donme yok sayilir. */
const NO_ROTATION_RAD = 1e-9;

/** Bosaltma secenekleri: deger (null: eski yere dokunma, kopya). */
export const VACATE_OPTIONS = { unknown: UNKNOWN, free: FREE, keep: null };

/** Maskeyi (sinir kutusu boyutunda) tek renkte yari saydam canvas'a boyar. */
function paintMaskCanvas(mask, width, bounds, rgba) {
  const w = bounds.x1 - bounds.x0 + 1;
  const h = bounds.y1 - bounds.y0 + 1;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const image = new ImageData(w, h);
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      if (mask[(bounds.y0 + y) * width + bounds.x0 + x]) {
        image.data.set(rgba, (y * w + x) * 4);
      }
    }
  }
  canvas.getContext('2d').putImageData(image, 0, 0);
  return canvas;
}

/** Hucre secimi ve donusturme araci. */
export class CellSelectionTool extends Tool {
  /** Bos secimle baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
    this.sub = 'rect';
    this.settings = { vacate: 'unknown', preserveWalls: false, moveZones: false, step: 1 };
    this.mask = null;
    this.maskCanvas = null;
    this.session = null;
    this.log = [];
    this.redoLog = [];
    this.zoneOriginals = null;
    this.drag = null;
    this.dragRecorder = null;
    this.dragBefore = null;
    this.pending = null;
    this.frameRequest = null;
    this.lasso = [];
    this.hover = null;
    this.align = null;
    this.pickingPivot = false;
    this.panel = null;
  }

  /** Paneli (bir kez) kurar. */
  attachPanel(section) {
    this.panel = new SelectionPanel(this, section);
  }

  /** Arac secilince paneli tazeler. */
  activate() {
    this.refresh();
  }

  /** Aractan cikarken yarim isleri birakir; secim kalir, oturum biter. */
  deactivate() {
    this.cancelDrag();
    this.lasso = [];
    this.align = null;
    this.pickingPivot = false;
    this.endSession();
    this.refresh();
  }

  /** Yarim surukleme/kement/hizalamayi birakir. */
  cancel() {
    this.cancelDrag();
    this.lasso = [];
    this.align = null;
    this.pickingPivot = false;
    this.editor.requestRender();
  }

  /** Belge degisince secimi ve oturumu tamamen siler. */
  reset() {
    this.cancelDrag();
    this.mask = null;
    this.maskCanvas = null;
    this.session = null;
    this.log = [];
    this.redoLog = [];
    this.zoneOriginals = null;
    this.lasso = [];
    this.align = null;
    this.pickingPivot = false;
    this.refresh();
  }

  /** Paneli ve cizimi yeniler. */
  refresh() {
    if (this.panel) {
      this.panel.refresh();
    }
    this.editor.requestRender();
  }

  // ---- Secim -----------------------------------------------------------------------

  /** Izgarada su an gorunen secili hucrelerin maskesi (donusum yapildiysa kaplama). */
  activeMask() {
    const { grid } = this.editor;
    if (this.session && this.session.state.rendered) {
      return maskFromIndices(grid.width, grid.height, this.session.coverage);
    }
    return this.mask;
  }

  /** Secim (veya yapistirilmis parca) var mi. */
  hasSelection() {
    return Boolean(this.mask) || Boolean(this.session && this.session.state.rendered);
  }

  /** Maskeyi onizleme canvas'iyla birlikte yerlestirir. */
  storeMask(mask) {
    const { grid } = this.editor;
    this.mask = mask && maskCount(mask) > 0 ? mask : null;
    this.maskCanvas = null;
    if (this.mask) {
      const bounds = maskBounds(this.mask, grid.width, grid.height);
      this.maskCanvas = { bounds, canvas: paintMaskCanvas(this.mask, grid.width, bounds, MASK_FILL) };
    }
  }

  /** Yeni maskeyi mevcutla birlestirir; surmekte olan oturum biter. */
  setMask(newMask, operation) {
    this.endSession();
    const combined = operation === 'replace' ? newMask : combineMasks(this.mask, newMask, operation);
    this.storeMask(combined);
    this.refresh();
  }

  /** Secimi tamamen kaldirir. */
  clearSelection() {
    this.cancelDrag();
    this.session = null;
    this.log = [];
    this.redoLog = [];
    this.zoneOriginals = null;
    this.storeMask(null);
    this.refresh();
  }

  /** Shift ekler, Alt cikarir, aksi halde yerine koyar. */
  operationFor(args) {
    if (args.alt) return 'subtract';
    return args.shift ? 'add' : 'replace';
  }

  /** Ekrana hizali (gorunum donukse egik) dikdortgenin hucre koordinatli koseleri. */
  rectCorners(startPoint, endPoint) {
    const { view } = this.editor;
    const a = view.toViewFrame(startPoint.x, startPoint.y);
    const b = view.toViewFrame(endPoint.x, endPoint.y);
    return [[a.x, a.y], [b.x, a.y], [b.x, b.y], [a.x, b.y]]
      .map(([x, y]) => view.fromViewFrame(x, y)).map((p) => [p.x, p.y]);
  }

  // ---- Oturum ve adimlar ---------------------------------------------------------------

  /** Oturumu bitirir: kaplama yeni secim olur, adim listesi sifirlanir (adimlar geri alinabilir kalir). */
  endSession() {
    if (!this.session) {
      return;
    }
    const mask = this.activeMask();
    this.session = null;
    this.log = [];
    this.redoLog = [];
    this.zoneOriginals = null;
    this.pickingPivot = false;
    this.storeMask(mask);
  }

  /** Secimden (yoksa) oturum kurar; secim yoksa null. */
  ensureSession() {
    if (this.session) {
      return this.session;
    }
    if (!this.mask) {
      return null;
    }
    this.session = new TransformSession(this.editor.grid, {
      mask: this.mask, vacateValue: VACATE_OPTIONS[this.settings.vacate] ?? null,
      preserveWalls: this.settings.preserveWalls,
    });
    this.log = [];
    this.redoLog = [];
    this.zoneOriginals = this.settings.moveZones ? this.captureZones() : null;
    return this.session;
  }

  /** Secimin icinde tamamen kalan bolgelerin ilk kosegenlerini saklar. */
  captureZones() {
    const { view, zones } = this.editor;
    const patch = this.session.original;
    const refs = [];
    for (const layer of zones.layers) {
      for (const zone of layer.zones) {
        const inside = zone.polygon.every(([x, y]) => {
          const cell = view.worldToCell(x, y);
          const px = Math.floor(cell.x) - patch.x0;
          const py = Math.floor(cell.y) - patch.y0;
          return px >= 0 && py >= 0 && px < patch.width && py < patch.height && patch.mask[py * patch.width + px];
        });
        if (inside) {
          refs.push({ layerId: layer.id, zoneId: zone.id, polygon: zone.polygon.map((p) => [...p]) });
        }
      }
    }
    return refs;
  }

  /** Oturumun gosterdigi durumu (yoksa ozdes durumu) verir. */
  currentState() {
    return this.session ? { ...this.session.state } : { ...INITIAL_STATE };
  }

  /** Adimin operations.json kaydi. */
  describeStep(label, state) {
    const { meta } = this.editor.view;
    const patch = this.session.original;
    return {
      tool: 'transform', source: this.session.sourceMask ? 'selection' : 'clipboard', session: this.session.id,
      step: label, cells: patchCount(patch),
      bbox: { x0: patch.x0, y0: patch.y0, x1: patch.x0 + patch.width - 1, y1: patch.y0 + patch.height - 1 },
      dx_m: state.dx * meta.resolution, dy_m: -state.dy * meta.resolution,
      theta_deg: (-state.theta * 180) / Math.PI, flip_h: state.flipH, flip_v: state.flipV,
      vacate: this.session.vacateValue === null ? 'none' : this.settings.vacate,
      preserve_walls: this.session.preserveWalls,
    };
  }

  /** Durumu (oturum yoksa kurup) bir adim olarak uygular; degisen hucre yoksa false. */
  transformTo(partial, label) {
    const session = this.ensureSession();
    if (!session) {
      this.panel.notify('Önce dönüştürülecek bölgeyi seç.');
      return false;
    }
    const before = { ...session.state };
    const recorder = new EditRecorder(this.editor.grid);
    session.render(recorder, { ...before, ...partial });
    return this.commitStep(recorder, before, label);
  }

  /** Recorder'daki degisikligi tek geri alma adimi olarak kaydeder; bolge tasima dahil. */
  commitStep(recorder, before, label) {
    const { session, editor } = this;
    const after = { ...session.state };
    const flipped = after.flipH || after.flipV;
    const moveZones = Boolean(this.zoneOriginals && this.zoneOriginals.length > 0 && !flipped);
    const link = moveZones ? { id: `l${Date.now()}${this.log.length}`, docs: [editor.mapId] } : null;
    const entry = editor.commit(recorder, this.describeStep(label, after), link, {
      selection: { id: session.id, before, after },
    });
    if (!entry) {
      session.setState(editor.grid, before);
      this.panel.notify('Bu adım hiçbir hücreyi değiştirmedi.');
      this.refresh();
      return false;
    }
    if (moveZones) {
      this.moveZonesTo(after, link);
    } else if (this.zoneOriginals && this.zoneOriginals.length > 0 && flipped) {
      this.panel.notify('Çevrilen parçada bölgeler taşınmaz (bölgeler çevrilemez).');
    }
    this.log.push(label);
    this.redoLog = [];
    this.refresh();
    return true;
  }

  /** Bolge kosegenlerini orijinallerinden durumun donusumuyle yeniden hesaplar. */
  moveZonesTo(state, link) {
    const { view } = this.editor;
    const transform = this.session.transformOf(state);
    const mapPoint = ([x, y]) => {
      const cell = view.worldToCell(x, y);
      const moved = applyTransform(transform, cell.x, cell.y);
      const world = view.cellToWorld(moved.x, moved.y);
      return [Math.round(world.x * 1e4) / 1e4, Math.round(world.y * 1e4) / 1e4];
    };
    this.editor.changeZones((zones) => {
      for (const ref of this.zoneOriginals) {
        const layer = zones.layers.find((entry) => entry.id === ref.layerId);
        const zone = layer && layer.zones.find((entry) => entry.id === ref.zoneId);
        if (zone) {
          zone.polygon = ref.polygon.map(mapPoint);
        }
      }
    }, { tool: 'transform-zones', zones: this.zoneOriginals.length }, link);
  }

  /** Geri al / yinele sonrasi: oturum o adimin durumuna esler; baska bir islemse secimi sifirlar. */
  onHistory(entries, direction) {
    const info = entries.find((entry) => entry.selection);
    const selection = info ? info.selection : null;
    if (!selection || !this.session || selection.id !== this.session.id) {
      this.reset();
      return;
    }
    this.session.setState(this.editor.grid, direction === 'undo' ? selection.before : selection.after);
    if (direction === 'undo') {
      this.redoLog.push(this.log.pop());
    } else {
      this.log.push(this.redoLog.pop());
    }
    this.refresh();
  }

  // ---- Adim komutlari (panel, klavye ve tutamaclar) --------------------------------------

  /** Toplam acisini (derece, saat yonunun tersi +) mutlak olarak ayarlar. */
  rotateTo(degrees) {
    this.transformTo({ theta: (-degrees * Math.PI) / 180 }, `Açı ${degrees.toFixed(1)}°`);
  }

  /** Mevcut acinin uzerine verilen dereceyi (saat yonunun tersi +) ekler. */
  rotateBy(degrees) {
    const theta = this.currentState().theta - (degrees * Math.PI) / 180;
    this.transformTo({ theta }, `Döndür ${degrees > 0 ? '+' : ''}${degrees}°`);
  }

  /** Hucre cinsinden (dx, dy) kadar oteler (toplam ofsete ekler). */
  nudge(cellsX, cellsY) {
    const state = this.currentState();
    const { resolution } = this.editor.view.meta;
    this.transformTo({ dx: state.dx + cellsX, dy: state.dy + cellsY },
      `Taşı ${formatLength(cellsX * resolution)}, ${formatLength(-cellsY * resolution)}`);
  }

  /** Toplam otelemeyi (metre, x sag / y yukari +) mutlak olarak ayarlar. */
  moveTo(xMeters, yMeters) {
    const { resolution } = this.editor.view.meta;
    this.transformTo({ dx: xMeters / resolution, dy: -yMeters / resolution },
      `Konum ${formatLength(xMeters)}, ${formatLength(yMeters)}`);
  }

  /** Yatay ('h') veya dikey ('v') cevirir. */
  flip(axis) {
    const state = this.currentState();
    this.transformTo(axis === 'h' ? { flipH: !state.flipH } : { flipV: !state.flipV },
      axis === 'h' ? 'Yatay çevir' : 'Dikey çevir');
  }

  /** Donme merkezini seçimin merkezine geri koyar. */
  resetPivot() {
    const session = this.ensureSession();
    if (session) {
      const { original } = session;
      session.setPivot([original.x0 + original.width / 2, original.y0 + original.height / 2]);
      this.refresh();
    }
  }

  /** Sonraki tikla donme merkezini koymak icin hazirlanir. */
  startPivotPick() {
    if (!this.hasSelection()) {
      this.panel.notify('Önce bölgeyi seç.');
      return;
    }
    this.pickingPivot = true;
    this.panel.notify('Haritada dönme merkezi olacak noktaya tıkla (veya Ctrl+tık).');
  }

  // ---- Panodan ve secimden islemler ----------------------------------------------------

  /** Panoyu imlecteki konuma (veya ayni yere) yapistirir; yapistirma ilk adimdir. */
  pasteClipboard(sameSpot) {
    const clip = this.editor.clipboard;
    const { grid, view } = this.editor;
    if (!clip || !grid) {
      return;
    }
    if (Math.abs(clip.resolution - view.meta.resolution) > 1e-9) {
      this.panel.notify('Pano başka çözünürlükte bir haritadan; yapıştırılamaz.');
      return;
    }
    if (this.editor.toolName !== 'cellselect') {
      this.editor.selectTool('cellselect');
    }
    this.cancelDrag();
    this.endSession();
    this.storeMask(null);
    this.session = new TransformSession(grid, { patch: clip.patch, preserveWalls: this.settings.preserveWalls });
    this.log = [];
    this.redoLog = [];
    this.zoneOriginals = null;
    const cursor = this.editor.lastCursorPoint ?? { x: this.session.pivot[0], y: this.session.pivot[1] };
    const dx = sameSpot ? 0 : Math.round(cursor.x - this.session.pivot[0]);
    const dy = sameSpot ? 0 : Math.round(cursor.y - this.session.pivot[1]);
    if (!this.transformTo({ dx, dy }, 'Yapıştır')) {
      this.session = null;
    }
    this.refresh();
  }

  /** Secimi (donusturulmus haliyle) editor panosuna kopyalar. */
  copy() {
    const mask = this.activeMask();
    const patch = mask ? extractPatch(this.editor.grid, mask) : null;
    if (!patch) {
      return false;
    }
    this.editor.clipboard = { patch, resolution: this.editor.view.meta.resolution, mapId: this.editor.mapId };
    this.panel.notify(`${patchCount(patch)} hücre panoya kopyalandı.`);
    return true;
  }

  /** Kopyalar ve kaynak hucreleri secili bosaltma degerine boyar. */
  cut() {
    if (this.copy()) {
      this.paintSelection(VACATE_OPTIONS[this.settings.vacate] ?? UNKNOWN, 'cut');
    }
  }

  /** Secili hucreleri verilen degerle boyar (silme/doldurma); tek geri alma adimidir. */
  paintSelection(value, label) {
    this.endSession();
    if (!this.mask) {
      return;
    }
    const recorder = this.editor.beginEdit();
    fillMask(recorder, this.mask, value);
    this.editor.commit(recorder, { tool: 'selection-fill', action: label, value, cells: maskCount(this.mask) });
    this.refresh();
  }

  /** Secimi (yoksa panoyu) referans haritaya ayni dunya konumunda kopyalar. */
  copyToReference() {
    const { compare } = this.editor;
    const ref = compare.refDoc();
    const pose = compare.cellPose();
    const mask = this.activeMask();
    const patch = mask ? extractPatch(this.editor.grid, mask) : (this.editor.clipboard ? this.editor.clipboard.patch : null);
    if (!ref || !pose || !patch) {
      this.panel.notify('Önce bir referans harita seç ve bir bölge seç (veya panoya kopyala).');
      return;
    }
    const recorder = new EditRecorder(ref.grid);
    const rotated = Math.abs(pose.theta) > NO_ROTATION_RAD;
    applyPatchTransform(recorder, patch, invertTransform(pose), { vacateValue: null, preserveWalls: rotated });
    const entry = this.editor.commitToDoc(ref, recorder, {
      tool: 'transform', source: 'cross-map', from: this.editor.mapId, cells: patchCount(patch),
    });
    this.panel.notify(entry ? `${patchCount(patch)} hücre ${ref.mapId} haritasına kopyalandı (orada kaydet).` : 'Değişen hücre yok.');
  }

  /** Haritayi secimin sinir kutusuna (+pay) kirpar; secim yoksa uyarir. */
  cropToSelection(marginMeters) {
    const { grid, view } = this.editor;
    const mask = this.activeMask();
    const bounds = mask ? maskBounds(mask, grid.width, grid.height) : null;
    if (!bounds) {
      this.panel.notify('Önce kırpılacak bölgeyi seç.');
      return;
    }
    const margin = Math.max(0, Math.round(marginMeters / view.meta.resolution));
    const rect = {
      x0: bounds.x0 - margin, y0: bounds.y0 - margin,
      width: bounds.x1 - bounds.x0 + 1 + 2 * margin, height: bounds.y1 - bounds.y0 + 1 + 2 * margin,
    };
    this.editor.resizeCanvas(clampRectToGrid(rect, grid) ?? rect, 'crop-selection');
  }

  // ---- Iki nokta hizalama ----------------------------------------------------------------

  /** Iki nokta hizalamayi baslatir: once kaynak, sonra hedef noktalar. */
  startAlign() {
    if (!this.hasSelection()) {
      this.panel.notify('Önce hizalanacak bölgeyi seç.');
      return;
    }
    this.align = { points: [] };
    this.panel.notify('Seçimde 2 nokta (K1, K2), sonra olması gereken 2 nokta (H1, H2) tıkla.');
    this.refresh();
  }

  /** Hizalama noktasi ekler; 4. nokta gelince donusumu tek adim olarak uygular. */
  addAlignPoint(cell) {
    const snapped = snapPoint(this.editor.grid, cell.point, { mode: 'auto' });
    this.align.points.push({ x: snapped.x, y: snapped.y });
    if (this.align.points.length < 4) {
      this.panel.notify(`${this.align.points.length}/4 nokta`);
      this.refresh();
      return;
    }
    const [s1, s2, t1, t2] = this.align.points;
    this.align = null;
    try {
      const { transform: correction, rms } = fromPointPairs([s1, s2], [t1, t2]);
      const session = this.ensureSession();
      const total = composeTransforms(correction, session.transformOf());
      const pivot = session.pivot;
      const moved = applyTransform(total, pivot[0], pivot[1]);
      this.transformTo({ theta: total.theta, dx: moved.x - pivot[0], dy: moved.y - pivot[1] },
        `Hizala ${((-total.theta * 180) / Math.PI).toFixed(2)}°`);
      this.panel.notify(`Hizalandı (RMS ${(rms * this.editor.view.meta.resolution * 100).toFixed(1)} cm).`);
    } catch (error) {
      this.panel.notify(error.message);
    }
    this.refresh();
  }

  // ---- Cerceve, tutamaclar ve isabet -----------------------------------------------------

  /** Secimin (veya donusturulmus halinin) hucre cercevesindeki dort kosesi; secim yoksa null. */
  frameCorners() {
    if (this.session && this.session.state.rendered) {
      return this.session.corners().map((p) => ({ x: p.x, y: p.y }));
    }
    const mask = this.session ? this.session.sourceMask : this.mask;
    const { grid } = this.editor;
    const bounds = mask ? maskBounds(mask, grid.width, grid.height) : null;
    if (!bounds) {
      return null;
    }
    return [{ x: bounds.x0, y: bounds.y0 }, { x: bounds.x1 + 1, y: bounds.y0 },
      { x: bounds.x1 + 1, y: bounds.y1 + 1 }, { x: bounds.x0, y: bounds.y1 + 1 }];
  }

  /** Donme merkezinin hucre koordinati. */
  pivotPoint() {
    if (this.session) {
      const { pivot, state } = this.session;
      return { x: pivot[0] + state.dx, y: pivot[1] + state.dy };
    }
    const corners = this.frameCorners();
    return corners ? { x: (corners[0].x + corners[2].x) / 2, y: (corners[0].y + corners[2].y) / 2 } : null;
  }

  /** Donme tutamacinin ve merkezin ekran konumlari; secim yoksa null. */
  handleScreen() {
    const corners = this.frameCorners();
    if (!corners) {
      return null;
    }
    const { view } = this.editor;
    const mid = { x: (corners[0].x + corners[1].x) / 2, y: (corners[0].y + corners[1].y) / 2 };
    // Cercevenin "yukari" yonu (sol alt -> sol ust); tutamac cercevenin ustunden disari cikar.
    let upX = corners[0].x - corners[3].x;
    let upY = corners[0].y - corners[3].y;
    const norm = Math.hypot(upX, upY) || 1;
    upX /= norm;
    upY /= norm;
    const offset = HANDLE_OFFSET_PX / view.scale;
    const handle = view.cellToScreen(mid.x + upX * offset, mid.y + upY * offset);
    const pivot = this.pivotPoint();
    return { x: handle.x, y: handle.y, edge: view.cellToScreen(mid.x, mid.y), center: view.cellToScreen(pivot.x, pivot.y) };
  }

  /** Hucre noktasi secimin (donusturulmus) icinde mi. */
  containsPoint(point) {
    const { grid } = this.editor;
    if (this.session && this.session.state.rendered) {
      const t = this.session.transformOf();
      const source = applyTransform(invertTransform(t), point.x, point.y);
      const patch = this.session.patchFor(this.session.state.flipH, this.session.state.flipV);
      const px = Math.floor(source.x) - patch.x0;
      const py = Math.floor(source.y) - patch.y0;
      return px >= 0 && py >= 0 && px < patch.width && py < patch.height && patch.mask[py * patch.width + px] === 1;
    }
    const x = Math.floor(point.x);
    const y = Math.floor(point.y);
    return Boolean(this.mask) && grid.inBounds(x, y) && this.mask[y * grid.width + x] === 1;
  }

  // ---- Isaretci olaylari ---------------------------------------------------------------

  /** Isaretci basildi: hizalama noktasi, merkez, donme tutamaci, tasima veya yeni secim. */
  onDown(cell, args) {
    if (this.align) {
      this.addAlignPoint(cell);
      return;
    }
    if (this.pickingPivot) {
      this.setPivotAt(cell.point);
      this.pickingPivot = false;
      this.panel.notify('Dönme merkezi ayarlandı.');
      return;
    }
    const handle = this.lasso.length === 0 ? this.handleScreen() : null;
    if (handle) {
      const toHandle = Math.hypot(args.screenX - handle.x, args.screenY - handle.y);
      if (toHandle <= HANDLE_RADIUS_PX) {
        this.drag = {
          type: 'rotate', start: Math.atan2(handle.y - handle.center.y, handle.x - handle.center.x),
          base: this.currentState(), center: handle.center,
        };
        return;
      }
    }
    // Ctrl+tik: donme merkezini oraya koyar (ortadan tutup tasimayi engellememek icin merkez surukelenmez).
    if (args.ctrl && this.hasSelection()) {
      this.setPivotAt(cell.point);
      return;
    }
    if (!(args.shift || args.alt) && this.lasso.length === 0 && this.containsPoint(cell.point)) {
      this.drag = { type: 'move', origin: cell.point, screen: [args.screenX, args.screenY], started: false, base: this.currentState() };
      return;
    }
    const operation = this.operationFor(args);
    if (this.sub === 'wand') {
      this.setMask(wandMask(this.editor.grid, cell.x, cell.y), operation);
    } else if (this.sub === 'lasso') {
      this.lasso.push([cell.point.x, cell.point.y]);
      this.drag = { type: 'lasso', operation };
      this.editor.requestRender();
    } else {
      this.endSession();
      this.drag = { type: 'rect', start: cell.point, end: cell.point, operation };
    }
  }

  /** Isaretci hareketi: surukleme turune gore. */
  onMove(cell, args) {
    this.hover = cell.point;
    const drag = this.drag;
    if (!drag) {
      this.updateCursor(cell, args);
      return;
    }
    if (drag.type === 'rect') {
      drag.end = cell.point;
    } else if (drag.type === 'move') {
      this.dragMove(drag, cell, args);
    } else if (drag.type === 'rotate') {
      const angle = Math.atan2(args.screenY - drag.center.y, args.screenX - drag.center.x);
      let theta = drag.base.theta + (angle - drag.start);
      if (args.shift) {
        const step = (ROTATE_SNAP_DEG * Math.PI) / 180;
        theta = Math.round(theta / step) * step;
      }
      this.queueRender({ ...drag.base, theta });
    }
    this.editor.requestRender();
  }

  /** Tasima surukleme adimi. */
  dragMove(drag, cell, args) {
    if (!drag.started) {
      if (Math.hypot(args.screenX - drag.screen[0], args.screenY - drag.screen[1]) < DRAG_START_PX) {
        return;
      }
      drag.started = true;
    }
    let dx = drag.base.dx + (cell.point.x - drag.origin.x);
    let dy = drag.base.dy + (cell.point.y - drag.origin.y);
    if (Math.abs(drag.base.theta) < NO_ROTATION_RAD) {
      // Donmesiz tasima tam hucre adimiyla: parca birebir kopyalanir, ara deger uretilmez.
      dx = Math.round(dx);
      dy = Math.round(dy);
    }
    this.queueRender({ ...drag.base, dx, dy });
  }

  /** Surukleme sirasinda her kare en son durumu izgaraya cizer (tek recorder; birakinca tek girdi). */
  queueRender(target) {
    if (!this.dragRecorder) {
      const session = this.ensureSession();
      if (!session) {
        return;
      }
      this.dragRecorder = new EditRecorder(this.editor.grid);
      this.dragBefore = { ...session.state };
    }
    this.pending = target;
    if (!this.frameRequest) {
      this.frameRequest = requestAnimationFrame(() => {
        this.frameRequest = null;
        this.flushPending();
      });
    }
  }

  /** Bekleyen durumu izgaraya cizer ve ekrana yansitir. */
  flushPending() {
    if (!this.pending || !this.dragRecorder) {
      return;
    }
    this.session.render(this.dragRecorder, this.pending);
    this.pending = null;
    this.editor.flush(this.dragRecorder);
    if (this.panel) {
      this.panel.refresh();
    }
    this.editor.requestRender();
  }

  /** Surmekte olan tasima/donmeyi iptal eder: izgara ve oturum surukleme oncesine doner. */
  cancelDrag() {
    if (this.frameRequest) {
      cancelAnimationFrame(this.frameRequest);
      this.frameRequest = null;
    }
    this.pending = null;
    if (this.dragRecorder) {
      const entry = this.dragRecorder.finish(null);
      if (entry) {
        for (let k = 0; k < entry.indices.length; k++) {
          this.editor.grid.data[entry.indices[k]] = entry.oldValues[k];
        }
        this.editor.view.updateRegion(entry.bounds);
      }
      this.session.setState(this.editor.grid, this.dragBefore);
      this.dragRecorder = null;
    }
    this.drag = null;
  }

  /** Isaretci birakildi: dikdortgen secimi tamamlar, tasima/donmeyi tek adim olarak kaydeder. */
  onUp() {
    const drag = this.drag;
    if (!drag) {
      return;
    }
    if (drag.type === 'rect') {
      const { grid } = this.editor;
      const moved = Math.hypot(drag.end.x - drag.start.x, drag.end.y - drag.start.y) > 0.5;
      const corners = this.rectCorners(drag.start, drag.end);
      if (moved) {
        this.setMask(maskFromPolygon(grid.width, grid.height, corners), drag.operation);
      } else if (drag.operation === 'replace') {
        this.clearSelection();
      }
    } else if (drag.type === 'move' || drag.type === 'rotate') {
      this.finishDrag(drag);
    }
    if (drag.type !== 'lasso') {
      this.drag = null;
    }
    this.editor.requestRender();
  }

  /** Tasima/donme surukleme sonunu tek geri alma adimi olarak kaydeder. */
  finishDrag(drag) {
    if (this.frameRequest) {
      cancelAnimationFrame(this.frameRequest);
      this.frameRequest = null;
    }
    this.flushPending();
    if (!this.dragRecorder) {
      return;
    }
    const recorder = this.dragRecorder;
    const before = this.dragBefore;
    this.dragRecorder = null;
    const state = this.session.state;
    const { resolution } = this.editor.view.meta;
    const label = drag.type === 'rotate'
      ? `Döndür ${((-(state.theta - before.theta) * 180) / Math.PI).toFixed(1)}°`
      : `Taşı ${formatLength((state.dx - before.dx) * resolution)}, ${formatLength(-(state.dy - before.dy) * resolution)}`;
    this.commitStep(recorder, before, label);
  }

  /** Donme merkezini hucre noktasina koyar (yarim hucreye yuvarlanir). */
  setPivotAt(point) {
    const session = this.ensureSession();
    if (session) {
      session.setPivot([Math.round(point.x * 2) / 2, Math.round(point.y * 2) / 2]);
      this.refresh();
    }
  }

  /** Cift tik: kementi kapatir ve secer. */
  onDoubleClick() {
    this.finishLasso();
  }

  /** Kement noktalarini kapatip secimi olusturur. */
  finishLasso() {
    // Cift tikin ikinci basisi ayni noktayi ekler; ardisik kopyalar atilir.
    const points = this.lasso.filter((p, k) => k === 0 || p[0] !== this.lasso[k - 1][0] || p[1] !== this.lasso[k - 1][1]);
    if (this.sub !== 'lasso' || points.length < 3) {
      this.lasso = [];
      this.drag = null;
      return;
    }
    const { grid } = this.editor;
    const operation = this.drag ? this.drag.operation : 'replace';
    this.setMask(maskFromPolygon(grid.width, grid.height, points), operation);
    this.lasso = [];
    this.drag = null;
  }

  /** Imlec bicimini imlecin altindaki ogeye gore ayarlar. */
  updateCursor(cell, args) {
    const handle = this.handleScreen();
    this.cursor = 'crosshair';
    if (handle) {
      const onHandle = Math.hypot(args.screenX - handle.x, args.screenY - handle.y) <= HANDLE_RADIUS_PX;
      if (onHandle) this.cursor = 'grab';
      else if (this.containsPoint(cell.point)) this.cursor = 'move';
    }
    this.editor.updateCursor();
  }

  /** Klavye: oklar (tasima), Q/W (ince donme), Delete, Esc, Enter. */
  onKey(event) {
    const key = event.key;
    if (key === 'Enter') {
      if (this.lasso.length > 0) {
        this.finishLasso();
      }
      return true;
    }
    if (key === 'Escape') {
      if (this.drag || this.align || this.lasso.length > 0 || this.pickingPivot) {
        this.cancel();
      } else if (this.hasSelection()) {
        this.clearSelection();
      } else {
        this.editor.selectPreviousTool();
      }
      return true;
    }
    if (!this.hasSelection()) {
      return false;
    }
    if (key === 'Delete' || key === 'Backspace') {
      this.paintSelection(VACATE_OPTIONS[this.settings.vacate] ?? UNKNOWN, 'delete');
      return true;
    }
    if (event.code.startsWith('Arrow')) {
      const step = this.settings.step * (event.shiftKey ? BIG_STEP_FACTOR : 1);
      const delta = { ArrowLeft: [-step, 0], ArrowRight: [step, 0], ArrowUp: [0, -step], ArrowDown: [0, step] }[event.code];
      this.nudge(delta[0], delta[1]);
      return true;
    }
    if (event.code === 'KeyQ' || event.code === 'KeyW') {
      const step = event.shiftKey ? ROTATE_FINE_STEP_DEG : ROTATE_STEP_DEG;
      this.rotateBy(event.code === 'KeyQ' ? step : -step);
      return true;
    }
    return false;
  }

  // ---- Cizim ---------------------------------------------------------------------------

  /** Secimi, cerceveyi, tutamaci ve yarim isleri cizer. */
  drawOverlay(ctx, view) {
    let drew = false;
    const corners = this.frameCorners();
    if (!(this.session && this.session.state.rendered) && this.maskCanvas) {
      const { bounds, canvas } = this.maskCanvas;
      ctx.save();
      ctx.imageSmoothingEnabled = false;
      ctx.transform(...multiplyCssMatrices(view.cameraMatrix(), toCssMatrix({ tx: bounds.x0, ty: bounds.y0, theta: 0 })));
      ctx.drawImage(canvas, 0, 0);
      ctx.restore();
      drew = true;
    }
    if (corners) {
      this.drawFrame(ctx, view, corners);
      drew = true;
    }
    return this.drawInProgress(ctx, view) || drew;
  }

  /** Cerceveyi, donme tutamacini, merkezi ve kisa kullanim ipucunu cizer. */
  drawFrame(ctx, view, corners) {
    const screen = corners.map((p) => view.cellToScreen(p.x, p.y));
    ctx.strokeStyle = ACCENT;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    screen.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
    ctx.closePath();
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = ACCENT;
    for (const p of screen) {
      ctx.fillRect(p.x - 3, p.y - 3, 6, 6);
    }
    const handle = this.handleScreen();
    ctx.strokeStyle = ACCENT;
    ctx.beginPath();
    ctx.moveTo(handle.edge.x, handle.edge.y);
    ctx.lineTo(handle.x, handle.y);
    ctx.stroke();
    // Donme tutamaci: cercevenin ustunde yuvarlak, icinde donus oku.
    ctx.beginPath();
    ctx.arc(handle.x, handle.y, HANDLE_RADIUS_PX - 1, 0, 2 * Math.PI);
    ctx.fillStyle = ACCENT;
    ctx.fill();
    ctx.strokeStyle = '#04121c';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(handle.x, handle.y, 4.5, -2.4, 1.2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(handle.x + 5.2, handle.y - 1.6);
    ctx.lineTo(handle.x + 4.8, handle.y + 3);
    ctx.lineTo(handle.x + 0.6, handle.y + 1.8);
    ctx.stroke();
    // Donme merkezi (Ctrl+tik veya panelden degistirilir).
    ctx.strokeStyle = PIVOT_COLOR;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(handle.center.x, handle.center.y, 6, 0, 2 * Math.PI);
    ctx.moveTo(handle.center.x - 10, handle.center.y);
    ctx.lineTo(handle.center.x + 10, handle.center.y);
    ctx.moveTo(handle.center.x, handle.center.y - 10);
    ctx.lineTo(handle.center.x, handle.center.y + 10);
    ctx.stroke();
    this.drawTip(ctx, screen);
  }

  /** Cercevenin altina kisa ipucu (ve donme surerken aci) yazar. */
  drawTip(ctx, screen) {
    const x = Math.min(...screen.map((p) => p.x));
    const y = Math.max(...screen.map((p) => p.y)) + 20;
    let text = 'Sürükle: taşı · üstteki mavi yuvarlak: döndür (Shift: 5°) · Ctrl+tık: dönme merkezi (sarı ✛) · oklar, Q/W';
    if (this.drag && this.drag.type === 'rotate' && this.session) {
      text = `Açı: ${((-this.session.state.theta * 180) / Math.PI).toFixed(1)}°`;
    }
    ctx.font = '12px system-ui, sans-serif';
    const width = ctx.measureText(text).width + 10;
    ctx.fillStyle = 'rgba(15, 20, 28, 0.88)';
    ctx.fillRect(x, y - 14, width, 20);
    ctx.fillStyle = '#e2e8f0';
    ctx.fillText(text, x + 5, y + 1);
  }

  /** Surmekte olan dikdortgeni, kementi ve hizalama noktalarini cizer. */
  drawInProgress(ctx, view) {
    let drew = false;
    const drag = this.drag;
    if (drag && drag.type === 'rect') {
      const points = this.rectCorners(drag.start, drag.end).map(([x, y]) => view.cellToScreen(x, y));
      ctx.strokeStyle = ACCENT;
      ctx.lineWidth = 1.25;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      points.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
      ctx.closePath();
      ctx.stroke();
      ctx.setLineDash([]);
      drew = true;
    }
    if (this.lasso.length > 0) {
      const points = this.lasso.map(([x, y]) => view.cellToScreen(x, y));
      if (this.hover) points.push(view.cellToScreen(this.hover.x, this.hover.y));
      ctx.strokeStyle = ACCENT;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      points.forEach((p, k) => (k === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y)));
      ctx.stroke();
      drew = true;
    }
    if (this.align) {
      ctx.fillStyle = PIVOT_COLOR;
      ctx.font = '12px system-ui, sans-serif';
      this.align.points.forEach((point, k) => {
        const p = view.cellToScreen(point.x, point.y);
        ctx.beginPath();
        ctx.arc(p.x, p.y, 4, 0, 2 * Math.PI);
        ctx.fill();
        ctx.fillText(k < 2 ? `K${k + 1}` : `H${k - 1}`, p.x + 7, p.y - 7);
      });
      drew = true;
    }
    return drew;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükle: seç (Shift ekle, Alt çıkar). Seçimi sürükle: taşı; üstteki yuvarlak tutamaç: döndür; '
      + 'Ctrl+tık: dönme merkezi (sarı artı). Her adım ayrı geri alınır (Ctrl+Z). Ayrıntılar sağ panelde.';
  }
}
