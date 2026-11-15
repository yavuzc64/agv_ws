// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Harita editoru uygulamasi: arayuz olaylarini araclara, gecmise ve sunucuya baglar.
 */

import * as api from './api.mjs';
import { deleteDraft, loadDraft, saveDraft } from './drafts.mjs';
import { EditRecorder, FREE, Grid, OCCUPIED, UNKNOWN, VALUE_NAMES } from './grid.mjs';
import { History } from './history.mjs';
import {
  AlignTool, BrushTool, FillTool, LineTool, PanTool, PolygonTool, RectTool,
} from './tools.mjs';
import { MapView } from './view.mjs';

/** Arac cubugu tanimi: ad, etiket, kisayol ve SVG icerigi; null ayirac. */
const TOOLBAR = [
  { name: 'pan', label: 'El', key: 'H', icon: '<path d="M8 13V5.5a1.5 1.5 0 0 1 3 0V12M11 11.5V4a1.5 1.5 0 0 1 3 0v7.5M14 11.5V5.5a1.5 1.5 0 0 1 3 0V13M17 9.5a1.5 1.5 0 0 1 3 0V15a6 6 0 0 1-6 6h-1.5a6 6 0 0 1-4.9-2.6L4.3 14a1.6 1.6 0 0 1 2.6-1.8L8 13.5"/>' },
  null,
  { name: 'brush', label: 'Fırça', key: 'B', icon: '<path d="M18.4 2.6a2 2 0 0 1 2.9 2.9L12 14.8 9.2 12z"/><path d="M9 12.5c-2 0-3.5 1.6-3.5 3.5 0 1.5-1 2.5-2.5 3 1 1.2 2.6 2 4.5 2 2.5 0 4.5-2 4.5-4.5"/>' },
  { name: 'eraser', label: 'Silgi', key: 'E', icon: '<path d="M7 21h13"/><path d="M5.6 15.6l8.5-8.5a2 2 0 0 1 2.8 0l2.5 2.5a2 2 0 0 1 0 2.8L12 19.8a2 2 0 0 1-1.4.6H8.4a2 2 0 0 1-1.4-.6l-1.4-1.4a2 2 0 0 1 0-2.8z"/><path d="M9 12l5 5"/>' },
  null,
  { name: 'line', label: 'Çizgi', key: 'L', icon: '<path d="M6.5 17.5l11-11"/><circle cx="5" cy="19" r="1.8"/><circle cx="19" cy="5" r="1.8"/>' },
  { name: 'rect', label: 'Dikdörtgen', key: 'R', icon: '<rect x="4" y="6" width="16" height="12" rx="1.5"/>' },
  { name: 'polygon', label: 'Çokgen', key: 'P', icon: '<path d="M12 3l8.5 6.2-3.2 10H6.7L3.5 9.2z"/>' },
  { name: 'fill', label: 'Kova', key: 'G', icon: '<path d="M19 11l-8-8-8.6 8.6a2 2 0 0 0 0 2.8l5.2 5.2a2 2 0 0 0 2.8 0z"/><path d="M5 2l5 5M2 13h15"/><path d="M22 20a2 2 0 1 1-4 0c0-1.6 1.7-2.4 2-4 .3 1.6 2 2.4 2 4z"/>' },
  null,
  { name: 'align', label: 'Hizala', key: 'A', icon: '<path d="M3 20L21 4"/><path d="M3 12h18" stroke-dasharray="2 3"/><path d="M16 4h5v5"/>' },
];

/** Deger kisayollari. */
const VALUE_KEYS = { 1: OCCUPIED, 2: FREE, 3: UNKNOWN };
/** Klavye ve dugmeyle yakinlastirma carpani. */
const ZOOM_STEP = 1.25;
/** Fare tekerlegi hassasiyeti [1/piksel]. */
const WHEEL_ZOOM_RATE = 0.0015;
/** En kalin firca [hucre]. */
const MAX_WIDTH_CELLS = 200;
/** Bildirimlerin ekranda kalma suresi [ms]. */
const TOAST_DURATION_MS = 4500;
/** Dondurme adimi; Shift ile buyuk adim [derece]. */
const ROTATE_STEP_DEG = 1;
const ROTATE_BIG_STEP_DEG = 15;
/** Kaydedilmemis degisikliklerin tarayici taslagina yazilma araligi [ms]. */
const DRAFT_INTERVAL_MS = 30000;
/** Olcum panelinin guncellenme araligi [ms]. */
const PERF_REPORT_MS = 1000;
/** Tarayicida saklanan ayarlarin anahtari. */
const SETTINGS_KEY = 'map_editor.settings.v1';

const $ = (id) => document.getElementById(id);

/** Tarayici deposundan ayarlari okur; depo kapaliysa bos dondurur. */
function loadStoredSettings() {
  try {
    return JSON.parse(localStorage.getItem(SETTINGS_KEY)) || {};
  } catch {
    return {};
  }
}

/** Ayarlari tarayici deposuna yazar; depo kapaliysa sessizce gecer. */
function storeSettings(settings) {
  try {
    localStorage.setItem(SETTINGS_KEY, JSON.stringify(settings));
  } catch {
    // Gizli pencerede depo kapali olabilir; ayarlar yalnizca kolaylik icin.
  }
}

/** Kisa sureli bildirim gosterir. */
function toast(message, kind = 'info') {
  const element = document.createElement('div');
  element.className = `toast ${kind}`;
  element.textContent = message;
  $('toasts').append(element);
  setTimeout(() => element.remove(), TOAST_DURATION_MS);
}

/** Dosya adindan gecerli bir harita kimligi onerir. */
function suggestMapId(fileName) {
  const stem = fileName.replace(/\.ya?ml$/i, '').toLowerCase();
  const cleaned = stem.replace(/[^a-z0-9_-]+/g, '_').replace(/^[^a-z0-9]+/, '');
  return (cleaned || 'harita').slice(0, 64);
}

/** ISO zamanini yerel, okunabilir bicime cevirir. */
function formatTime(iso) {
  if (!iso) {
    return '—';
  }
  return new Date(iso).toLocaleString('tr-TR', { dateStyle: 'short', timeStyle: 'short' });
}

/** Odak bir yazi alanindaysa true; kisayollar orada calismaz. */
function isTypingTarget(target) {
  return target instanceof HTMLElement
    && (target.isContentEditable || ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName));
}

/** Editorun tum durumunu ve arayuz baglantilarini tutar. */
class Editor {
  /** Arayuzu kurar ve haritalari yukler. */
  constructor() {
    const stored = loadStoredSettings();
    this.settings = {
      value: [OCCUPIED, FREE, UNKNOWN].includes(stored.value) ? stored.value : OCCUPIED,
      width: Number.isInteger(stored.width) ? stored.width : 3,
      filled: stored.filled ?? true,
    };
    this.lastMapId = stored.mapId ?? null;
    this.view = new MapView({
      surface: $('map-canvas'),
      layer: $('map-layer'),
      gridCanvas: $('grid-canvas'),
      overlayCanvas: $('overlay-canvas'),
      cursorElement: $('brush-cursor'),
    });
    this.view.drawOverlay = (ctx, view) => Boolean(this.tool && this.tool.drawOverlay(ctx, view));
    this.view.onCameraChange = () => {
      this.updateZoomLabel();
      if (this.tool) {
        this.tool.refreshCursor();
      }
    };
    this.grid = null;
    this.mapId = null;
    this.mapInfo = null;
    this.revision = null;
    this.baseRevision = null;
    this.history = new History();
    this.tools = {
      pan: new PanTool(this),
      brush: new BrushTool(this),
      eraser: new BrushTool(this, { eraser: true }),
      line: new LineTool(this),
      rect: new RectTool(this),
      polygon: new PolygonTool(this),
      fill: new FillTool(this),
      align: new AlignTool(this),
    };
    this.tool = null;
    this.toolName = null;
    this.previousToolName = 'brush';
    this.changeCounter = 0;
    this.draftCounter = 0;
    this.draftSavedAt = null;
    this.restoredOperations = null;
    this.spaceHeld = false;
    this.panDrag = null;
    this.drawingButton = null;
    this.buildToolbar();
    this.bindPanel();
    this.bindTopbar();
    this.bindCanvas();
    this.bindKeyboard();
    this.bindDialogs();
    this.selectTool(this.tools[stored.tool] ? stored.tool : 'brush');
    this.applySettingsToPanel();
    this.updateEditState();
    window.addEventListener('beforeunload', (event) => {
      if (this.history.isDirty()) {
        this.saveDraftNow();
        event.preventDefault();
      }
    });
    document.addEventListener('visibilitychange', () => {
      if (document.visibilityState === 'hidden') {
        this.saveDraftNow();
      }
    });
    setInterval(() => this.saveDraftNow(), DRAFT_INTERVAL_MS);
    if (new URLSearchParams(location.search).has('perf')) {
      this.startPerfMonitor();
    }
    this.refreshMaps(this.lastMapId);
  }

  /**
   * Teshis icin kare suresi ve cizim maliyetini sag ustte gosterir (?perf ile acilir).
   * Kare araligi tarayicinin gercek boyama hizini, cizim suresi bu sayfanin JS payini verir.
   */
  startPerfMonitor() {
    this.inputStats = { events: 0, ms: 0, max: 0 };
    const surface = $('map-canvas');
    const originalMove = this.onPointerMove.bind(this);
    surface.removeEventListener('pointermove', this.boundPointerMove);
    this.boundPointerMove = (event) => {
      const started = performance.now();
      originalMove(event);
      const spent = performance.now() - started;
      this.inputStats.events += 1;
      this.inputStats.ms += spent;
      this.inputStats.max = Math.max(this.inputStats.max, spent);
    };
    surface.addEventListener('pointermove', this.boundPointerMove);
    const panel = document.createElement('div');
    panel.className = 'perf-panel';
    $('stage').append(panel);
    const frames = [];
    let last = performance.now();
    let reported = last;
    const tick = (now) => {
      frames.push(now - last);
      last = now;
      if (now - reported >= PERF_REPORT_MS) {
        const stats = this.view.stats;
        const sorted = [...frames].sort((a, b) => a - b);
        const average = sorted.reduce((sum, v) => sum + v, 0) / sorted.length;
        const worst = sorted[Math.floor(sorted.length * 0.95)];
        const input = this.inputStats;
        panel.textContent = `kare ort ${average.toFixed(1)} ms · p95 ${worst.toFixed(1)} ms · en kötü ${sorted.at(-1).toFixed(0)} ms\n`
          + `olay ${input.events}/sn, işleme ${input.ms.toFixed(1)} ms/sn (en uzun ${input.max.toFixed(1)})\n`
          + `boyama ${stats.paintMs.toFixed(1)} ms/sn · kamera ${stats.cameraUpdates} · önizleme ${stats.overlayDraws}\n`
          + `${navigator.userAgent.match(/(Firefox|Chrome)\/[\d.]+/)?.[0] ?? ''} · dpr ${devicePixelRatio} · ${this.rendererName()}`;
        frames.length = 0;
        this.view.stats = { frames: 0, paintMs: 0, cameraUpdates: 0, overlayDraws: 0 };
        this.inputStats = { events: 0, ms: 0, max: 0 };
        reported = now;
      }
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  }

  // ---- Araclarin kullandigi arayuz -------------------------------------------------

  /** Yeni bir cizim islemi icin kaydedici acar. */
  beginEdit() {
    return new EditRecorder(this.grid);
  }

  /** Kaydedicinin degistirdigi bolgeyi ekrana yansitir. */
  flush(recorder) {
    this.view.updateRegion(recorder.takeDirty());
  }

  /** Islemi gecmise ekler. */
  commit(recorder, operation) {
    this.flush(recorder);
    const entry = recorder.finish(operation);
    if (entry) {
      this.history.push(entry);
      this.changeCounter += 1;
    }
    this.updateEditState();
    this.view.requestRender();
  }

  /** Yeniden cizim ister. */
  requestRender() {
    this.view.requestRender();
  }

  // ---- Arayuz kurulumu --------------------------------------------------------------

  /** Arac cubugu dugmelerini olusturur. */
  buildToolbar() {
    const toolbar = $('toolbar');
    for (const item of TOOLBAR) {
      if (item === null) {
        const separator = document.createElement('div');
        separator.className = 'tool-sep';
        toolbar.append(separator);
        continue;
      }
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'tool-btn';
      button.dataset.tool = item.name;
      button.title = `${item.label} (${item.key})`;
      button.innerHTML = `<svg viewBox="0 0 24 24">${item.icon}</svg><span class="key">${item.key}</span>`;
      button.addEventListener('click', () => this.selectTool(item.name));
      toolbar.append(button);
    }
  }

  /** Sag paneldeki deger, kalinlik ve sekil denetimlerini baglar. */
  bindPanel() {
    for (const button of $('value-picker').querySelectorAll('button')) {
      button.addEventListener('click', () => this.setValue(Number(button.dataset.value)));
    }
    $('width-range').addEventListener('input', (event) => this.setWidth(Number(event.target.value)));
    $('width-number').addEventListener('change', (event) => this.setWidth(Number(event.target.value)));
    for (const button of $('fill-mode').querySelectorAll('button')) {
      button.addEventListener('click', () => this.setFilled(button.dataset.filled === 'true'));
    }
  }

  /** Ust cubuk dugmelerini ve secim kutularini baglar. */
  bindTopbar() {
    $('map-select').addEventListener('change', (event) => this.switchMap(event.target.value));
    $('revision-select').addEventListener('change', (event) => this.switchRevision(event.target.value));
    $('undo-btn').addEventListener('click', () => this.undo());
    $('redo-btn').addEventListener('click', () => this.redo());
    $('save-btn').addEventListener('click', () => this.openSaveDialog());
    $('activate-btn').addEventListener('click', () => this.activate());
    $('new-map-btn').addEventListener('click', () => this.openNewDialog());
    $('import-btn').addEventListener('click', () => this.openImportDialog());
    $('zoom-in-btn').addEventListener('click', () => this.zoomCenter(ZOOM_STEP));
    $('zoom-out-btn').addEventListener('click', () => this.zoomCenter(1 / ZOOM_STEP));
    $('fit-btn').addEventListener('click', () => this.view.fit());
    $('rotate-left-btn').addEventListener('click', (event) =>
      this.rotateBy(-(event.shiftKey ? ROTATE_STEP_DEG : ROTATE_BIG_STEP_DEG)));
    $('rotate-right-btn').addEventListener('click', (event) =>
      this.rotateBy(event.shiftKey ? ROTATE_STEP_DEG : ROTATE_BIG_STEP_DEG));
    $('rotation-label').addEventListener('click', () => this.view.setRotation(0));
    for (const button of $('empty-state').querySelectorAll('button')) {
      button.addEventListener('click', () =>
        (button.dataset.action === 'import' ? this.openImportDialog() : this.openNewDialog()));
    }
  }

  /** Canvas isaretci ve tekerlek olaylarini baglar. */
  bindCanvas() {
    const canvas = $('map-canvas');
    canvas.addEventListener('pointerdown', (event) => this.onPointerDown(event));
    this.boundPointerMove = (event) => this.onPointerMove(event);
    canvas.addEventListener('pointermove', this.boundPointerMove);
    canvas.addEventListener('pointerup', (event) => this.onPointerUp(event));
    canvas.addEventListener('pointercancel', (event) => this.onPointerUp(event));
    canvas.addEventListener('pointerleave', () => this.onPointerLeave());
    canvas.addEventListener('dblclick', () => this.grid && this.tool.onDoubleClick());
    canvas.addEventListener('contextmenu', (event) => event.preventDefault());
    canvas.addEventListener('wheel', (event) => {
      event.preventDefault();
      if (this.grid) {
        const point = this.localPoint(event);
        this.view.zoomAt(point.x, point.y, Math.exp(-event.deltaY * WHEEL_ZOOM_RATE));
      }
    }, { passive: false });
  }

  /** Klavye kisayollarini baglar. */
  bindKeyboard() {
    window.addEventListener('keydown', (event) => this.onKeyDown(event));
    window.addEventListener('keyup', (event) => {
      if (event.key === ' ') {
        this.spaceHeld = false;
        this.updateCursor();
      }
    });
    window.addEventListener('blur', () => {
      this.spaceHeld = false;
      this.updateCursor();
    });
    window.addEventListener('resize', () => this.view.updateCanvasRect());
  }

  /** Diyaloglarin kapatma dugmelerini ve form gonderimlerini baglar. */
  bindDialogs() {
    for (const dialog of document.querySelectorAll('dialog')) {
      for (const button of dialog.querySelectorAll('[data-close]')) {
        button.addEventListener('click', () => dialog.close('cancel'));
      }
    }
    $('save-dialog').querySelector('form').addEventListener('submit', (event) =>
      this.submitDialog(event, $('save-dialog'), () => this.save($('save-note').value)));
    $('new-dialog').querySelector('form').addEventListener('submit', (event) =>
      this.submitDialog(event, $('new-dialog'), () => this.createBlank()));
    $('import-dialog').querySelector('form').addEventListener('submit', (event) =>
      this.submitDialog(event, $('import-dialog'), () => this.importSelected()));
    for (const id of ['new-width', 'new-height', 'new-resolution']) {
      $(id).addEventListener('input', () => this.updateNewSummary());
    }
    $('import-source').addEventListener('change', (event) => {
      $('import-id').value = suggestMapId(event.target.value);
    });
  }

  /** Form gonderimini async isle yurutur; hata olursa diyalogda gosterir. */
  async submitDialog(event, dialog, action) {
    event.preventDefault();
    const errorElement = dialog.querySelector('[data-error]');
    const submit = dialog.querySelector('[type="submit"]');
    errorElement.textContent = '';
    submit.disabled = true;
    try {
      await action();
      dialog.close('ok');
    } catch (error) {
      errorElement.textContent = error.message;
    } finally {
      submit.disabled = false;
    }
  }

  // ---- Ayarlar ----------------------------------------------------------------------

  /** Araci degistirir; yarim kalan isi iptal eder. */
  selectTool(name) {
    if (this.tool) {
      this.tool.cancel();
      this.tool.deactivate();
    }
    if (name === 'align' && this.toolName && this.toolName !== 'align') {
      this.previousToolName = this.toolName;
    }
    this.toolName = name;
    this.tool = this.tools[name];
    for (const button of $('toolbar').querySelectorAll('.tool-btn')) {
      button.classList.toggle('active', button.dataset.tool === name);
    }
    const item = TOOLBAR.find((entry) => entry && entry.name === name);
    $('tool-title').textContent = item.label;
    $('tool-hint').textContent = this.tool.hint();
    this.updateCursor();
    this.persist();
    this.view.requestRender();
  }

  /** Hizala gibi tek seferlik araclardan sonra onceki araca doner. */
  selectPreviousTool() {
    this.selectTool(this.previousToolName);
  }

  /** Gorunumu derece cinsinden dondurur. */
  rotateBy(degrees) {
    this.view.setRotation(this.view.rotation + (degrees * Math.PI) / 180);
  }

  /** Yazilacak hucre degerini secer. */
  setValue(value) {
    this.settings.value = value;
    this.applySettingsToPanel();
  }

  /** Firca ve cizgi kalinligini [hucre] ayarlar. */
  setWidth(width) {
    if (!Number.isFinite(width)) {
      return;
    }
    this.settings.width = Math.min(MAX_WIDTH_CELLS, Math.max(1, Math.round(width)));
    this.applySettingsToPanel();
  }

  /** Dikdortgen ve cokgenin dolu mu cerceve mi cizilecegini secer. */
  setFilled(filled) {
    this.settings.filled = filled;
    this.applySettingsToPanel();
  }

  /** Ayarlari panel denetimlerine yansitir ve saklar. */
  applySettingsToPanel() {
    for (const button of $('value-picker').querySelectorAll('button')) {
      button.classList.toggle('active', Number(button.dataset.value) === this.settings.value);
    }
    $('width-range').value = String(Math.min(this.settings.width, Number($('width-range').max)));
    $('width-number').value = String(this.settings.width);
    const resolution = this.view.meta ? this.view.meta.resolution : null;
    $('width-meters').textContent = resolution
      ? `${this.settings.width} hücre = ${(this.settings.width * resolution).toFixed(2)} m`
      : `${this.settings.width} hücre`;
    for (const button of $('fill-mode').querySelectorAll('button')) {
      button.classList.toggle('active', (button.dataset.filled === 'true') === this.settings.filled);
    }
    this.persist();
    if (this.tool) {
      this.tool.refreshCursor();
    }
    this.view.requestRender();
  }

  /** Arac ve ayarlari tarayicida saklar. */
  persist() {
    storeSettings({ ...this.settings, tool: this.toolName, mapId: this.mapId ?? this.lastMapId });
  }

  // ---- Isaretci ve klavye -----------------------------------------------------------

  /** Olayin canvas'a gore CSS piksel konumu. */
  localPoint(event) {
    const rect = this.view.canvasRect;
    return { x: event.clientX - rect.left, y: event.clientY - rect.top };
  }

  /** Arac olayi: tamsayi hucre ve ekran konumu. */
  toolArgs(event) {
    const point = this.localPoint(event);
    const cell = this.view.screenToCell(point.x, point.y);
    return [
      { x: Math.floor(cell.x), y: Math.floor(cell.y), shift: event.shiftKey, point: cell },
      { button: event.button, shift: event.shiftKey, screenX: point.x, screenY: point.y },
    ];
  }

  /** Basma: orta tus veya Bosluk ile kaydirma, aksi halde arac. */
  onPointerDown(event) {
    if (!this.grid) {
      return;
    }
    $('map-canvas').setPointerCapture(event.pointerId);
    if (event.button === 1 || (event.button === 0 && this.spaceHeld)) {
      event.preventDefault();
      this.panDrag = this.localPoint(event);
      this.updateCursor();
      return;
    }
    const isPolygonFinish = event.button === 2 && this.toolName === 'polygon';
    if (event.button !== 0 && !isPolygonFinish) {
      return;
    }
    this.drawingButton = event.button;
    this.tool.onDown(...this.toolArgs(event));
  }

  /** Hareket: durum cubugu, kaydirma veya arac. */
  onPointerMove(event) {
    if (!this.grid) {
      return;
    }
    const [cell, args] = this.toolArgs(event);
    this.scheduleCursorStatus(cell);
    if (this.panDrag) {
      this.view.panBy(args.screenX - this.panDrag.x, args.screenY - this.panDrag.y);
      this.panDrag = { x: args.screenX, y: args.screenY };
      return;
    }
    this.tool.onMove(cell, args);
  }

  /** Birakma: kaydirmayi veya arac islemini bitirir. */
  onPointerUp(event) {
    if (this.panDrag) {
      this.panDrag = null;
      this.updateCursor();
      return;
    }
    if (this.drawingButton === null || !this.grid) {
      return;
    }
    this.drawingButton = null;
    this.tool.onUp(...this.toolArgs(event));
  }

  /** Imlec canvas'tan cikinca firca onizlemesini gizler. */
  onPointerLeave() {
    this.pendingStatusCell = null;
    if (this.tool && 'hover' in this.tool && this.drawingButton === null) {
      this.tool.hover = null;
      this.tool.refreshCursor();
      this.view.requestRender();
    }
    $('status-world').textContent = 'x —  y —';
    $('status-cell').textContent = '';
    $('status-value').textContent = '';
  }

  /** Kisayollari isler. */
  onKeyDown(event) {
    if (isTypingTarget(event.target) || document.querySelector('dialog[open]')) {
      return;
    }
    const ctrl = event.ctrlKey || event.metaKey;
    const key = event.key.toLowerCase();
    if (ctrl && key === 'z') {
      event.preventDefault();
      if (event.shiftKey) {
        this.redo();
      } else {
        this.undo();
      }
      return;
    }
    if (ctrl && (key === 'y' || key === 's')) {
      event.preventDefault();
      if (key === 'y') {
        this.redo();
      } else {
        this.openSaveDialog();
      }
      return;
    }
    if (event.key === ' ') {
      event.preventDefault();
      if (!this.spaceHeld) {
        this.spaceHeld = true;
        this.updateCursor();
      }
      return;
    }
    if (this.tool && this.tool.onKey(event)) {
      event.preventDefault();
      return;
    }
    if (ctrl || event.altKey) {
      return;
    }
    if (event.code === 'Comma' || event.code === 'Period') {
      event.preventDefault();
      const step = event.shiftKey ? ROTATE_BIG_STEP_DEG : ROTATE_STEP_DEG;
      this.rotateBy(event.code === 'Comma' ? -step : step);
      return;
    }
    this.handlePlainKey(event, key);
  }

  /** Degistiricisiz tek tus kisayollari. */
  handlePlainKey(event, key) {
    const toolItem = TOOLBAR.find((item) => item && item.key.toLowerCase() === key);
    if (toolItem) {
      this.selectTool(toolItem.name);
    } else if (VALUE_KEYS[key] !== undefined) {
      this.setValue(VALUE_KEYS[key]);
    } else if (key === '[') {
      this.setWidth(this.settings.width - 1);
    } else if (key === ']') {
      this.setWidth(this.settings.width + 1);
    } else if (key === 'x') {
      this.setFilled(!this.settings.filled);
    } else if (key === 'f') {
      this.view.fit();
    } else if (key === '0') {
      this.view.setRotation(0);
    } else if (key === '+' || key === '=') {
      this.zoomCenter(ZOOM_STEP);
    } else if (key === '-') {
      this.zoomCenter(1 / ZOOM_STEP);
    } else {
      return;
    }
    event.preventDefault();
  }

  /** Canvas imlecini arac ve kaydirma durumuna gore ayarlar. */
  updateCursor() {
    const canvas = $('map-canvas');
    if (this.panDrag) {
      canvas.style.cursor = 'grabbing';
    } else if (this.spaceHeld) {
      canvas.style.cursor = 'grab';
    } else {
      canvas.style.cursor = this.tool ? this.tool.cursor : 'default';
    }
  }

  /** Ekran merkezine gore yakinlastirir. */
  zoomCenter(factor) {
    const { width, height } = this.view.viewportSize();
    this.view.zoomAt(width / 2, height / 2, factor);
  }

  // ---- Durum gostergeleri -----------------------------------------------------------

  /** Durum cubugu guncellemesini bir sonraki kareye birakir; karede en fazla bir DOM yazimi. */
  scheduleCursorStatus(cell) {
    const pending = this.pendingStatusCell;
    this.pendingStatusCell = cell;
    if (pending === undefined || pending === null) {
      requestAnimationFrame(() => {
        const latest = this.pendingStatusCell;
        this.pendingStatusCell = null;
        if (latest && this.grid) {
          this.updateCursorStatus(latest);
        }
      });
    }
  }

  /** Imlecin dunya konumunu, hucresini ve degerini gosterir. */
  updateCursorStatus(cell) {
    const world = this.view.cellToWorld(cell.x + 0.5, cell.y + 0.5);
    $('status-world').textContent = `x ${world.x.toFixed(2)}  y ${world.y.toFixed(2)} m`;
    const value = this.grid.get(cell.x, cell.y);
    if (value < 0) {
      $('status-cell').textContent = 'harita dışı';
      $('status-value').textContent = '';
      return;
    }
    $('status-cell').textContent = `hücre ${cell.x}, ${cell.y}`;
    $('status-value').textContent = VALUE_NAMES[value] ?? `değer ${value}`;
  }

  /** Tarayicinin grafik yolunu (WebGL renderer adi) verir; yazilimsal ciziciyi teshis icin. */
  rendererName() {
    if (this.cachedRenderer === undefined) {
      try {
        const gl = document.createElement('canvas').getContext('webgl');
        const info = gl && gl.getExtension('WEBGL_debug_renderer_info');
        this.cachedRenderer = info ? gl.getParameter(info.UNMASKED_RENDERER_WEBGL) : 'webgl yok';
      } catch {
        this.cachedRenderer = 'bilinmiyor';
      }
    }
    return this.cachedRenderer.slice(0, 60);
  }

  /** Yakinlik etiketini gunceller (yuzde 100 = hucre basina 1 piksel). */
  updateZoomLabel() {
    $('zoom-label').textContent = `${Math.round(this.view.scale * 100)}%`;
    const degrees = (this.view.rotation * 180) / Math.PI;
    $('rotation-label').textContent = `${degrees.toFixed(Number.isInteger(+degrees.toFixed(1)) ? 0 : 1)}°`;
    $('rotation-label').classList.toggle('rotated', this.view.isRotated());
  }

  /** Geri al/yinele/kaydet/etkinlestir dugmelerini ve kayit durumunu gunceller. */
  updateEditState() {
    const loaded = this.grid !== null;
    const dirty = loaded && this.history.isDirty();
    $('undo-btn').disabled = !loaded || !this.history.canUndo();
    $('redo-btn').disabled = !loaded || !this.history.canRedo();
    $('save-btn').disabled = !dirty;
    const isActive = this.mapInfo && this.mapInfo.active === this.revision;
    $('activate-btn').disabled = !loaded || dirty || isActive;
    $('active-badge').hidden = !loaded || !isActive;
    const status = $('status-dirty');
    const draftNote = dirty && this.draftSavedAt
      ? ` · taslak ${this.draftSavedAt.toLocaleTimeString('tr-TR', { hour: '2-digit', minute: '2-digit' })}`
      : '';
    status.textContent = !loaded ? '' : dirty ? `● kaydedilmedi${draftNote}` : '✓ kayıtlı';
    status.className = dirty ? 'dirty' : 'clean';
    document.title = `${dirty ? '• ' : ''}Harita Editörü${this.mapId ? ` — ${this.mapId}` : ''}`;
  }

  /** Yuklu revizyonun bilgilerini panelde gosterir. */
  updateRevisionInfo() {
    const info = $('revision-info');
    info.replaceChildren();
    const record = this.mapInfo && this.mapInfo.revisions.find((r) => r.revision === this.revision);
    if (!record) {
      return;
    }
    const rows = [
      ['Yüklü', record.revision],
      ['Üst', record.parent ?? '—'],
      ['Tarih', formatTime(record.created)],
      ['Not', record.note || '—'],
      ['Etkin', this.mapInfo.active ?? '—'],
      ['En son', this.mapInfo.latest],
    ];
    if (record.branched) {
      rows.push(['Dal', 'evet (eski bir revizyondan kaydedildi)']);
    }
    for (const [term, value] of rows) {
      const dt = document.createElement('dt');
      dt.textContent = term;
      const dd = document.createElement('dd');
      dd.textContent = value;
      info.append(dt, dd);
    }
  }

  /** Harita boyutunu durum cubugunda gosterir. */
  updateMapStatus() {
    const { width, height } = this.grid;
    const resolution = this.view.meta.resolution;
    $('status-map').textContent = `${width}×${height} hücre · `
      + `${(width * resolution).toFixed(2)}×${(height * resolution).toFixed(2)} m · ${resolution} m/hücre`;
  }

  // ---- Harita ve revizyon yukleme ---------------------------------------------------

  /** Kaydedilmemis degisiklik varsa kullanicidan onay ister. */
  async confirmDiscard() {
    if (!this.history.isDirty()) {
      return true;
    }
    return this.confirm('Kaydedilmemiş değişiklikler',
      'Bu haritada kaydedilmemiş değişiklikler var. Devam edersen kaybolacaklar.', 'Değişiklikleri at');
  }

  /** Harita listesini yeniler ve istenen haritayi acar. */
  async refreshMaps(preferredId = null) {
    let data;
    try {
      data = await api.listMaps();
    } catch (error) {
      toast(error.message, 'error');
      return;
    }
    this.importable = data.importable;
    $('maps-dir-label').textContent = `Harita klasörü: ${data.maps_dir}`;
    const select = $('map-select');
    select.replaceChildren(...data.maps.map((map) => new Option(map.id, map.id)));
    select.disabled = data.maps.length === 0;
    $('empty-state').hidden = data.maps.length > 0;
    if (data.maps.length === 0) {
      return;
    }
    const ids = data.maps.map((map) => map.id);
    const id = ids.includes(preferredId) ? preferredId : ids[0];
    select.value = id;
    await this.openMap(id);
  }

  /** Harita secim kutusundan gelen degisikligi uygular. */
  async switchMap(mapId) {
    if (!(await this.confirmDiscard())) {
      $('map-select').value = this.mapId;
      return;
    }
    await this.openMap(mapId);
  }

  /** Revizyon secim kutusundan gelen degisikligi uygular. */
  async switchRevision(revision) {
    if (!(await this.confirmDiscard())) {
      $('revision-select').value = this.revision;
      return;
    }
    await this.loadRevision(revision);
  }

  /** Haritanin bilgisini alir ve etkin (yoksa en son) revizyonu yukler. */
  async openMap(mapId, revision = null) {
    try {
      this.mapInfo = await api.getMap(mapId);
    } catch (error) {
      toast(error.message, 'error');
      return;
    }
    if (this.mapId !== mapId) {
      this.view.rotation = 0;
      if (this.mapId) {
        // Onceki haritanin degisiklikleri kullanici onayiyla birakildi.
        await deleteDraft(this.mapId);
      }
    }
    this.mapId = mapId;
    this.lastMapId = mapId;
    this.persist();
    const draft = await loadDraft(mapId);
    if (draft && await this.offerDraft(draft)) {
      return;
    }
    await this.loadRevision(revision ?? this.mapInfo.active ?? this.mapInfo.latest);
  }

  /** Tarayicida kalan taslagi geri yuklemeyi onerir; yuklenirse true doner. */
  async offerDraft(draft) {
    const known = this.mapInfo.revisions.some((record) => record.revision === draft.parent);
    const ok = known && await this.confirm('Kaydedilmemiş taslak bulundu',
      `${this.mapId} için ${formatTime(draft.savedAt)} tarihli, ${draft.parent} üzerinde yapılmış `
      + 'kaydedilmemiş bir taslak var. Geri yüklensin mi?',
      'Taslağı geri yükle', 'Taslağı sil');
    if (!ok) {
      await deleteDraft(this.mapId);
      return false;
    }
    await this.loadRevision(draft.parent);
    if (!this.grid || this.grid.width !== draft.width || this.grid.height !== draft.height) {
      toast('Taslak bu revizyonla uyuşmuyor, yüklenmedi.', 'error');
      return true;
    }
    this.grid.data.set(draft.data);
    this.view.updateRegion({ x0: 0, y0: 0, x1: this.grid.width - 1, y1: this.grid.height - 1 });
    this.baseRevision = draft.baseRevision;
    this.restoredOperations = draft.operations;
    this.history.markUnsaved();
    // loadRevision taslagi sildi; geri yuklenen durum hemen yeniden yazilir.
    this.draftCounter = -1;
    await this.saveDraftNow();
    toast('Taslak geri yüklendi. Kaydet ile revizyon olarak saklayabilirsin.', 'success');
    return true;
  }

  /** Kaydedilmemis degisiklik varsa ve son taslaktan beri degistiyse taslagi yazar. */
  async saveDraftNow() {
    if (!this.grid || !this.history.isDirty() || this.changeCounter === this.draftCounter) {
      return;
    }
    const counter = this.changeCounter;
    const savedAt = new Date();
    const result = await saveDraft({
      mapId: this.mapId,
      parent: this.revision,
      baseRevision: this.baseRevision,
      savedAt: savedAt.toISOString(),
      width: this.grid.width,
      height: this.grid.height,
      data: this.grid.data.slice(),
      operations: this.collectOperations(),
    });
    if (result !== null) {
      this.draftCounter = counter;
      this.draftSavedAt = savedAt;
      this.updateEditState();
    }
  }

  /** Yuklenen temel revizyondan bu yana yapilan islemleri (taslaktan gelenler dahil) verir. */
  collectOperations() {
    const current = this.history.operations();
    const restored = this.restoredOperations;
    return {
      base_revision: this.baseRevision,
      complete: current.complete && (!restored || restored.complete),
      operations: [...(restored ? restored.operations : []), ...current.operations],
    };
  }

  /** Revizyon secim kutusunu harita bilgisine gore doldurur. */
  fillRevisionSelect() {
    const select = $('revision-select');
    const options = [...this.mapInfo.revisions].reverse().map((record) => {
      const marks = [];
      if (record.revision === this.mapInfo.active) marks.push('★');
      if (record.branched) marks.push('dal');
      const note = record.note ? ` — ${record.note.slice(0, 40)}` : '';
      const label = `${record.revision}${note}${marks.length ? `  (${marks.join(', ')})` : ''}`;
      return new Option(label, record.revision);
    });
    select.replaceChildren(...options);
    select.disabled = false;
    select.value = this.revision;
  }

  /** Revizyonun piksellerini indirir ve duzenlemeye acar; gecmis sifirlanir. */
  async loadRevision(revision) {
    let data;
    try {
      data = await api.getRevision(this.mapId, revision);
    } catch (error) {
      toast(error.message, 'error');
      return;
    }
    if (this.tool) {
      this.tool.cancel();
    }
    // Acik bir yukleme kaydedilmemis durumu birakir (kullanici onaylamistir).
    await deleteDraft(this.mapId);
    this.grid = new Grid(data.width, data.height, api.base64ToBytes(data.pixels_b64));
    this.revision = revision;
    this.baseRevision = revision;
    this.history = new History();
    this.history.markSaved();
    this.restoredOperations = null;
    this.draftSavedAt = null;
    this.changeCounter = 0;
    this.draftCounter = 0;
    this.view.setMap(this.grid, data.meta);
    if (Math.abs(data.meta.origin[2]) > 1e-9) {
      toast('Bu haritanın origin yaw değeri 0 değil; koordinat göstergesi dönüşü hesaba katmaz.',
        'warning');
    }
    this.fillRevisionSelect();
    this.updateRevisionInfo();
    this.updateMapStatus();
    this.applySettingsToPanel();
    this.updateEditState();
  }

  // ---- Duzenleme --------------------------------------------------------------------

  /** Son islemi geri alir. */
  undo() {
    if (!this.grid) {
      return;
    }
    this.tool.cancel();
    this.view.updateRegion(this.history.undo(this.grid));
    this.changeCounter += 1;
    this.updateEditState();
  }

  /** Geri alinan islemi yineler. */
  redo() {
    if (!this.grid) {
      return;
    }
    this.view.updateRegion(this.history.redo(this.grid));
    this.changeCounter += 1;
    this.updateEditState();
  }

  // ---- Kaydetme ve etkinlestirme ----------------------------------------------------

  /** Kaydet diyalogunu acar. */
  openSaveDialog() {
    if (!this.grid || !this.history.isDirty()) {
      return;
    }
    $('save-parent').textContent = `Üst revizyon: ${this.revision}. Eski revizyonlar silinmez.`;
    const warning = $('save-branch-warning');
    warning.hidden = this.mapInfo.latest === this.revision;
    warning.textContent = `En son revizyon ${this.mapInfo.latest}. Bu kayıt ${this.revision} `
      + 'üzerinden bir dal olarak saklanacak; aradaki revizyonlardaki değişiklikler bu kayıtta yer almaz.';
    $('save-note').value = '';
    $('save-dialog').querySelector('[data-error]').textContent = '';
    $('save-dialog').showModal();
    $('save-note').focus();
  }

  /** Izgarayi yeni revizyon olarak kaydeder. */
  async save(note) {
    const record = await api.saveRevision(this.mapId, {
      parent: this.revision,
      note,
      width: this.grid.width,
      height: this.grid.height,
      pixels_b64: api.bytesToBase64(this.grid.data),
      operations: this.collectOperations(),
    });
    this.history.markSaved();
    await deleteDraft(this.mapId);
    this.draftSavedAt = null;
    this.revision = record.revision;
    this.mapInfo = await api.getMap(this.mapId);
    this.fillRevisionSelect();
    this.updateRevisionInfo();
    this.updateEditState();
    if (record.branched) {
      toast(`${record.revision} dal olarak kaydedildi.`, 'warning');
    } else {
      toast(`${record.revision} kaydedildi.`, 'success');
    }
  }

  /** Yuklu revizyonu navigasyonun kullanacagi harita yapar. */
  async activate() {
    if (!this.grid || this.history.isDirty()) {
      return;
    }
    const ok = await this.confirm(`${this.revision} etkinleştirilsin mi?`,
      `Nav2'nin okuduğu ${this.mapId}/map.yaml bu revizyona yönlendirilecek. `
      + 'Çalışan navigasyon yeni haritayı bir sonraki açılışında kullanır. Eski revizyonlar silinmez.',
      'Etkinleştir');
    if (!ok) {
      return;
    }
    try {
      const result = await api.activateRevision(this.mapId, this.revision);
      this.mapInfo = await api.getMap(this.mapId);
      this.fillRevisionSelect();
      this.updateRevisionInfo();
      this.updateEditState();
      toast(`${result.revision} etkin. Nav2 haritası: ${result.nav_yaml}`, 'success');
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  // ---- Yeni harita ve ice aktarma ---------------------------------------------------

  /** Bos harita diyalogunu acar. */
  async openNewDialog() {
    if (!(await this.confirmDiscard())) {
      return;
    }
    $('new-dialog').querySelector('[data-error]').textContent = '';
    this.updateNewSummary();
    $('new-dialog').showModal();
    $('new-id').focus();
  }

  /** Bos harita boyutunu hucre ve bellek olarak ozetler. */
  updateNewSummary() {
    const resolution = Number($('new-resolution').value);
    const cols = Math.ceil(Number($('new-width').value) / resolution);
    const rows = Math.ceil(Number($('new-height').value) / resolution);
    $('new-summary').textContent = Number.isFinite(cols * rows) && resolution > 0
      ? `${cols} × ${rows} hücre (${((cols * rows) / 1e6).toFixed(2)} milyon)`
      : '';
  }

  /** Bos haritayi olusturur ve acar. */
  async createBlank() {
    const mapId = $('new-id').value.trim();
    await api.createBlankMap({
      map_id: mapId,
      width_m: Number($('new-width').value),
      height_m: Number($('new-height').value),
      resolution: Number($('new-resolution').value),
      fill: $('new-fill').value,
    });
    this.history = new History();
    await this.refreshMaps(mapId);
    toast(`${mapId} oluşturuldu.`, 'success');
  }

  /** Ice aktarma diyalogunu kokteki dosyalarla acar. */
  async openImportDialog() {
    if (!(await this.confirmDiscard())) {
      return;
    }
    const files = this.importable ?? [];
    if (files.length === 0) {
      toast('Harita klasörünün kökünde içe aktarılacak .yaml dosyası yok.', 'warning');
      return;
    }
    $('import-source').replaceChildren(...files.map((name) => new Option(name, name)));
    $('import-id').value = suggestMapId(files[0]);
    $('import-dialog').querySelector('[data-error]').textContent = '';
    $('import-dialog').showModal();
  }

  /** Secili dosyayi kopyalayarak ice aktarir ve acar. */
  async importSelected() {
    const mapId = $('import-id').value.trim();
    await api.importMap($('import-source').value, mapId);
    this.history = new History();
    await this.refreshMaps(mapId);
    toast(`${mapId} içe aktarıldı (kopya).`, 'success');
  }

  /** Onay diyalogu gosterir; Tamam'a basilirsa true doner. */
  confirm(title, message, okLabel = 'Tamam', cancelLabel = 'Vazgeç') {
    const dialog = $('confirm-dialog');
    $('confirm-title').textContent = title;
    $('confirm-message').textContent = message;
    $('confirm-ok').textContent = okLabel;
    $('confirm-cancel').textContent = cancelLabel;
    dialog.returnValue = '';
    dialog.showModal();
    return new Promise((resolve) => {
      dialog.addEventListener('close', () => resolve(dialog.returnValue === 'ok'), { once: true });
      dialog.querySelector('form').onsubmit = (event) => {
        event.preventDefault();
        dialog.close('ok');
      };
    });
  }
}

window.mapEditor = new Editor();
