// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Harita editoru uygulamasi: arayuz olaylarini araclara, gecmise ve sunucuya baglar.
 */

import { groupByFloor, renderFloorBar } from './ui/floor_bar.mjs';
import * as api from './api.mjs';
import { AnalysisPanel } from './ui/analysis_panel.mjs';
import {
  FootprintTool, OutsideTool, ProtectTool, SeedTool, WallTool,
} from './ui/analysis_tools.mjs';
import { deleteDraft, loadDraft, saveDraft } from './drafts.mjs';
import { canUndoLinked, DOCUMENT_FIELDS, MapDocument } from './document.mjs';
import { MirrorRecorder } from './mirror.mjs';
import {
  checkCanvasRect, clampRectToGrid, croppedMeta, expandedRect, innerAreaRect, knownAreaRect, resizeGrid,
} from './canvas.mjs';
import { hasCanonicalValues, labelsFromPixels } from './filters/labels.mjs';
import { EditRecorder, FREE, Grid, OCCUPIED, UNKNOWN, VALUE_NAMES } from './grid.mjs';
import {
  AlignTool, BrushTool, EllipseTool, FillTool, LineTool, PanTool, PolygonTool, RectTool, SelectTool,
  ZonePolygonTool, ZoneRectTool,
} from './tools.mjs';
import { MapView } from './view.mjs';
import { MeasureListView, MeasureStore, MeasureTool } from './ui/measure_tool.mjs';
import { CellSelectionTool } from './ui/selection_tool.mjs';
import { CompareController } from './ui/compare.mjs';
import { DocTabs } from './ui/doc_tabs.mjs';
import { RefAlignTool } from './ui/ref_align_tool.mjs';
import { WaypointController } from './ui/waypoint_panel.mjs';
import { WaypointTool } from './ui/waypoint_tool.mjs';
import { OriginTool } from './ui/origin_tool.mjs';
import { cloneWaypoints } from './waypoints.mjs';
import { multiplyCssMatrices, toCssMatrix } from './transform2d.mjs';
import {
  cloneZones, findLayer, findZone, LAYER_PRESETS, makeLayerId, makeZoneId,
  parsePropertyValue, polygonArea,
} from './zones.mjs';

/** Ayni anda acik tutulabilecek harita sayisi (her biri izgara + baseline bellegi tutar). */
const MAX_OPEN_DOCS = 4;

/** Arac cubugu tanimi: ad, etiket, kisayol ve SVG icerigi; null ayirac. */
const TOOLBAR = [
  { name: 'pan', label: 'El', key: 'H', icon: '<path d="M8 13V5.5a1.5 1.5 0 0 1 3 0V12M11 11.5V4a1.5 1.5 0 0 1 3 0v7.5M14 11.5V5.5a1.5 1.5 0 0 1 3 0V13M17 9.5a1.5 1.5 0 0 1 3 0V15a6 6 0 0 1-6 6h-1.5a6 6 0 0 1-4.9-2.6L4.3 14a1.6 1.6 0 0 1 2.6-1.8L8 13.5"/>' },
  null,
  { name: 'cellselect', mode: 'pixel', label: 'Seç ve dönüştür', key: 'J', icon: '<rect x="4" y="5" width="11" height="11" stroke-dasharray="3 2.5"/><path d="M13 13l7 3-3 1-1 3z"/>' },
  { name: 'brush', mode: 'pixel', label: 'Fırça', key: 'B', icon: '<path d="M18.4 2.6a2 2 0 0 1 2.9 2.9L12 14.8 9.2 12z"/><path d="M9 12.5c-2 0-3.5 1.6-3.5 3.5 0 1.5-1 2.5-2.5 3 1 1.2 2.6 2 4.5 2 2.5 0 4.5-2 4.5-4.5"/>' },
  { name: 'eraser', mode: 'pixel', label: 'Silgi', key: 'E', icon: '<path d="M7 21h13"/><path d="M5.6 15.6l8.5-8.5a2 2 0 0 1 2.8 0l2.5 2.5a2 2 0 0 1 0 2.8L12 19.8a2 2 0 0 1-1.4.6H8.4a2 2 0 0 1-1.4-.6l-1.4-1.4a2 2 0 0 1 0-2.8z"/><path d="M9 12l5 5"/>' },
  null,
  { name: 'line', mode: 'pixel', label: 'Çizgi', key: 'L', icon: '<path d="M6.5 17.5l11-11"/><circle cx="5" cy="19" r="1.8"/><circle cx="19" cy="5" r="1.8"/>' },
  { name: 'rect', mode: 'pixel', label: 'Dikdörtgen', key: 'R', icon: '<rect x="4" y="6" width="16" height="12" rx="1.5"/>' },
  { name: 'polygon', mode: 'pixel', label: 'Çokgen', key: 'P', icon: '<path d="M12 3l8.5 6.2-3.2 10H6.7L3.5 9.2z"/>' },
  { name: 'ellipse', mode: 'pixel', label: 'Elips / daire', key: 'K', icon: '<ellipse cx="12" cy="12" rx="9" ry="6"/>' },
  { name: 'fill', mode: 'pixel', label: 'Kova', key: 'G', icon: '<path d="M19 11l-8-8-8.6 8.6a2 2 0 0 0 0 2.8l5.2 5.2a2 2 0 0 0 2.8 0z"/><path d="M5 2l5 5M2 13h15"/><path d="M22 20a2 2 0 1 1-4 0c0-1.6 1.7-2.4 2-4 .3 1.6 2 2.4 2 4z"/>' },
  null,
  { name: 'select', label: 'Bölge seç', key: 'V', mode: 'zone', zone: true, icon: '<path d="M5 3l14 8-6 1.5L10 19z"/>' },
  { name: 'zone-polygon', label: 'Bölge çokgeni', key: 'P', mode: 'zone', zone: true, icon: '<path d="M12 3l8.5 6.2-3.2 10H6.7L3.5 9.2z" stroke-dasharray="3 2.5"/><circle cx="12" cy="3" r="1.6"/><circle cx="20.5" cy="9.2" r="1.6"/><circle cx="3.5" cy="9.2" r="1.6"/>' },
  { name: 'zone-rect', label: 'Bölge dikdörtgeni', key: 'R', mode: 'zone', zone: true, icon: '<rect x="4" y="6" width="16" height="12" rx="1" stroke-dasharray="3 2.5"/><circle cx="4" cy="6" r="1.6"/><circle cx="20" cy="18" r="1.6"/>' },
  { name: 'waypoint', label: 'Nokta (hedef / ara nokta)', key: 'W', mode: 'zone', zone: true, icon: '<path d="M12 21s-6.5-6-6.5-11a6.5 6.5 0 0 1 13 0c0 5-6.5 11-6.5 11z"/><circle cx="12" cy="10" r="2.3"/>' },
  null,
  { name: 'protect', label: 'Koruma fırçası (filtreden hariç tut)', key: 'K', mode: 'analysis', icon: '<path d="M12 3l7 3v5c0 5-3 8-7 10-4-2-7-5-7-10V6z"/>' },
  { name: 'seed', label: 'İç alan noktası (F4)', key: 'T', mode: 'analysis', icon: '<circle cx="12" cy="12" r="3"/><path d="M12 3v4M12 17v4M3 12h4M17 12h4"/>' },
  { name: 'outside', label: 'Dış nokta (F4 sızıntı yolu)', key: 'D', mode: 'analysis', icon: '<circle cx="12" cy="12" r="7" stroke-dasharray="3 3"/><path d="M9 9l6 6M15 9l-6 6"/>' },
  { name: 'wall', label: 'Sanal duvar (F3)', key: 'S', mode: 'analysis', icon: '<path d="M4 18L20 6"/><path d="M4 14v8M20 2v8"/>' },
  { name: 'footprint', label: 'Robot footprint imleci', key: 'Y', mode: 'analysis', icon: '<rect x="5" y="5" width="14" height="14" rx="1"/><circle cx="12" cy="12" r="9" stroke-dasharray="2 3"/>' },
  null,
  { name: 'refalign', label: 'Referans hizala', key: '', hidden: true, icon: '' },
  { name: 'measure', label: 'Ölç', key: 'O', icon: '<path d="M3 17L17 3l4 4L7 21z"/><path d="M7 13l2 2M10 10l2 2M13 7l2 2"/>' },
  { name: 'origin', label: 'Origin ve yön: haritayı dünyaya göre taşı/döndür (tek harita)', key: 'Q', icon: '<path d="M5 19V5" stroke="#22c55e"/><path d="M5 19h14" stroke="#ef4444"/><circle cx="5" cy="19" r="2.2"/><path d="M14 6a6 6 0 0 1 4 4"/><path d="M18 6v4h-4"/>' },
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
/** Sag panel genisligi: saklama anahtari, sinirlar [piksel] ve pencereye oran. */
const PANEL_WIDTH_KEY = 'map_editor.panelWidth.v1';
const PANEL_MIN_WIDTH = 240;
const PANEL_DEFAULT_WIDTH = 300;
const PANEL_MAX_RATIO = 0.7;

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

/** Bolge araclarinin adlari; bunlar seciliyken aktif katman one cikarilir. */
const ZONE_TOOLS = ['select', 'zone-polygon', 'zone-rect'];
const EYE_ICON = '<path d="M2 12s3.5-7 10-7 10 7 10 7-3.5 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/>';
const EYE_OFF_ICON = '<path d="M3 3l18 18"/><path d="M10.6 5.1A10 10 0 0 1 12 5c6.5 0 10 7 10 7a17 17 0 0 1-3.2 4.2M6.6 6.6A17 17 0 0 0 2 12s3.5 7 10 7a9.7 9.7 0 0 0 5.4-1.6"/>';
const EDIT_ICON = '<path d="M4 20h4L19 9l-4-4L4 16z"/><path d="M13.5 6.5l4 4"/>';
const REMOVE_ICON = '<path d="M6 6l12 12M18 6L6 18"/>';

/** SVG simgeli kucuk dugme olusturur. */
function iconButton(icon, title) {
  const button = document.createElement('button');
  button.type = 'button';
  button.className = 'icon-btn';
  button.title = title;
  button.innerHTML = `<svg viewBox="0 0 24 24">${icon}</svg>`;
  return button;
}

/** Ozellik duzenleyicisine anahtar/deger satiri ekler; degisince onChange cagrilir. */
function addPropertyRow(container, key, value, onChange = null, focus = true) {
  const row = document.createElement('div');
  row.className = 'prop-row';
  const keyInput = document.createElement('input');
  keyInput.placeholder = 'anahtar';
  keyInput.value = key;
  const valueInput = document.createElement('input');
  valueInput.placeholder = 'değer';
  valueInput.value = value === undefined || value === null ? '' : String(value);
  const remove = iconButton(REMOVE_ICON, 'Özelliği sil');
  remove.addEventListener('click', () => {
    row.remove();
    if (onChange) onChange();
  });
  if (onChange) {
    keyInput.addEventListener('change', onChange);
    valueInput.addEventListener('change', onChange);
  }
  row.append(keyInput, valueInput, remove);
  container.append(row);
  if (focus) {
    keyInput.focus();
  }
}

/** Ozellik duzenleyicisini sozlukle doldurur. */
function fillPropertyRows(container, properties, onChange = null) {
  container.replaceChildren();
  for (const [key, value] of Object.entries(properties ?? {})) {
    addPropertyRow(container, key, value, onChange, false);
  }
}

/** Ozellik duzenleyicisini sozluge cevirir; bos anahtarli satirlar atlanir. */
function readPropertyRows(container) {
  const properties = {};
  for (const row of container.querySelectorAll('.prop-row')) {
    const [keyInput, valueInput] = row.querySelectorAll('input');
    const key = keyInput.value.trim();
    if (key) {
      properties[key] = parsePropertyValue(valueInput.value);
    }
  }
  return properties;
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
      refContainer: $('ref-layer'),
      gridCanvas: $('grid-canvas'),
      zonesCanvas: $('zones-canvas'),
      overlayCanvas: $('overlay-canvas'),
      cursorElement: $('brush-cursor'),
      extraLayers: [$('analysis-layer')],
    });
    // Sabitlenmis olcumler her kipte ve her aracla gorunur; arac onizlemesi ustune cizilir.
    this.measure = new MeasureStore(() => {
      if (this.measureList) this.measureList.render();
      this.view.requestRender();
    });
    this.measureList = new MeasureListView(this.measure, $('stage'));
    this.view.drawOverlay = (ctx, view) => {
      const pinned = this.measure.draw(ctx, view, {
        toolActive: this.toolName === 'measure',
        profile: this.analysis ? this.analysis.profileCard.profile : null,
      });
      const reference = this.compare && this.compare.refDoc()
        ? this.measure.drawReference(ctx, view, this.compare.world) : false;
      const waypoints = this.waypointController
        ? this.waypointController.draw(ctx, view, this.toolName === 'waypoint' ? this.tool.preview : null) : false;
      return Boolean(this.tool && this.tool.drawOverlay(ctx, view)) || pinned || reference || waypoints;
    };
    this.view.zonesSource = () => ({
      zones: this.visibleZones(),
      activeLayerId: this.isZoneTool() ? this.activeLayerId : null,
      hidden: this.draggedZone,
    });
    this.view.onCameraChange = () => {
      this.updateZoomLabel();
      if (this.tool) {
        this.tool.refreshCursor();
      }
    };
    // Acik haritalarin belgeleri; harita alanlari (grid, history, zones...) etkin belgeye
    // yonlenir (dosya sonundaki DOCUMENT_FIELDS dongusu), araclar editor.grid ile calisir.
    this.docs = new Map();
    this.doc = new MapDocument(null);
    this.tools = {
      pan: new PanTool(this),
      brush: new BrushTool(this),
      eraser: new BrushTool(this, { eraser: true }),
      line: new LineTool(this),
      rect: new RectTool(this),
      polygon: new PolygonTool(this),
      ellipse: new EllipseTool(this),
      fill: new FillTool(this),
      align: new AlignTool(this),
      select: new SelectTool(this),
      'zone-polygon': new ZonePolygonTool(this),
      'zone-rect': new ZoneRectTool(this),
      protect: new ProtectTool(this),
      seed: new SeedTool(this),
      outside: new OutsideTool(this),
      wall: new WallTool(this),
      footprint: new FootprintTool(this),
      measure: new MeasureTool(this),
      cellselect: new CellSelectionTool(this),
      refalign: new RefAlignTool(this),
      waypoint: new WaypointTool(this),
      origin: new OriginTool(this),
    };
    this.clipboard = null;
    this.lastCursorPoint = null;
    this.tools.cellselect.attachPanel($('selection-section'));
    this.tools.origin.attachPanel($('origin-section'));
    this.tool = null;
    this.toolName = null;
    this.previousToolName = 'brush';
    this.mode = 'pixel';
    this.lastToolByMode = {};
    this.layerDialogTarget = null;
    this.spaceHeld = false;
    this.panDrag = null;
    this.drawingButton = null;
    this.comparePanelOpen = false;
    this.buildToolbar();
    this.bindPanel();
    this.bindTopbar();
    this.bindCanvas();
    this.bindKeyboard();
    this.bindDialogs();
    this.bindZonesPanel();
    this.waypointController = new WaypointController(this, toast);
    this.bindPanelResizer();
    this.analysis = new AnalysisPanel(this, {
      section: $('analysis-section'), layer: $('analysis-layer'), toast,
      profileHost: $('profile-body'),
    });
    this.compare = new CompareController(this, $('compare-section'), toast);
    this.tabs = new DocTabs($('doc-tabs'), {
      onSelect: (mapId) => this.openMap(mapId),
      onClose: (mapId) => this.closeDocument(mapId),
    });
    this.selectTool(this.tools[stored.tool] && !['refalign', 'origin'].includes(stored.tool) ? stored.tool : 'brush');
    this.applySettingsToPanel();
    this.updateEditState();
    window.addEventListener('beforeunload', (event) => {
      if ([...this.docs.values()].some((doc) => doc.isDirty())) {
        this.saveAllDrafts();
        event.preventDefault();
      }
    });
    document.addEventListener('visibilitychange', () => {
      if (document.visibilityState === 'hidden') {
        this.saveAllDrafts();
      }
    });
    setInterval(() => this.saveAllDrafts(), DRAFT_INTERVAL_MS);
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
    const primary = new EditRecorder(this.grid);
    const target = this.compare.mirrorTarget();
    // "Iki kata birden ciz" aciksa her yazim referans haritaya da gider.
    return target ? new MirrorRecorder(primary, new EditRecorder(target.doc.grid), target.toRef, target.doc) : primary;
  }

  /** Kaydedicinin degistirdigi bolgeyi ekrana yansitir. */
  flush(recorder) {
    this.view.updateRegion(recorder.takeDirty());
    if (recorder.takeSecondaryDirty) {
      const dirty = recorder.takeSecondaryDirty();
      if (dirty) {
        this.compare.refEditedBounds(dirty);
      }
    }
  }

  /** Belgeye (etkin olmayabilir) duzenleme yapildigini isaretler: taslak sayaci ve analiz surumu. */
  touchDoc(doc) {
    doc.changeCounter += 1;
    if (doc.analysisState) {
      doc.analysisState.editVersion += 1;
    }
  }

  /** Baska bir belgenin izgarasina yazilan islemi o belgenin gecmisine ekler (etkin degilse de). */
  commitToDoc(doc, recorder, operation) {
    const entry = recorder.finish(operation);
    if (!entry) {
      return null;
    }
    doc.history.push(entry);
    this.touchDoc(doc);
    if (doc === this.compare.refDoc()) {
      this.compare.refEditedBounds(entry.bounds);
    }
    this.updateEditState();
    return entry;
  }

  /** Islemi gecmise ekler; eklenen girdiyi (degisiklik yoksa null) dondurur. extra girdiye eklenir. */
  commit(recorder, operation, link = null, extra = null) {
    this.flush(recorder);
    const entry = recorder.finish(operation);
    const refEntry = recorder.finishSecondary ? recorder.finishSecondary(operation) : null;
    let finalLink = link;
    if (refEntry) {
      const target = recorder.targetDoc;
      if (entry) {
        finalLink = { id: `l${Date.now()}`, docs: [this.mapId, target.mapId] };
        refEntry.link = finalLink;
      }
      target.history.push(refEntry);
      this.touchDoc(target);
      this.compare.refEditedBounds(refEntry.bounds);
    }
    if (entry) {
      if (finalLink) {
        entry.link = finalLink;
      }
      if (extra) {
        Object.assign(entry, extra);
      }
      this.history.push(entry);
      this.changeCounter += 1;
      this.onGridEdited();
    }
    this.updateEditState();
    this.view.requestRender();
    return entry;
  }

  /** Etkin haritanin hucreleri degisti (cizim, geri al, yinele): analiz ve fark yenilenir. */
  onGridEdited() {
    this.analysis.onEdited();
    this.compare.onActiveEdited();
  }

  /** Yeniden cizim ister. */
  requestRender() {
    this.view.requestRender();
  }

  // ---- Arayuz kurulumu --------------------------------------------------------------

  /** Arac cubugu dugmelerini olusturur. */
  buildToolbar() {
    const toolbar = $('toolbar');
    // Kip anahtari ust cubukta: Piksel kipinde harita hucreleri, Bolge kipinde bolge
    // cokgenleri cizilir.
    for (const button of document.querySelectorAll('.mode-btn')) {
      button.addEventListener('click', () => this.setMode(button.dataset.mode));
    }
    for (const item of TOOLBAR) {
      if (item === null) {
        const separator = document.createElement('div');
        separator.className = 'tool-sep';
        toolbar.append(separator);
        continue;
      }
      if (item.hidden) {
        continue;
      }
      const button = document.createElement('button');
      button.type = 'button';
      button.className = item.zone ? 'tool-btn zone-tool' : 'tool-btn';
      button.dataset.tool = item.name;
      button.dataset.mode = item.mode ?? '';
      button.title = `${item.label} (${item.key})\n${this.tools[item.name].hint()}`;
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
    $('publish-btn').addEventListener('click', () => this.publish());
    $('floor-input').addEventListener('change', () => this.saveFloor());
    $('new-map-btn').addEventListener('click', () => this.openNewDialog());
    $('profile-btn').addEventListener('click', () => this.analysis.openProfile());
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
    canvas.addEventListener('dblclick', (event) =>
      this.grid && this.tool.onDoubleClick(...this.toolArgs(event)));
    canvas.addEventListener('contextmenu', (event) => event.preventDefault());
    canvas.addEventListener('wheel', (event) => {
      event.preventDefault();
      if (this.grid && event.altKey && this.tool.onAltWheel) {
        this.tool.onAltWheel(event.deltaY, event.shiftKey);
      } else if (this.grid) {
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
      if (event.code === 'KeyI') {
        this.compare.setFlash(false);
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
    if (['align', 'measure', 'refalign', 'origin'].includes(name) && this.toolName && this.toolName !== name) {
      this.previousToolName = this.toolName;
    }
    this.toolName = name;
    this.tool = this.tools[name];
    const toolMode = TOOLBAR.find((entry) => entry && entry.name === name).mode;
    if (toolMode) {
      this.mode = toolMode;
      this.lastToolByMode[toolMode] = name;
    }
    this.tool.activate();
    this.updateToolbarMode();
    for (const button of $('toolbar').querySelectorAll('.tool-btn')) {
      button.classList.toggle('active', button.dataset.tool === name);
    }
    this.view.requestZonesRender();
    this.updateCursor();
    this.persist();
    this.view.requestRender();
    this.compare?.updateButtons();
  }

  /** Kipi degistirir; o kipte en son kullanilan araca gecer. */
  setMode(mode) {
    if (mode === this.mode) {
      return;
    }
    const fallback = { zone: 'select', analysis: 'pan' }[mode] ?? 'brush';
    this.mode = mode;
    const current = TOOLBAR.find((entry) => entry && entry.name === this.toolName);
    if (current && current.mode && current.mode !== mode) {
      this.selectTool(this.lastToolByMode[mode] ?? fallback);
    } else {
      this.updateToolbarMode();
    }
  }

  /**
   * Sag paneli aktif kipe gore yeniler: yalniz o kipin bolumleri gorunur, baslik kipi
   * gosterir; kip degisince panel basa kayar ve kipin icerigi yeniden cizilir.
   */
  refreshPanel() {
    const panel = document.querySelector('.panel');
    // "Sec ve donustur" araci kendi sag panelini gosterir (kip pixel kalir).
    const toolPanels = { cellselect: 'transform', origin: 'origin' };
    const panelMode = this.comparePanelOpen ? 'compare' : (toolPanels[this.toolName] ?? this.mode);
    const changed = this.panelMode !== panelMode;
    this.panelMode = panelMode;
    document.body.dataset.panel = panelMode;
    document.body.dataset.zoneTool = this.toolName === 'waypoint' ? 'points' : 'zones';
    for (const section of panel.querySelectorAll('[data-modes]')) {
      section.hidden = !section.dataset.modes.split(' ').includes(panelMode);
    }
    const head = $('panel-head');
    head.dataset.mode = panelMode;
    head.textContent = {
      pixel: 'Piksel kipi', zone: 'Bölge kipi', analysis: 'Analiz kipi', transform: 'Seç ve dönüştür',
      compare: 'Çoklu harita', origin: 'Origin ve yön',
    }[panelMode];
    if (!changed) {
      return;
    }
    panel.scrollTop = 0;
    if (panelMode === 'compare') {
      this.compare.updatePanel();
    } else if (panelMode === 'origin') {
      this.tools.origin.refresh();
    } else if (panelMode === 'transform') {
      this.tools.cellselect.refresh();
    } else if (this.mode === 'zone') {
      this.renderZonesPanel();
    } else if (this.mode === 'analysis') {
      this.analysis.onShown();
    } else {
      this.applySettingsToPanel();
    }
  }

  /** Cok haritali ayar panelini acar/kapatir; kapaninca onceki kipin paneli geri gelir. */
  setComparePanel(open) {
    if (open === this.comparePanelOpen) {
      return;
    }
    this.comparePanelOpen = open;
    this.refreshPanel();
    this.compare.updatePanel();
  }

  /** Sag panelin genisligini surukleyerek ayarlar (sola dogru genisler); genislik saklanir. */
  bindPanelResizer() {
    const app = document.querySelector('.app');
    const handle = $('panel-resizer');
    const apply = (width) => {
      const clamped = Math.min(Math.round(window.innerWidth * PANEL_MAX_RATIO),
        Math.max(PANEL_MIN_WIDTH, Math.round(width)));
      app.style.setProperty('--panel-width', `${clamped}px`);
      return clamped;
    };
    const save = (width) => {
      try {
        localStorage.setItem(PANEL_WIDTH_KEY, String(width));
      } catch (error) {
        // Depolama kapaliysa genislik yalniz bu oturumda gecerli olur.
      }
    };
    let stored = null;
    try {
      stored = Number(localStorage.getItem(PANEL_WIDTH_KEY));
    } catch (error) {
      stored = null;
    }
    if (stored) {
      apply(stored);
    }
    handle.addEventListener('pointerdown', (event) => {
      handle.setPointerCapture(event.pointerId);
      handle.classList.add('dragging');
    });
    handle.addEventListener('pointermove', (event) => {
      if (handle.classList.contains('dragging')) {
        apply(window.innerWidth - event.clientX);
      }
    });
    const finish = () => {
      handle.classList.remove('dragging');
      save(Math.round(document.querySelector('.panel').getBoundingClientRect().width));
    };
    handle.addEventListener('pointerup', finish);
    handle.addEventListener('pointercancel', finish);
    handle.addEventListener('dblclick', () => {
      app.style.removeProperty('--panel-width');
      save(PANEL_DEFAULT_WIDTH);
    });
    window.addEventListener('resize', () => {
      const current = document.querySelector('.panel').getBoundingClientRect().width;
      apply(current);
    });
  }

  /** Yalnizca gecerli kipte kullanilabilen arac dugmelerini gosterir. */
  updateToolbarMode() {
    const toolbar = $('toolbar');
    for (const button of document.querySelectorAll('.mode-btn')) {
      button.classList.toggle('active', button.dataset.mode === this.mode);
      button.setAttribute('aria-pressed', String(button.dataset.mode === this.mode));
    }
    document.body.dataset.mode = this.mode;
    this.refreshPanel();
    const layer = this.mode === 'zone' ? this.activeZoneLayer({ warn: false }) : null;
    const banners = {
      zone: `BÖLGE KİPİ · katman: ${layer ? layer.name : 'yok (+ Katman ile aç)'}`,
      analysis: 'ANALİZ KİPİ · filtreler ve doğrulama',
      pixel: 'PİKSEL KİPİ · harita hücreleri',
    };
    $('mode-banner').textContent = banners[this.mode];
    let lastVisible = null;
    for (const element of toolbar.children) {
      if (element.classList.contains('tool-btn')) {
        const mode = element.dataset.mode;
        element.hidden = mode !== '' && mode !== this.mode;
        if (!element.hidden) {
          lastVisible = element;
        }
      } else if (element.classList.contains('tool-sep')) {
        // Arka arkaya ayirac kalmasin.
        element.hidden = !lastVisible || lastVisible.classList.contains('tool-sep');
        if (!element.hidden) {
          lastVisible = element;
        }
      }
    }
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
      { button: event.button, shift: event.shiftKey, alt: event.altKey, ctrl: event.ctrlKey || event.metaKey, screenX: point.x, screenY: point.y },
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
    const isRightClickTool = event.button === 2 && this.tool.acceptsRightClick;
    if (event.button !== 0 && !isRightClickTool) {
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
    this.lastCursorPoint = cell.point;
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
    if (ctrl && ['c', 'x', 'v'].includes(key) && this.grid && this.mode === 'pixel') {
      event.preventDefault();
      const selection = this.tools.cellselect;
      if (key === 'c') selection.copy();
      else if (key === 'x') selection.cut();
      else selection.pasteClipboard(event.shiftKey);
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
    if (event.code === 'ArrowLeft' || event.code === 'ArrowRight') {
      event.preventDefault();
      const step = event.shiftKey ? ROTATE_BIG_STEP_DEG : ROTATE_STEP_DEG;
      this.rotateBy(event.code === 'ArrowLeft' ? -step : step);
      return;
    }
    if (event.code === 'ArrowUp' || event.code === 'ArrowDown') {
      event.preventDefault();
      this.setWidth(this.settings.width + (event.code === 'ArrowUp' ? 1 : -1));
      return;
    }
    // Harfler fiziksel tusa gore okunur: Turkce Q ve diger duzenlerde ayni tus calisir.
    const letter = /^Key[A-Z]$/.test(event.code) ? event.code.slice(3).toLowerCase() : null;
    this.handlePlainKey(event, letter ?? key);
  }

  /** Degistiricisiz tek tus kisayollari. */
  handlePlainKey(event, key) {
    const matches = TOOLBAR.filter((item) => item && item.key && item.key.toLowerCase() === key);
    const toolItem = matches.find((item) => !item.mode || item.mode === this.mode) ?? matches[0];
    if (key === 'm') {
      this.setMode(this.mode === 'zone' ? 'pixel' : 'zone');
    } else if (key === 'n') {
      this.setMode(this.mode === 'analysis' ? 'pixel' : 'analysis');
    } else if (key === 'u') {
      this.compare.swapRoles();
    } else if (key === 'i') {
      this.compare.setFlash(true);
    } else if (toolItem) {
      this.selectTool(toolItem.name);
    } else if (VALUE_KEYS[key] !== undefined) {
      this.setValue(VALUE_KEYS[key]);
    } else if (key === 'c') {
      this.setFilled(!this.settings.filled);
    } else if (key === 'f') {
      this.view.fit();
    } else if (key === '0') {
      this.view.setRotation(0);
    } else if (key === 'z' || key === '+') {
      this.zoomCenter(ZOOM_STEP);
    } else if (key === 'x' || key === '-') {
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
    this.refreshTabs();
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
    const hints = {
      Yüklü: 'Şu an düzenlenen revizyon', Üst: 'Bu revizyonun türediği revizyon',
      Tarih: 'Kayıt zamanı', Not: 'Kayıt notu', Etkin: 'Nav2’nin okuduğu revizyon',
      'En son': 'En yeni kayıt', Dal: 'Eski bir revizyondan kaydedildi',
    };
    for (const [term, value] of rows) {
      const dt = document.createElement('dt');
      dt.textContent = term;
      dt.title = hints[term] ?? '';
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
    this.mapList = data.maps;
    this.publishedFloors = data.published ?? {};
    this.renderFloors();
    if (data.maps.length === 0) {
      return;
    }
    const ids = data.maps.map((map) => map.id);
    const id = ids.includes(preferredId) ? preferredId : ids[0];
    select.value = id;
    await this.openMap(id);
  }

  /** Kat dugmelerini ve kat alanini etkin haritaya gore yeniler. */
  renderFloors() {
    const maps = this.mapList ?? [];
    renderFloorBar($('floor-bar'), groupByFloor(maps, this.publishedFloors ?? {}), this.mapId,
      (mapId) => {
        $('map-select').value = mapId;
        this.openMap(mapId);
      });
    const current = maps.find((map) => map.id === this.mapId);
    const input = $('floor-input');
    input.disabled = !current;
    if (document.activeElement !== input) {
      input.value = current?.floor ?? '';
    }
    $('publish-btn').disabled = !current?.floor;
  }

  /** Kat alanindaki degeri etkin haritaya kaydeder. */
  async saveFloor() {
    const current = (this.mapList ?? []).find((map) => map.id === this.mapId);
    if (!current) {
      return;
    }
    try {
      const result = await api.setFloor(this.mapId, $('floor-input').value.trim());
      current.floor = result.floor;
    } catch (error) {
      toast(error.message, 'error');
      $('floor-input').value = current.floor ?? '';
    }
    this.renderFloors();
  }

  /** Etkin revizyonu bu katin navigasyon paketi olarak yayinlar. */
  async publish() {
    const current = (this.mapList ?? []).find((map) => map.id === this.mapId);
    if (!current?.floor) {
      return;
    }
    const unsaved = this.history.isDirty() ? ' DİKKAT: kaydedilmemiş değişiklikler yayınlanmaz.' : '';
    const ok = await this.confirm(`Kat ${current.floor} yayınlansın mı?`,
      `${this.mapId} haritasının ETKİN revizyonu (${this.mapInfo.active}) navigasyon paketi olur ve `
      + `katın kayıtlı haritasının yerini alır.${unsaved}`, 'Yayınla');
    if (!ok) {
      return;
    }
    try {
      const result = await api.publishMap(this.mapId);
      this.publishedFloors = result.published;
      this.renderFloors();
      for (const warning of result.warnings) {
        toast(warning, 'warning');
      }
      toast(`Kat ${result.floor} yayınlandı: ${result.map_id}`, 'success');
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  /** Harita secim kutusundan gelen degisikligi uygular. */
  async switchMap(mapId) {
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

  /** Kameranin su anki durumunu etkin belgeye saklar (sekme degisince geri yuklenir). */
  saveCamera() {
    const { scale, rotation, offsetX, offsetY } = this.view;
    this.doc.camera = { scale, rotation, offsetX, offsetY };
  }

  /** Etkin belgeyi ekrana koyar: harita, kamera ve belgeye bagli tum gostergeler. */
  presentDocument(camera) {
    this.view.setMap(this.grid, this.doc.meta);
    if (camera) {
      Object.assign(this.view, camera);
      this.view.cameraChanged();
    }
    this.measure.setMap(this.mapId);
    this.tools.cellselect.reset();
    $('map-select').value = this.mapId;
    this.lastMapId = this.mapId;
    this.persist();
    this.fillRevisionSelect();
    this.updateRevisionInfo();
    this.updateMapStatus();
    this.applySettingsToPanel();
    this.zonesChanged();
    this.waypointController.changed();
    this.updateEditState();
  }

  /**
   * Acik baska bir belgeye gecer; degisiklikler atilmaz. Ekran dunyada sabit kalir: yeni
   * haritanin ayni dunya noktasi ayni yerde ve ayni yonde gorunur (hizalama varsa onunla,
   * yoksa iki harita da 'map' cercevesinde sayilir). Ust uste gosterilen haritaya gecmek
   * rolleri degistirir (o harita etkin, eskisi ust uste olur); plain bunu kapatir.
   */
  switchDocument(doc, { plain = false } = {}) {
    if (doc === this.doc || !doc.grid) {
      return;
    }
    if (!plain && this.compare.refId === doc.mapId) {
      this.compare.swapRoles();
      return;
    }
    this.tools.cellselect.endSession();
    this.tool.cancel();
    this.saveCamera();
    const pose = this.compare.screenPose(this.doc, doc);
    const camera = pose ? this.cameraKeepingScreen(this.view.cameraMatrix(), pose) : doc.camera;
    this.doc = doc;
    this.presentDocument(camera);
    this.analysis.onActivated();
    this.compare.onDocsChanged();
  }

  /** Onceki kamera matrisi ve (yeni hucre -> eski hucre) donusumunden ekrani koruyan kamerayi verir. */
  cameraKeepingScreen(previousMatrix, pose) {
    const matrix = multiplyCssMatrices(previousMatrix, toCssMatrix(pose));
    return {
      scale: Math.hypot(matrix[0], matrix[1]), rotation: Math.atan2(matrix[1], matrix[0]),
      offsetX: matrix[4], offsetY: matrix[5],
    };
  }

  /** Haritayi kapatir; kaydedilmemis degisiklik varsa onay ister. Son acik harita kapatilamaz. */
  async closeDocument(mapId) {
    const doc = this.docs.get(mapId);
    if (!doc) {
      return;
    }
    if (this.docs.size < 2) {
      toast('Son açık harita kapatılamaz.', 'warning');
      return;
    }
    if (doc.isDirty() && !(await this.confirm('Kaydedilmemiş değişiklikler',
      `${mapId} haritasında kaydedilmemiş değişiklikler var. Kapatırsan kaybolacaklar.`, 'Değişiklikleri at'))) {
      return;
    }
    await deleteDraft(mapId);
    if (doc === this.doc) {
      const next = [...this.docs.values()].filter((entry) => entry !== doc).at(-1);
      this.switchDocument(next, { plain: true });
    }
    this.docs.delete(mapId);
    this.compare.onDocsChanged();
    this.refreshTabs();
  }

  /** Sekme cubugunu belgelerden yeniler. */
  refreshTabs() {
    if (this.tabs) {
      this.tabs.render(this.docs, this.mapId, this.compare ? this.compare.refId : null);
    }
  }

  /** Haritanin bilgisini alir ve etkin (yoksa en son) revizyonu yukler; acik haritaya gecer. */
  async openMap(mapId, revision = null) {
    const existing = this.docs.get(mapId);
    if (existing && revision === null) {
      this.switchDocument(existing);
      return;
    }
    if (existing && existing !== this.doc) {
      // Revizyon her zaman kendi belgesine yuklenir (eskiden etkin belgeye yukleniyordu).
      this.switchDocument(existing, { plain: true });
    }
    let info;
    try {
      info = await api.getMap(mapId);
    } catch (error) {
      toast(error.message, 'error');
      return;
    }
    let created = null;
    const previous = this.doc;
    const previousMatrix = previous.grid ? this.view.cameraMatrix() : null;
    if (!existing) {
      if (this.docs.size >= MAX_OPEN_DOCS) {
        toast(`En çok ${MAX_OPEN_DOCS} harita açık tutulabilir; birini kapat.`, 'warning');
        $('map-select').value = this.mapId;
        return;
      }
      if (previous.grid) {
        this.saveCamera();
      }
      this.view.rotation = 0;
      created = new MapDocument(mapId);
      this.docs.set(mapId, created);
      this.doc = created;
    }
    this.mapInfo = info;
    this.lastMapId = mapId;
    this.persist();
    const draft = await loadDraft(mapId);
    if (draft && await this.offerDraft(draft)) {
      return;
    }
    await this.loadRevision(revision ?? this.mapInfo.active ?? this.mapInfo.latest);
    if (created && created.grid && previousMatrix) {
      // Yeni acilan harita da ekranda ayni dunya konumunda ve yonde gorunur.
      const pose = this.compare.screenPose(previous, created);
      if (pose) {
        Object.assign(this.view, this.cameraKeepingScreen(previousMatrix, pose));
        this.view.cameraChanged();
      }
    }
    if (created && created.grid && previous.grid && this.compare.refId === null) {
      // Ikinci harita acildi: oncekini otomatik ust uste goster; kullanici hemen gorur ve ayarlar.
      this.compare.setReference(previous.mapId);
      toast(`${previous.mapId} üst üste (pembe) gösteriliyor. Sahnenin altındaki çubuktan kipi değiştir, Hizala ile oturt.`, 'info');
    }
    if (created && !created.grid) {
      // Yukleme basarisiz oldu: onceki haritaya geri donulur.
      this.docs.delete(mapId);
      this.doc = previous;
      if (previous.grid) {
        this.presentDocument(previous.camera);
        this.analysis.onActivated();
      }
    }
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
    if (draft.canvasOffset && draft.meta && draft.data.length === draft.width * draft.height) {
      this.installCanvas(new Grid(draft.width, draft.height, draft.data.slice()), draft.meta, draft.canvasOffset);
    } else if (!this.grid || this.grid.width !== draft.width || this.grid.height !== draft.height) {
      toast('Taslak bu revizyonla uyuşmuyor, yüklenmedi.', 'error');
      return true;
    } else {
      this.grid.data.set(draft.data);
    }
    if (draft.waypoints) {
      this.doc.waypoints = draft.waypoints;
      this.waypointController.changed();
    }
    if (draft.zones) {
      this.zones = draft.zones;
      this.activeLayerId = this.zones.layers.length ? this.zones.layers[0].id : null;
      this.zonesChanged();
    }
    this.view.updateRegion({ x0: 0, y0: 0, x1: this.grid.width - 1, y1: this.grid.height - 1 });
    this.baseRevision = draft.baseRevision;
    this.restoredOperations = draft.operations;
    this.history.markUnsaved();
    this.onGridEdited();
    // loadRevision taslagi sildi; geri yuklenen durum hemen yeniden yazilir.
    this.draftCounter = -1;
    await this.saveDraftNow();
    toast('Taslak geri yüklendi. Kaydet ile revizyon olarak saklayabilirsin.', 'success');
    return true;
  }

  /** Kaydedilmemis tum belgelerin taslaklarini yazar. */
  async saveAllDrafts() {
    for (const doc of this.docs.values()) {
      await this.saveDraftNow(doc);
    }
  }

  /** Belgede kaydedilmemis degisiklik varsa ve son taslaktan beri degistiyse taslagi yazar. */
  async saveDraftNow(doc = this.doc) {
    if (!doc.grid || !doc.history.isDirty() || doc.changeCounter === doc.draftCounter) {
      return;
    }
    const counter = doc.changeCounter;
    const savedAt = new Date();
    const result = await saveDraft({
      mapId: doc.mapId,
      parent: doc.revision,
      baseRevision: doc.baseRevision,
      savedAt: savedAt.toISOString(),
      width: doc.grid.width,
      height: doc.grid.height,
      data: doc.grid.data.slice(),
      // Kirpilmis/genisletilmis belge: boyut ata revizyondan farkli olabilir; ofset ve meta saklanir.
      canvasOffset: doc.canvasOffset,
      meta: doc.canvasOffset ? doc.meta : null,
      zones: cloneZones(doc.zones),
      waypoints: cloneWaypoints(doc.waypoints),
      operations: doc.collectOperations(),
    });
    if (result !== null) {
      doc.draftCounter = counter;
      doc.draftSavedAt = savedAt;
      this.updateEditState();
    }
  }

  /** Yuklenen temel revizyondan bu yana yapilan islemleri (taslaktan gelenler dahil) verir. */
  collectOperations() {
    return this.doc.collectOperations();
  }

  /** Revizyon secim kutusunu harita bilgisine gore doldurur. */
  fillRevisionSelect() {
    this.renderFloors();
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
    this.doc.load(revision, {
      width: data.width,
      height: data.height,
      pixels: api.base64ToBytes(data.pixels_b64),
      meta: data.meta,
      zones: data.zones,
      waypoints: data.waypoints,
      edits: data.edits,
    });
    this.view.setMap(this.grid, data.meta);
    this.measure.setMap(this.mapId);
    this.tools.cellselect.reset();
    if (Math.abs(data.meta.origin[2]) > 1e-9) {
      toast('Bu haritanın origin yaw değeri 0 değil; koordinat göstergesi dönüşü hesaba katmaz.',
        'warning');
    }
    this.fillRevisionSelect();
    this.updateRevisionInfo();
    this.updateMapStatus();
    this.applySettingsToPanel();
    this.zonesChanged();
    this.waypointController.changed();
    this.updateEditState();
    this.analysis.onMapLoaded();
    this.compare.onDocsChanged();
  }

  // ---- Duzenleme --------------------------------------------------------------------

  /** Son islemi geri alir. */
  undo() {
    // Kendi adim gecmisi olan araclar (Elle hizala, Origin) acikken geri al onlarin adimidir.
    if (this.tool && this.tool.undo) {
      this.tool.undo();
      return;
    }
    if (!this.grid) {
      return;
    }
    this.tool.cancel();
    const top = this.history.undoStack.at(-1);
    if (top && top.link && top.link.docs.length > 1 && !canUndoLinked(this.docs, this.mapId)) {
      toast('Bu işlem iki haritaya yazıldı; diğer haritada daha yeni bir işlem var. Önce onu geri al.', 'warning');
      return;
    }
    const entry = this.history.undo(this.grid);
    const popped = [entry];
    this.applyHistoryEntry(entry, 'before');
    // Ayni islemin parcalari (hucre + bolge) tek adimda geri alinir.
    while (entry && entry.link && this.history.undoStack.at(-1)?.link?.id === entry.link.id) {
      const linked = this.history.undo(this.grid);
      popped.push(linked);
      this.applyHistoryEntry(linked, 'before');
    }
    if (entry && entry.link) {
      this.undoRedoOtherDocs(entry.link, 'undo');
    }
    this.tools.cellselect.onHistory(popped.filter(Boolean), 'undo');
  }

  /** Geri alinan islemi yineler. */
  redo() {
    if (this.tool && this.tool.redo) {
      this.tool.redo();
      return;
    }
    if (!this.grid) {
      return;
    }
    const top = this.history.redoStack.at(-1);
    if (top && top.link && top.link.docs.length > 1) {
      const ready = top.link.docs.every((id) => !this.docs.has(id) || id === this.mapId
        || this.docs.get(id).history.redoStack.at(-1)?.link?.id === top.link.id);
      if (!ready) {
        toast('Bu işlem iki haritaya yazılmıştı; diğer haritada yinelenecek karşılığı yok.', 'warning');
        return;
      }
    }
    const entry = this.history.redo(this.grid);
    const popped = [entry];
    this.applyHistoryEntry(entry, 'after');
    while (entry && entry.link && this.history.redoStack.at(-1)?.link?.id === entry.link.id) {
      const linked = this.history.redo(this.grid);
      popped.push(linked);
      this.applyHistoryEntry(linked, 'after');
    }
    if (entry && entry.link) {
      this.undoRedoOtherDocs(entry.link, 'redo');
    }
    this.tools.cellselect.onHistory(popped.filter(Boolean), 'redo');
  }

  /** Bagli islemin diger belgelerdeki karsiliklarini geri alir/yineler (etkin olmasalar da). */
  undoRedoOtherDocs(link, direction) {
    for (const id of link.docs) {
      const doc = this.docs.get(id);
      if (!doc || doc === this.doc) {
        continue;
      }
      const stack = direction === 'undo' ? doc.history.undoStack : doc.history.redoStack;
      while (stack.at(-1)?.link?.id === link.id) {
        const entry = direction === 'undo' ? doc.history.undo(doc.grid) : doc.history.redo(doc.grid);
        const side = direction === 'undo' ? 'before' : 'after';
        if (entry.kind === 'zones') {
          doc.zones = cloneZones(entry[side]);
        } else if (entry.kind === 'waypoints') {
          doc.waypoints = cloneWaypoints(entry[side]);
        } else if (doc === this.compare.refDoc()) {
          this.compare.refEditedBounds(entry.bounds);
        }
        this.touchDoc(doc);
      }
    }
    this.updateEditState();
  }

  /**
   * Yeni boyutlu izgarayi etkin belgeye koyar ve her seyi yeniler. Ekrandaki goruntu yerinde
   * kalir: kamera, eski ve yeni tuvalin hucre kaymasina gore ayarlanir.
   */
  installCanvas(grid, meta, offset) {
    const current = this.doc.canvasOffset ?? { x0: 0, y0: 0 };
    const next = offset ?? { x0: 0, y0: 0 };
    const { scale, rotation } = this.view;
    const anchor = this.view.cellToScreen(next.x0 - current.x0, next.y0 - current.y0);
    this.doc.grid = grid;
    this.doc.meta = meta;
    this.doc.canvasOffset = offset;
    this.view.setMap(grid, meta);
    this.view.scale = scale;
    this.view.rotation = rotation;
    this.view.placeCell(0, 0, anchor.x, anchor.y);
    this.tools.cellselect.reset();
    this.updateMapStatus();
    this.analysis.onMapLoaded();
    this.compare.refresh();
  }

  /**
   * Tuvali kirpar veya genisletir (rect mevcut izgaranin hucre koordinatinda). Hicbir hucrenin
   * dunya koordinati degismez; origin yeniden hesaplanir. Geri alinabilir tek islemdir.
   */
  resizeCanvas(rect, label) {
    if (!this.grid) {
      return false;
    }
    const error = checkCanvasRect(rect);
    if (error) {
      toast(error, 'warning');
      return false;
    }
    this.tools.cellselect.endSession();
    const before = {
      width: this.grid.width, height: this.grid.height, data: this.grid.data,
      meta: this.doc.meta, offset: this.doc.canvasOffset,
    };
    const grid = resizeGrid(this.grid, rect);
    const meta = croppedMeta(this.doc.meta, this.grid.height, rect);
    const previous = this.doc.canvasOffset ?? { x0: 0, y0: 0 };
    const offset = { x0: previous.x0 + rect.x0, y0: previous.y0 + rect.y0 };
    const after = { width: grid.width, height: grid.height, data: grid.data.slice(), meta, offset };
    this.installCanvas(grid, meta, offset);
    this.history.push({
      kind: 'canvas', before, after, bounds: null,
      operation: { tool: 'canvas', action: label, x0: rect.x0, y0: rect.y0, width: rect.width, height: rect.height },
    });
    this.changeCounter += 1;
    this.updateEditState();
    toast(`Tuval ${grid.width} × ${grid.height} hücre oldu (dünya koordinatları aynı).`, 'success');
    return true;
  }

  /** Bilinmeyen olmayan tum hucreleri kapsayacak sekilde (+pay) kirpar; harita sinirini asmaz. */
  cropToKnown(marginMeters) {
    const margin = Math.max(0, Math.round(marginMeters / this.view.meta.resolution));
    const rect = this.grid ? knownAreaRect(this.grid, margin) : null;
    if (!rect) {
      toast('Haritada bilinen hücre yok.', 'warning');
      return;
    }
    this.resizeCanvas(clampRectToGrid(rect, this.grid) ?? rect, 'crop-known');
  }

  /** F4 iç alanını (tohumlar veya en büyük boş bölge) kapsayacak şekilde (+pay) kırpar. */
  cropToInner(marginMeters) {
    const meta = this.view.meta;
    if (!this.grid || meta.mode !== 'trinary' || !hasCanonicalValues(meta)) {
      toast('İç alana kırpma yalnız trinary, alışılmış eşikli haritada çalışır.', 'warning');
      return;
    }
    const margin = Math.max(0, Math.round(marginMeters / meta.resolution));
    const labels = labelsFromPixels(this.grid.data, meta);
    const rect = innerAreaRect(labels, this.grid.width, this.grid.height, this.analysis.seeds, margin);
    if (!rect) {
      toast('Haritada boş (iç alan) hücre yok.', 'warning');
      return;
    }
    this.resizeCanvas(clampRectToGrid(rect, this.grid) ?? rect, 'crop-inner');
  }

  /** Tuvali her kenardan pay kadar genisletir (yeni alan bilinmeyen). */
  expandCanvas(marginMeters) {
    const margin = Math.max(1, Math.round(marginMeters / this.view.meta.resolution));
    this.resizeCanvas(expandedRect(this.grid, margin), 'expand');
  }

  /** Geri alinan/yinelenen girdiyi ekrana yansitir: hucre bolgesi veya bolge belgesi. */
  applyHistoryEntry(entry, side) {
    if (!entry) {
      return;
    }
    if (entry.kind === 'zones') {
      this.zones = cloneZones(entry[side]);
      this.zonesChanged();
    } else if (entry.kind === 'waypoints') {
      this.doc.waypoints = cloneWaypoints(entry[side]);
      this.waypointController.changed();
    } else if (entry.kind === 'canvas') {
      const state = entry[side];
      this.installCanvas(new Grid(state.width, state.height, state.data.slice()), state.meta, state.offset);
    } else {
      this.view.updateRegion(entry.bounds);
    }
    this.changeCounter += 1;
    if (!['zones', 'canvas', 'waypoints'].includes(entry.kind)) {
      this.onGridEdited();
    }
    this.updateEditState();
  }

  // ---- Bolgeler --------------------------------------------------------------------

  /** Aktif arac bir bolge araciysa true. */
  isZoneTool() {
    return ZONE_TOOLS.includes(this.toolName);
  }

  /** Gizlenmis katmanlar cikarilmis bolge belgesi (yalnizca gorunum ve isabet testi icin). */
  visibleZones() {
    return { ...this.zones, layers: this.zones.layers.filter((l) => !this.hiddenLayers.has(l.id)) };
  }

  /** Cizilecek katmani verir; yoksa veya gizliyse istenirse kullaniciyi uyarir. */
  activeZoneLayer({ warn = false } = {}) {
    const layer = findLayer(this.zones, this.activeLayerId);
    if (warn && !layer) {
      toast('Önce sağ paneldeki “+ Katman” ile bir bölge katmanı oluştur.', 'warning');
      return null;
    }
    if (warn && this.hiddenLayers.has(layer.id)) {
      toast(`“${layer.name}” katmanı gizli; çizmek için önce göster.`, 'warning');
      return null;
    }
    return layer;
  }

  /** Secili bolgenin nesnesi. */
  selectedZoneObject() {
    return findZone(this.zones, this.selectedZone);
  }

  /** Secili bolgenin katmani. */
  selectedLayerObject() {
    return this.selectedZone ? findLayer(this.zones, this.selectedZone.layerId) : null;
  }

  /**
   * Bolge belgesini degistirir ve tek bir geri alinabilir islem olarak kaydeder.
   * Degisiklik oncesi ve sonrasi belgenin kopyasi gecmise girer.
   */
  changeZones(mutate, operation, link = null) {
    const before = cloneZones(this.zones);
    mutate(this.zones);
    this.history.push({ kind: 'zones', before, after: cloneZones(this.zones), operation, bounds: null, ...(link ? { link } : {}) });
    this.changeCounter += 1;
    this.zonesChanged();
    this.updateEditState();
  }

  /** Bolge cizimini aktif katmana ekler ve secer. */
  addZone(polygon) {
    const layer = this.activeZoneLayer({ warn: true });
    if (!layer) {
      return;
    }
    const zoneId = makeZoneId(layer);
    const link = this.compare.mirrorLink();
    const operation = { tool: 'zone-add', layer: layer.id, zone: zoneId };
    this.changeZones((zones) => findLayer(zones, layer.id).zones.push(
      { id: zoneId, name: '', polygon, properties: {} }), operation, link);
    this.compare.mirrorZone(link, { action: 'add', layer, zoneId, zone: { name: '', polygon, properties: {} } }, operation);
    this.selectZone({ layerId: layer.id, zoneId });
  }

  /** Bolgenin koselerini degistirir. */
  updateZone(ref, polygon, action) {
    if (!findZone(this.zones, ref)) {
      return;
    }
    const link = this.compare.mirrorLink();
    const operation = { tool: action, layer: ref.layerId, zone: ref.zoneId };
    this.changeZones((zones) => { findZone(zones, ref).polygon = polygon; }, operation, link);
    this.compare.mirrorZone(link, { action: 'update', layer: findLayer(this.zones, ref.layerId), zoneId: ref.zoneId, polygon }, operation);
  }

  /** Bolgeyi siler. */
  deleteZone(ref) {
    if (!findZone(this.zones, ref)) {
      return;
    }
    this.selectedZone = null;
    const link = this.compare.mirrorLink();
    const operation = { tool: 'zone-delete', layer: ref.layerId, zone: ref.zoneId };
    this.changeZones((zones) => {
      const layer = findLayer(zones, ref.layerId);
      layer.zones = layer.zones.filter((zone) => zone.id !== ref.zoneId);
    }, operation, link);
    this.compare.mirrorZone(link, { action: 'delete', layer: findLayer(this.zones, ref.layerId), zoneId: ref.zoneId }, operation);
  }

  /** Bolge secer (null secimi kaldirir); katmani da aktif yapar. */
  selectZone(ref) {
    this.selectedZone = ref;
    if (ref) {
      this.activeLayerId = ref.layerId;
    }
    this.zonesChanged();
  }

  /** Gorunumu map cercevesindeki bir noktaya ortalar (yakinlastirmayi degistirmez). */
  centerOnWorld(x, y) {
    const cell = this.view.worldToCell(x, y);
    const { width, height } = this.view.viewportSize();
    this.view.placeCell(cell.x, cell.y, width / 2, height / 2);
  }

  /** Surukleme sirasinda bolgeyi bolge katmanindan gizler (onizlemede cizilir). */
  setDraggedZone(ref) {
    this.draggedZone = ref;
    this.view.requestZonesRender();
  }

  /** Bolge belgesi veya secim degisince katmani, onizlemeyi ve paneli yeniler. */
  zonesChanged() {
    if (this.selectedZone && !findZone(this.zones, this.selectedZone)) {
      this.selectedZone = null;
    }
    if (!findLayer(this.zones, this.activeLayerId)) {
      this.activeLayerId = this.zones.layers.length ? this.zones.layers[0].id : null;
    }
    this.view.requestZonesRender();
    this.view.requestRender();
    this.renderZonesPanel();
  }

  /** Bolge panelinin ve katman diyalogunun denetimlerini baglar. */
  bindZonesPanel() {
    $('add-layer-btn').addEventListener('click', () => this.openLayerDialog(null));
    $('layer-prop-add').addEventListener('click', () => addPropertyRow($('layer-props'), '', ''));
    $('layer-preset').replaceChildren(
      ...LAYER_PRESETS.map((preset) => new Option(preset.name, preset.key)));
    $('layer-preset').addEventListener('change', () => this.applyLayerPreset());
    $('layer-name').addEventListener('input', () => this.updateLayerIdNote());
    $('layer-dialog').querySelector('form').addEventListener('submit', (event) =>
      this.submitDialog(event, $('layer-dialog'), () => this.saveLayerDialog()));
    $('layer-delete').addEventListener('click', () => this.deleteLayer());
    $('zone-name').addEventListener('change', () => this.updateSelectedZoneMeta());
    $('zone-layer').addEventListener('change', () => this.moveSelectedZone($('zone-layer').value));
    $('zone-prop-add').addEventListener('click', () => {
      addPropertyRow($('zone-props'), '', '', () => this.updateSelectedZoneMeta());
    });
    $('zone-delete').addEventListener('click', () => this.deleteZone(this.selectedZone));
  }

  /** Katman listesini ve secili bolge duzenleyicisini cizer. */
  renderZonesPanel() {
    this.updateToolbarMode();
    this.waypointController?.render();
    const list = $('layer-list');
    list.replaceChildren(...this.zones.layers.map((layer) => this.layerRow(layer)));
    $('layers-empty').hidden = this.zones.layers.length > 0;
    const zone = this.selectedZoneObject();
    $('zone-editor').hidden = !zone;
    if (!zone) {
      return;
    }
    if (document.activeElement !== $('zone-name')) {
      $('zone-name').value = zone.name;
    }
    $('zone-layer').replaceChildren(
      ...this.zones.layers.map((layer) => new Option(layer.name, layer.id)));
    $('zone-layer').value = this.selectedZone.layerId;
    if (!$('zone-props').contains(document.activeElement)) {
      fillPropertyRows($('zone-props'), zone.properties, () => this.updateSelectedZoneMeta());
    }
    $('zone-area').textContent = `${zone.polygon.length} köşe · ${polygonArea(zone.polygon).toFixed(2)} m²`;
  }

  /** Bir katmanin liste satirini olusturur: goster/gizle, renk, ad, bolge sayisi, duzenle. */
  layerRow(layer) {
    const row = document.createElement('li');
    const hidden = this.hiddenLayers.has(layer.id);
    row.className = `layer-row${layer.id === this.activeLayerId ? ' active' : ''}${hidden ? ' hidden-layer' : ''}`;
    row.title = `${layer.name} · kimlik ${layer.id} · maske ${layer.mask_value}`;
    const eye = iconButton(hidden ? EYE_OFF_ICON : EYE_ICON, hidden ? 'Göster' : 'Gizle');
    eye.addEventListener('click', (event) => {
      event.stopPropagation();
      if (hidden) {
        this.hiddenLayers.delete(layer.id);
      } else {
        this.hiddenLayers.add(layer.id);
      }
      this.zonesChanged();
    });
    const dot = document.createElement('span');
    dot.className = 'dot';
    dot.style.background = layer.color;
    const name = document.createElement('span');
    name.className = 'layer-name';
    name.textContent = layer.name;
    const count = document.createElement('span');
    count.className = 'count';
    count.textContent = String(layer.zones.length);
    const edit = iconButton(EDIT_ICON, 'Katmanı düzenle');
    edit.addEventListener('click', (event) => {
      event.stopPropagation();
      this.openLayerDialog(layer.id);
    });
    row.append(eye, dot, name, count, edit);
    row.addEventListener('click', () => {
      this.activeLayerId = layer.id;
      if (!this.isZoneTool()) {
        this.selectTool('zone-polygon');
      }
      this.zonesChanged();
    });
    return row;
  }

  /** Katman diyalogunu yeni katman (null) veya duzenleme icin acar. */
  openLayerDialog(layerId) {
    const layer = layerId ? findLayer(this.zones, layerId) : null;
    this.layerDialogTarget = layerId;
    $('layer-dialog-title').textContent = layer ? 'Bölge katmanını düzenle' : 'Yeni bölge katmanı';
    $('layer-submit').textContent = layer ? 'Kaydet' : 'Oluştur';
    $('layer-preset-row').hidden = Boolean(layer);
    $('layer-delete').hidden = !layer;
    $('layer-dialog').querySelector('[data-error]').textContent = '';
    if (layer) {
      $('layer-name').value = layer.name;
      $('layer-color').value = layer.color;
      $('layer-mask-value').value = String(layer.mask_value);
      fillPropertyRows($('layer-props'), layer.properties);
    } else {
      $('layer-preset').value = LAYER_PRESETS[0].key;
      this.applyLayerPreset();
    }
    this.updateLayerIdNote();
    $('layer-dialog').showModal();
    $('layer-name').focus();
  }

  /** Secili sablonun ad, renk, maske degeri ve ozelliklerini forma yazar. */
  applyLayerPreset() {
    const preset = LAYER_PRESETS.find((item) => item.key === $('layer-preset').value);
    const sameName = this.zones.layers.filter((l) => l.name.startsWith(preset.name)).length;
    $('layer-name').value = sameName ? `${preset.name} ${sameName + 1}` : preset.name;
    $('layer-color').value = preset.color;
    $('layer-mask-value').value = String(preset.maskValue);
    fillPropertyRows($('layer-props'), preset.properties);
    this.updateLayerIdNote();
  }

  /** Katmanin dosya adi olacak kimligini gosterir. */
  updateLayerIdNote() {
    const target = this.layerDialogTarget;
    const id = target ?? makeLayerId($('layer-name').value || 'katman',
      this.zones.layers.map((layer) => layer.id));
    $('layer-id-note').textContent = target
      ? `Kimlik: ${id} (değişmez; maske dosyası masks/${id}.pgm)`
      : `Kimlik: ${id} → maske dosyası masks/${id}.pgm. Maske değeri bölge içindeki hücrelere `
        + 'yazılır (bölge dışı 0).';
  }

  /** Katman diyalogundaki degerleri yeni katman olarak ekler veya mevcut katmana yazar. */
  async saveLayerDialog() {
    const name = $('layer-name').value.trim();
    const maskValue = Number($('layer-mask-value').value);
    if (!name) {
      throw new Error('Katman adı boş olamaz.');
    }
    if (!Number.isInteger(maskValue) || maskValue < 0 || maskValue > 100) {
      throw new Error('Maske değeri 0 ile 100 arasında tamsayı olmalı.');
    }
    const fields = {
      name, color: $('layer-color').value, mask_value: maskValue,
      properties: readPropertyRows($('layer-props')),
    };
    const target = this.layerDialogTarget;
    if (target) {
      this.changeZones((zones) => Object.assign(findLayer(zones, target), fields),
        { tool: 'layer-edit', layer: target });
      return;
    }
    const id = makeLayerId(name, this.zones.layers.map((layer) => layer.id));
    this.changeZones((zones) => zones.layers.push({ id, ...fields, visible: true, zones: [] }),
      { tool: 'layer-add', layer: id });
    this.activeLayerId = id;
    this.selectTool('zone-polygon');
    this.zonesChanged();
  }

  /** Duzenlenen katmani (bolgeleriyle) onay alarak siler; geri alinabilir. */
  async deleteLayer() {
    const layer = findLayer(this.zones, this.layerDialogTarget);
    if (!layer) {
      return;
    }
    $('layer-dialog').close('cancel');
    const ok = await this.confirm(`“${layer.name}” silinsin mi?`,
      `Katmandaki ${layer.zones.length} bölge de silinir. Ctrl+Z ile geri alabilirsin; `
      + 'kaydedilmiş eski revizyonlar etkilenmez.', 'Katmanı sil');
    if (ok) {
      this.changeZones((zones) => { zones.layers = zones.layers.filter((l) => l.id !== layer.id); },
        { tool: 'layer-delete', layer: layer.id });
    }
  }

  /** Secili bolgenin adini ve ozelliklerini paneldeki degerlerle gunceller. */
  updateSelectedZoneMeta() {
    const ref = this.selectedZone;
    const zone = this.selectedZoneObject();
    if (!zone) {
      return;
    }
    const name = $('zone-name').value.trim();
    const properties = readPropertyRows($('zone-props'));
    if (name === zone.name && JSON.stringify(properties) === JSON.stringify(zone.properties)) {
      return;
    }
    this.changeZones((zones) => Object.assign(findZone(zones, ref), { name, properties }),
      { tool: 'zone-edit', layer: ref.layerId, zone: ref.zoneId });
  }

  /** Secili bolgeyi baska bir katmana tasir. */
  moveSelectedZone(targetLayerId) {
    const ref = this.selectedZone;
    if (!ref || ref.layerId === targetLayerId) {
      return;
    }
    const target = findLayer(this.zones, targetLayerId);
    const newId = makeZoneId(target);
    this.changeZones((zones) => {
      const source = findLayer(zones, ref.layerId);
      const zone = source.zones.find((item) => item.id === ref.zoneId);
      source.zones = source.zones.filter((item) => item !== zone);
      findLayer(zones, targetLayerId).zones.push({ ...zone, id: newId });
    }, { tool: 'zone-move-layer', layer: targetLayerId, zone: newId, from: ref.layerId });
    this.selectZone({ layerId: targetLayerId, zoneId: newId });
  }

  // ---- Kaydetme ve etkinlestirme ----------------------------------------------------

  /** Kaydet diyalogunu acar. */
  async openSaveDialog() {
    if (!this.grid || !this.history.isDirty()) {
      return;
    }
    await this.analysis.ensureFresh();
    const gate = this.analysis.gateInfo();
    $('save-report-text').textContent = gate.text;
    $('save-approve-row').hidden = !gate.red;
    $('save-approve-red').checked = false;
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
    const gate = this.analysis.gateInfo();
    const approvedRed = $('save-approve-red').checked;
    if (gate.red && !approvedRed) {
      throw new Error('Raporda kırmızı uyarı var; kaydetmek için onay kutusunu işaretle.');
    }
    const offset = this.doc.canvasOffset;
    const record = await api.saveRevision(this.mapId, {
      parent: this.revision,
      note,
      width: this.grid.width,
      height: this.grid.height,
      canvas: offset ? { x0: offset.x0, y0: offset.y0, width: this.grid.width, height: this.grid.height } : undefined,
      pixels_b64: api.bytesToBase64(this.grid.data),
      operations: this.collectOperations(),
      zones: this.zones,
      waypoints: this.waypoints,
      edits: this.analysis.buildEdits(approvedRed),
    });
    if (offset) {
      // Boyut/origin degisti: gecmis eski tuvale ait oldugundan kaydedilen revizyon yeniden yuklenir.
      await deleteDraft(this.mapId);
      this.mapInfo = await api.getMap(this.mapId);
      await this.loadRevision(record.revision);
      toast(`${record.revision} kaydedildi (tuval değişti; geri alma geçmişi sıfırlandı).`, 'success');
      return;
    }
    this.revisionEdits = { level: gate.report ? gate.report.level : null, red: gate.red, approved_red: approvedRed };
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
    const record = this.mapInfo.revisions.find((entry) => entry.revision === this.revision);
    const canvasNote = record && record.canvas
      ? ' Bu revizyon tuvali kırptı/genişletti: origin değişti (hücrelerin dünya koordinatları aynı); robota yüklemeden önce AMCL ilk pozunu ve kat hizalamasını kontrol et.' : '';
    const redNote = this.revisionEdits && this.revisionEdits.red
      ? ` DİKKAT: bu revizyonun kayıt raporunda kırmızı uyarı var (${this.revisionEdits.approved_red ? 'kaydederken onaylandı' : 'onaysız'}).`
      : '';
    const ok = await this.confirm(`${this.revision} etkinleştirilsin mi?`,
      `Nav2'nin okuduğu ${this.mapId}/map.yaml bu revizyona yönlendirilecek. `
      + `Çalışan navigasyon yeni haritayı bir sonraki açılışında kullanır. Eski revizyonlar silinmez.${redNote}${canvasNote}`,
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
    await this.refreshMaps(mapId);
    toast(`${mapId} oluşturuldu.`, 'success');
  }

  /** Ice aktarma diyalogunu kokteki dosyalarla acar. */
  async openImportDialog() {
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

// Harita alanlari etkin belgeye yonlenir: araclar ve arayuz editor.grid, editor.history
// gibi eski adlarla calismaya devam eder; belge degisince hepsi birlikte degisir.
for (const name of DOCUMENT_FIELDS) {
  Object.defineProperty(Editor.prototype, name, {
    get() {
      return this.doc[name];
    },
    set(value) {
      this.doc[name] = value;
    },
    configurable: true,
  });
}

window.mapEditor = new Editor();
