// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Harita belgesi (DOM'suz): bir haritanin duzenleme durumu. Her acik harita kendi
 * izgarasini, gecmisini, bolgelerini ve analiz durumunu tasir; editor yalnizca etkin
 * belgeyi gosterir ve araclar editor uzerinden etkin belgeye yazar.
 */

import { Grid } from './grid.mjs';
import { History } from './history.mjs';
import { emptyWaypoints } from './waypoints.mjs';
import { emptyZones, findLayer } from './zones.mjs';

/** Belgenin yukleme disindaki duzenleme durumu alanlari ve ilk degerleri. */
function initialState() {
  return {
    mapInfo: null,
    revision: null,
    baseRevision: null,
    grid: null,
    meta: null,
    history: new History(),
    zones: emptyZones(),
    waypoints: emptyWaypoints(),
    activeLayerId: null,
    selectedZone: null,
    draggedZone: null,
    hiddenLayers: new Set(),
    revisionEdits: null,
    changeCounter: 0,
    draftCounter: 0,
    draftSavedAt: null,
    restoredOperations: null,
    analysisState: null,
    camera: null,
    // Kirpma/genisletme: temel revizyonun hucre koordinatinda mevcut izgaranin (0, 0) hucresi; null: boyut ayni.
    canvasOffset: null,
  };
}

/** Editorun belge alanlarini yonlendirdigi alan adlari (mapId dahil). */
export const DOCUMENT_FIELDS = ['mapId', ...Object.keys(initialState())];

/** Tek bir haritanin duzenleme belgesi. */
export class MapDocument {
  /** Bos belge kurar; harita revizyonu load ile yuklenir. */
  constructor(mapId) {
    this.mapId = mapId;
    Object.assign(this, initialState());
  }

  /** Kaydedilmemis degisiklik varsa true. */
  isDirty() {
    return this.history.isDirty();
  }

  /**
   * Revizyon verisini belgeye yukler ve gecmisi sifirlar.
   * data: {width, height, pixels (Uint8Array), meta, zones, waypoints, edits}.
   */
  load(revision, data) {
    this.grid = new Grid(data.width, data.height, data.pixels);
    this.meta = data.meta;
    this.zones = data.zones ?? emptyZones();
    this.waypoints = data.waypoints ?? emptyWaypoints();
    this.revisionEdits = data.edits ?? null;
    this.selectedZone = null;
    this.draggedZone = null;
    if (!findLayer(this.zones, this.activeLayerId)) {
      this.activeLayerId = this.zones.layers.length ? this.zones.layers[0].id : null;
    }
    this.revision = revision;
    this.baseRevision = revision;
    this.history = new History();
    this.history.markSaved();
    this.restoredOperations = null;
    this.draftSavedAt = null;
    this.changeCounter = 0;
    this.draftCounter = 0;
    this.analysisState = null;
    this.canvasOffset = null;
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
}

/**
 * Bagli gecmis girdisinin (birden cok belgeye ayni anda yazilan islem) geri alinip
 * alinamayacagini soyler: girdi, bagli oldugu belgelerin hepsinin yigin tepesindeyse
 * alinabilir. Bagi olmayan girdi her zaman alinabilir. docs: mapId -> MapDocument.
 */
export function canUndoLinked(docs, mapId) {
  const top = docs.get(mapId)?.history.undoStack.at(-1);
  if (!top) {
    return false;
  }
  if (!top.link) {
    return true;
  }
  return top.link.docs.every((otherId) => {
    const other = docs.get(otherId);
    return !other || other.history.undoStack.at(-1)?.link?.id === top.link.id;
  });
}
