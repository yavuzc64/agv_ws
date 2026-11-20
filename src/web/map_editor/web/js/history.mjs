// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Geri al / yinele gecmisi ve kaydedilmemis degisiklik takibi.
 * Iki tur girdi vardir:
 *   - hucre girdisi: EditRecorder.finish() ciktisi (degisen hucreler, eski/yeni degerler);
 *     geri alma izgaraya burada uygulanir.
 *   - bolge girdisi: {kind: 'zones', before, after, operation}; belge anlik goruntuleri
 *     kucuk oldugu icin butun belge saklanir, uygulamayi editor yapar.
 *   - nokta girdisi: {kind: 'waypoints', before, after, operation}; bolge girdisi gibi belge
 *     anlik goruntusu saklanir.
 *   - tuval girdisi: {kind: 'canvas', before, after, operation}; kirpma/genisletme izgara
 *     boyutunu degistirir, onceki/sonraki izgara anlik goruntusu saklanir (editor uygular).
 * Her girdide istege bagli `link: {id, docs: [mapId, ...]}` olabilir: birden cok belgeye
 * ayni anda yazilan islemde her belgenin gecmisine ayni `id` ile girdi konur; geri alma
 * kurali document.mjs canUndoLinked'dedir (girdi yalniz tum bagli belgelerin tepesindeyse alinir).
 */

/** Varsayilan en fazla geri alinabilir islem sayisi. */
export const DEFAULT_HISTORY_LIMIT = 2000;

/** Izgarayi degistirmeyen (belge anlik goruntusu tasiyan) girdi turleri. */
const DOCUMENT_KINDS = new Set(['zones', 'canvas', 'waypoints']);

/** Hicbir gecmis girdisine esit olmayan isaret; durum kaydedilmemis sayilir. */
const UNSAVED = Object.freeze({ unsaved: true });

/** Cizim islemlerinin geri al / yinele yiginlari. */
export class History {
  /** Bos gecmis kurar. */
  constructor(limit = DEFAULT_HISTORY_LIMIT) {
    this.limit = limit;
    this.undoStack = [];
    this.redoStack = [];
    this.savedTop = null;
    this.trimmed = false;
  }

  /** Yeni islemi ekler; yinele yigini temizlenir. */
  push(entry) {
    this.undoStack.push(entry);
    this.redoStack = [];
    if (this.undoStack.length > this.limit) {
      this.undoStack.shift();
      this.trimmed = true;
    }
  }

  /** Son islemi geri alir; hucre girdisini izgaraya uygular ve girdiyi (yoksa null) dondurur. */
  undo(grid) {
    const entry = this.undoStack.pop();
    if (!entry) {
      return null;
    }
    if (!DOCUMENT_KINDS.has(entry.kind)) {
      applyValues(grid, entry.indices, entry.oldValues);
    }
    this.redoStack.push(entry);
    return entry;
  }

  /** Geri alinan son islemi yeniden uygular ve girdiyi (yoksa null) dondurur. */
  redo(grid) {
    const entry = this.redoStack.pop();
    if (!entry) {
      return null;
    }
    if (!DOCUMENT_KINDS.has(entry.kind)) {
      applyValues(grid, entry.indices, entry.newValues);
    }
    this.undoStack.push(entry);
    return entry;
  }

  /** Geri alinacak islem varsa true. */
  canUndo() {
    return this.undoStack.length > 0;
  }

  /** Yinelenecek islem varsa true. */
  canRedo() {
    return this.redoStack.length > 0;
  }

  /** Su anki durumu kaydedilmis olarak isaretler. */
  markSaved() {
    this.savedTop = this.undoStack.at(-1) ?? null;
  }

  /** Durumu kaydedilmemis olarak isaretler (ornegin taslaktan geri yuklenince). */
  markUnsaved() {
    this.savedTop = UNSAVED;
  }

  /** Son kayittan sonra degisiklik varsa true. */
  isDirty() {
    return (this.undoStack.at(-1) ?? null) !== this.savedTop;
  }

  /**
   * Yuklenen revizyondan bu yana uygulanmis islem tanimlari.
   * Gecmis sinira takilip kirpildiysa liste eksiktir; complete false olur.
   */
  operations() {
    return {
      complete: !this.trimmed,
      operations: this.undoStack.map((entry) => entry.operation),
    };
  }
}

/** Hucre indekslerine verilen degerleri yazar. */
function applyValues(grid, indices, values) {
  for (let k = 0; k < indices.length; k++) {
    grid.data[indices[k]] = values[k];
  }
}
