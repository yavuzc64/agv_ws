// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Geri al / yinele gecmisi ve kaydedilmemis degisiklik takibi.
 * Her girdi EditRecorder.finish() ciktisidir: degisen hucreler, eski ve yeni degerler.
 */

/** Varsayilan en fazla geri alinabilir islem sayisi. */
export const DEFAULT_HISTORY_LIMIT = 300;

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

  /** Son islemi geri alir; degisen dikdortgeni veya null dondurur. */
  undo(grid) {
    const entry = this.undoStack.pop();
    if (!entry) {
      return null;
    }
    applyValues(grid, entry.indices, entry.oldValues);
    this.redoStack.push(entry);
    return entry.bounds;
  }

  /** Geri alinan son islemi yeniden uygular; degisen dikdortgeni veya null dondurur. */
  redo(grid) {
    const entry = this.redoStack.pop();
    if (!entry) {
      return null;
    }
    applyValues(grid, entry.indices, entry.newValues);
    this.undoStack.push(entry);
    return entry.bounds;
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
