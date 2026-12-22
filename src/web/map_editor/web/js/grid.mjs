// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Harita hucre izgarasi ve degisiklik kaydedici.
 * Pikseller map_server PGM sirasindadir: satir 0 haritanin ustu (en buyuk y).
 */

/** Dolu hucre degeri (map_saver trinary). */
export const OCCUPIED = 0;
/** Bilinmeyen hucre degeri. */
export const UNKNOWN = 205;
/** Bos hucre degeri. */
export const FREE = 254;

/** Hucre degerlerinin arayuz adlari. */
export const VALUE_NAMES = { [OCCUPIED]: 'Dolu', [FREE]: 'Boş', [UNKNOWN]: 'Bilinmeyen' };

/** Satir satir 8 bit hucre izgarasi. */
export class Grid {
  /** Izgarayi verilen boyut ve veriyle kurar; veri verilmezse bilinmeyenle doldurur. */
  constructor(width, height, data = null) {
    this.width = width;
    this.height = height;
    this.data = data ?? new Uint8Array(width * height).fill(UNKNOWN);
    if (this.data.length !== width * height) {
      throw new Error('izgara verisi boyutla uyusmuyor');
    }
  }

  /** Hucre izgaranin icindeyse true dondurur. */
  inBounds(x, y) {
    return x >= 0 && y >= 0 && x < this.width && y < this.height;
  }

  /** Hucre degerini dondurur; disaridaysa -1. */
  get(x, y) {
    return this.inBounds(x, y) ? this.data[y * this.width + x] : -1;
  }
}

/**
 * Bir cizim isleminin degistirdigi hucreleri eski degerleriyle kaydeder.
 * Ayni hucre bir islemde birden cok kez yazilsa da ilk eski deger saklanir;
 * boylece geri alma islemi tek adimda baslangic durumuna doner.
 */
export class EditRecorder {
  /** Kaydediciyi izgaraya baglar. */
  constructor(grid) {
    this.grid = grid;
    this.touched = null;
    this.indices = [];
    this.oldValues = [];
    this.dirty = null;
  }

  /** Hucreyi yazar ve ilk kez dokunuluyorsa eski degerini saklar. */
  set(x, y, value) {
    const grid = this.grid;
    if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) {
      return;
    }
    const index = y * grid.width + x;
    const old = grid.data[index];
    if (old === value) {
      return;
    }
    if (this.touched === null) {
      this.touched = new Uint8Array(grid.width * grid.height);
    }
    if (!this.touched[index]) {
      this.touched[index] = 1;
      this.indices.push(index);
      this.oldValues.push(old);
    }
    grid.data[index] = value;
    this.extendDirty(x, y);
  }

  /** Ekranda yeniden cizilecek dikdortgeni hucreyi kapsayacak sekilde buyutur. */
  extendDirty(x, y) {
    const d = this.dirty;
    if (d === null) {
      this.dirty = { x0: x, y0: y, x1: x, y1: y };
      return;
    }
    if (x < d.x0) d.x0 = x;
    if (y < d.y0) d.y0 = y;
    if (x > d.x1) d.x1 = x;
    if (y > d.y1) d.y1 = y;
  }

  /** Son cagridan beri degisen dikdortgeni verir ve sifirlar; degisiklik yoksa null. */
  takeDirty() {
    const dirty = this.dirty;
    this.dirty = null;
    return dirty;
  }

  /** Kaydi geri alinabilir bir girdiye cevirir; hic hucre degismediyse null. */
  finish(operation) {
    if (this.indices.length === 0) {
      return null;
    }
    const indices = Int32Array.from(this.indices);
    const newValues = new Uint8Array(indices.length);
    for (let k = 0; k < indices.length; k++) {
      newValues[k] = this.grid.data[indices[k]];
    }
    return {
      indices,
      oldValues: Uint8Array.from(this.oldValues),
      newValues,
      bounds: boundsOfIndices(indices, this.grid.width),
      operation,
    };
  }
}

/** Dogrusal hucre indekslerini kapsayan dikdortgeni hesaplar. */
export function boundsOfIndices(indices, width) {
  let x0 = Infinity;
  let y0 = Infinity;
  let x1 = -Infinity;
  let y1 = -Infinity;
  for (let k = 0; k < indices.length; k++) {
    const x = indices[k] % width;
    const y = (indices[k] - x) / width;
    if (x < x0) x0 = x;
    if (y < y0) y0 = y;
    if (x > x1) x1 = x;
    if (y > y1) y1 = y;
  }
  return { x0, y0, x1, y1 };
}
