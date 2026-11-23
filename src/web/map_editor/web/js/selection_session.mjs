// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Secim donusum oturumu (DOM'suz). Bir secim tasinip dondurulup cevrilirken her adim ayri
 * bir geri alma girdisi olabilsin diye izgara HER ADIMDA ORIJINAL parcadan yeniden cizilir:
 *   - Onceki adimin kapladigi hucreler "altindaki deger"ine geri doner (oturum basinda
 *     o hucrede olan deger; kaynak hucrelerde bosaltma degeri).
 *   - Yeni durumun kapladigi hucreler orijinal parcadan (en yakin komsu) yazilir.
 * Boylece art arda donmeler kalite kaybettirmez (3 derece + 2 derece = dogrudan 5 derece),
 * baska icerigin ustune tasinip geri gelinirse alttaki icerik geri gelir ve her adim
 * EditRecorder farkiyla tek basina geri alinabilir.
 *
 * Durum {dx, dy, theta, flipH, flipV, rendered}: pose, pivot etrafinda theta [rad, hucre
 * cercevesinde saat yonu +] donme ve (dx, dy) [hucre] otelemedir; flip parca kendi kutusunda
 * aynalanir. rendered=false: izgara henuz oturumdan etkilenmedi.
 */

import { extractPatch, flipPatch, poseAbout, transformedCells, transformedCorners } from './selection.mjs';

let nextSessionNumber = 1;

/** Ozdes (hic islem yapilmamis) durum. */
export const INITIAL_STATE = Object.freeze({ dx: 0, dy: 0, theta: 0, flipH: false, flipV: false, rendered: false });

/** Bir secimin donusum oturumu. */
export class TransformSession {
  /**
   * Oturumu kurar. mask verilirse secili hucreler kaynaktir (parca izgaradan alinir);
   * patch verilirse (pano) kaynak yoktur. vacateValue: kaynagin bosaltma degeri veya null (kopya).
   */
  constructor(grid, { mask = null, patch = null, vacateValue = null, preserveWalls = false }) {
    this.id = `s${nextSessionNumber++}`;
    this.preserveWalls = preserveWalls;
    this.original = patch ?? extractPatch(grid, mask);
    this.sourceMask = mask;
    this.vacateValue = mask ? vacateValue : null;
    this.pivot = [this.original.x0 + this.original.width / 2, this.original.y0 + this.original.height / 2];
    this.base = new Map();
    this.sourceIndices = [];
    if (mask) {
      const { x0, y0, width, height, mask: local } = this.original;
      for (let y = 0; y < height; y++) {
        for (let x = 0; x < width; x++) {
          if (local[y * width + x]) {
            const index = (y0 + y) * grid.width + x0 + x;
            this.sourceIndices.push(index);
            this.base.set(index, grid.data[index]);
          }
        }
      }
    }
    this.patches = new Map([['00', this.original]]);
    this.state = { ...INITIAL_STATE };
    this.coverage = new Int32Array(0);
  }

  /** Cevirme bayraklarina gore parca (onbellekli). */
  patchFor(flipH, flipV) {
    const key = `${flipH ? 1 : 0}${flipV ? 1 : 0}`;
    if (!this.patches.has(key)) {
      this.patches.set(key, flipPatch(this.original, flipH, flipV));
    }
    return this.patches.get(key);
  }

  /** Durumun hucre cercevesindeki rijit donusumu. */
  transformOf(state = this.state) {
    return poseAbout(this.pivot, state.dx, state.dy, state.theta);
  }

  /** Durumdaki parcanin donusturulmus dort kosesi. */
  corners(state = this.state) {
    return transformedCorners(this.patchFor(state.flipH, state.flipV), this.transformOf(state));
  }

  /** Oturum hucreye dokunmadiginda gorunecek deger (kaynakta bosaltma degeri, digerlerinde ilk deger). */
  shown(index) {
    return this.vacateValue !== null && this.sourceMask && this.sourceMask[index] ? this.vacateValue : this.base.get(index);
  }

  /** Durumun kapsadigi hucreleri hesaplar (izgaraya yazmaz). */
  coverageOf(grid, state) {
    return transformedCells(this.patchFor(state.flipH, state.flipV), this.transformOf(state),
      grid.width, grid.height, { preserveWalls: this.preserveWalls });
  }

  /**
   * Izgarayi yeni durumu gosterecek sekilde recorder'a yazar: onceki kaplama altindaki degere
   * doner, yeni kaplama orijinal parcadan yazilir. Ayni recorder'a arka arkaya cagrilabilir
   * (surukleme); recorder ilk eski degerleri sakladigi icin tek girdi tum surukleme olur.
   */
  render(recorder, state) {
    const grid = recorder.grid;
    const width = grid.width;
    const put = (index, value) => recorder.set(index % width, Math.floor(index / width), value);
    for (const index of this.coverage) {
      put(index, this.shown(index));
    }
    if (!this.state.rendered) {
      if (this.vacateValue !== null) {
        for (const index of this.sourceIndices) {
          put(index, this.vacateValue);
        }
      }
    }
    const cells = this.coverageOf(grid, state);
    for (let k = 0; k < cells.indices.length; k++) {
      const index = cells.indices[k];
      if (!this.base.has(index)) {
        this.base.set(index, grid.data[index]);
      }
      put(index, cells.values[k]);
    }
    this.coverage = cells.indices;
    this.state = { ...state, rendered: true };
  }

  /** Izgaraya dokunmadan oturum durumunu esler (geri al / yinele sonrasi). */
  setState(grid, state) {
    this.state = { ...state };
    this.coverage = state.rendered ? this.coverageOf(grid, state).indices : new Int32Array(0);
  }

  /** Donme merkezini degistirir; mevcut donusum ayni kalir (dx, dy yeniden hesaplanir). */
  setPivot(point) {
    const c = Math.cos(this.state.theta);
    const s = Math.sin(this.state.theta);
    // T(p) = R(p - pivot) + pivot + d ayni T icin yeni pivot p2: d2 = T(p2) - p2.
    const mapped = { x: c * (point[0] - this.pivot[0]) - s * (point[1] - this.pivot[1]) + this.pivot[0] + this.state.dx, y: s * (point[0] - this.pivot[0]) + c * (point[1] - this.pivot[1]) + this.pivot[1] + this.state.dy };
    this.state = { ...this.state, dx: mapped.x - point[0], dy: mapped.y - point[1] };
    this.pivot = [point[0], point[1]];
  }

  /** Oturumun su an gosterdigi hucrelerin dizinleri: kaplama, henuz cizilmediyse kaynak. */
  shownIndices() {
    return this.state.rendered ? this.coverage : Int32Array.from(this.sourceIndices);
  }
}
