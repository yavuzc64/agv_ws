// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Tuval kirpma/genisletme hesaplari (DOM'suz). Dikdortgen mevcut izgaranin hucre
 * koordinatindadir: {x0, y0, width, height}; izgarayi asan kisim genisletmedir ve
 * bilinmeyenle (205) doldurulur. Hicbir hucrenin dunya koordinati degismez: origin
 * sunucudaki store.py _cropped_meta ile ayni formulle yeniden hesaplanir.
 */

import { labelComponents } from './filters/components.mjs';
import { L_FREE } from './filters/labels.mjs';
import { pickInner } from './filters/leaks.mjs';
import { Grid, UNKNOWN } from './grid.mjs';

/** En buyuk harita hucre sayisi (sunucudaki MAX_MAP_CELLS ile ayni). */
export const MAX_MAP_CELLS = 4000 * 4000;

/** Dikdortgeni gecerli (pozitif boyut, sinir icinde) mi diye denetler; hata metni veya null. */
export function checkCanvasRect(rect) {
  if (![rect.x0, rect.y0, rect.width, rect.height].every(Number.isInteger)) {
    return 'Tuval tam sayı hücre olmalı.';
  }
  if (rect.width <= 0 || rect.height <= 0) {
    return 'Tuval boş olamaz.';
  }
  if (rect.width * rect.height > MAX_MAP_CELLS) {
    return 'Tuval en çok 4000 × 4000 hücre olabilir.';
  }
  return null;
}

/** Izgaranin dikdortgenle belirtilen yeni tuvalini kurar; disarida kalan hucreler bilinmeyen. */
export function resizeGrid(grid, rect) {
  const data = new Uint8Array(rect.width * rect.height).fill(UNKNOWN);
  const left = Math.max(0, rect.x0);
  const right = Math.min(grid.width, rect.x0 + rect.width);
  const top = Math.max(0, rect.y0);
  const bottom = Math.min(grid.height, rect.y0 + rect.height);
  for (let y = top; y < bottom; y++) {
    for (let x = left; x < right; x++) {
      data[(y - rect.y0) * rect.width + (x - rect.x0)] = grid.data[y * grid.width + x];
    }
  }
  return new Grid(rect.width, rect.height, data);
}

/** Yeni tuvalin metadatasi: origin, dunya koordinatlari ayni kalacak sekilde yeniden hesaplanir. */
export function croppedMeta(meta, gridHeight, rect) {
  const resolution = meta.resolution;
  return {
    ...meta,
    origin: [
      Math.round((meta.origin[0] + rect.x0 * resolution) * 1e6) / 1e6,
      Math.round((meta.origin[1] + (gridHeight - (rect.y0 + rect.height)) * resolution) * 1e6) / 1e6,
      meta.origin[2],
    ],
  };
}

/** Bilinmeyen olmayan hucrelerin sinir kutusu artı pay [hucre]; hic bilinen yoksa null. */
export function knownAreaRect(grid, marginCells) {
  let x0 = Infinity;
  let y0 = Infinity;
  let x1 = -Infinity;
  let y1 = -Infinity;
  for (let y = 0; y < grid.height; y++) {
    for (let x = 0; x < grid.width; x++) {
      if (grid.data[y * grid.width + x] !== UNKNOWN) {
        if (x < x0) x0 = x;
        if (x > x1) x1 = x;
        if (y < y0) y0 = y;
        if (y > y1) y1 = y;
      }
    }
  }
  if (x1 < 0) {
    return null;
  }
  return { x0: x0 - marginCells, y0: y0 - marginCells, width: x1 - x0 + 1 + 2 * marginCells, height: y1 - y0 + 1 + 2 * marginCells };
}

/** Tum kenarlardan pay kadar genisletilmis dikdortgen. */
export function expandedRect(grid, marginCells) {
  return { x0: -marginCells, y0: -marginCells, width: grid.width + 2 * marginCells, height: grid.height + 2 * marginCells };
}

/**
 * F4 ic alanini kapsayan dikdortgen (+pay): ic alan = tohumlari iceren 4-komsu bos bilesen(ler),
 * tohum yoksa en buyuk bos bilesen. Sinir kutusu 1 hucre (iceri bakan duvar) buyutulur, sonra
 * marginCells eklenir. labels F1 etiketleridir (labelsFromPixels). Ic alan yoksa null.
 */
export function innerAreaRect(labels, width, height, seeds, marginCells) {
  const free = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) {
    free[i] = labels[i] === L_FREE ? 1 : 0;
  }
  const components = labelComponents(free, width, height, 4);
  const inner = pickInner(components, seeds);
  if (inner.size === 0) {
    return null;
  }
  let x0 = Infinity;
  let y0 = Infinity;
  let x1 = -Infinity;
  let y1 = -Infinity;
  for (const id of inner) {
    const box = components.bounds[id];
    x0 = Math.min(x0, box.x0);
    y0 = Math.min(y0, box.y0);
    x1 = Math.max(x1, box.x1);
    y1 = Math.max(y1, box.y1);
  }
  const pad = marginCells + 1;
  return { x0: x0 - pad, y0: y0 - pad, width: x1 - x0 + 1 + 2 * pad, height: y1 - y0 + 1 + 2 * pad };
}

/** Dikdortgeni izgara sinirina kirpar (kirpma haritayi buyutmesin); kesisim bossa null. */
export function clampRectToGrid(rect, grid) {
  const x0 = Math.max(0, rect.x0);
  const y0 = Math.max(0, rect.y0);
  const x1 = Math.min(grid.width, rect.x0 + rect.width);
  const y1 = Math.min(grid.height, rect.y0 + rect.height);
  return x1 > x0 && y1 > y0 ? { x0, y0, width: x1 - x0, height: y1 - y0 } : null;
}
