// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Hucre secimi ve secili bolgenin dondurulup tasinmasi (DOM'suz).
 *
 * Secim maskesi tum izgara boyutunda Uint8Array'dir (1: secili). Secili bolge "parca"
 * (patch) olarak kopyalanir; parca rijit donusumle (transform2d: hucre koordinatinda
 * dondur + oteleme) hedef hucrelere yeniden orneklenir. Yeniden ornekleme en yakin
 * komsudur: cikti yalniz kaynaktaki degerleri (0, 205, 254) icerir, ara gri uretilmez.
 * Tum yazimlar EditRecorder'a yapilir; uygulama tek geri alinabilir islemdir.
 */

import { OCCUPIED } from './grid.mjs';
import { applyTransform, invertTransform } from './transform2d.mjs';

/** Dolu bantlari kopartmamak icin "duvarlari koru" kipinde hucre basina ornek yaricapi. */
const SUBSAMPLE_OFFSET = 0.25;

/** Bos maske (hicbir hucre secili degil). */
export function emptyMask(width, height) {
  return new Uint8Array(width * height);
}

/** Maskedeki secili hucre sayisi. */
export function maskCount(mask) {
  let count = 0;
  for (let k = 0; k < mask.length; k++) {
    count += mask[k];
  }
  return count;
}

/** Secili hucreleri kapsayan dikdortgen (dahil); secim bossa null. */
export function maskBounds(mask, width, height) {
  let x0 = Infinity;
  let y0 = Infinity;
  let x1 = -Infinity;
  let y1 = -Infinity;
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      if (mask[y * width + x]) {
        if (x < x0) x0 = x;
        if (x > x1) x1 = x;
        if (y < y0) y0 = y;
        if (y > y1) y1 = y;
      }
    }
  }
  return x1 < 0 ? null : { x0, y0, x1, y1 };
}

/**
 * Surekli hucre koordinatli cokgenin icinde merkezi kalan hucreleri secer (cift-tek kurali,
 * tarama cizgisi hucre merkezi yuksekliginde). Dondurulmus dikdortgen ve kement icindir.
 */
export function maskFromPolygon(width, height, corners) {
  const mask = emptyMask(width, height);
  if (corners.length < 3) {
    return mask;
  }
  const ys = corners.map((p) => p[1]);
  const top = Math.max(0, Math.floor(Math.min(...ys)));
  const bottom = Math.min(height - 1, Math.ceil(Math.max(...ys)));
  for (let row = top; row <= bottom; row++) {
    const scanY = row + 0.5;
    const crossings = [];
    for (let k = 0; k < corners.length; k++) {
      const [ax, ay] = corners[k];
      const [bx, by] = corners[(k + 1) % corners.length];
      // Alt uc dahil, ust uc haric: ayni koseden gecen iki kenar iki kez sayilmaz.
      if ((ay <= scanY && by > scanY) || (by <= scanY && ay > scanY)) {
        crossings.push(ax + ((scanY - ay) / (by - ay)) * (bx - ax));
      }
    }
    crossings.sort((a, b) => a - b);
    for (let k = 0; k + 1 < crossings.length; k += 2) {
      const first = Math.max(0, Math.ceil(crossings[k] - 0.5));
      const last = Math.min(width - 1, Math.floor(crossings[k + 1] - 0.5));
      for (let x = first; x <= last; x++) {
        mask[row * width + x] = 1;
      }
    }
  }
  return mask;
}

/**
 * Sihirli degnek: tiklanan hucreyle ayni degerdeki bagli bolgeyi secer. Dolu hucrede
 * 8-komsuluk (capraz duvar tek parca), digerlerinde 4-komsuluk kullanilir.
 */
export function wandMask(grid, x, y) {
  const mask = emptyMask(grid.width, grid.height);
  const target = grid.get(x, y);
  if (target < 0) {
    return mask;
  }
  const neighbors = target === OCCUPIED
    ? [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]]
    : [[1, 0], [-1, 0], [0, 1], [0, -1]];
  const stack = [y * grid.width + x];
  mask[stack[0]] = 1;
  while (stack.length > 0) {
    const index = stack.pop();
    const cx = index % grid.width;
    const cy = (index - cx) / grid.width;
    for (const [dx, dy] of neighbors) {
      const nx = cx + dx;
      const ny = cy + dy;
      if (grid.get(nx, ny) === target && !mask[ny * grid.width + nx]) {
        mask[ny * grid.width + nx] = 1;
        stack.push(ny * grid.width + nx);
      }
    }
  }
  return mask;
}

/** Iki maskeyi birlestirir: 'replace' (yalniz ikinci), 'add' (birlesim), 'subtract' (fark). */
export function combineMasks(base, other, operation) {
  if (operation === 'replace' || !base) {
    return other.slice();
  }
  const result = base.slice();
  for (let k = 0; k < result.length; k++) {
    if (operation === 'add' && other[k]) {
      result[k] = 1;
    } else if (operation === 'subtract' && other[k]) {
      result[k] = 0;
    }
  }
  return result;
}

/** Hucre dizinlerinden maske kurar. */
export function maskFromIndices(width, height, indices) {
  const mask = emptyMask(width, height);
  for (const index of indices) {
    mask[index] = 1;
  }
  return mask;
}

/** Secili hucreleri sinir kutusuna gore yerel bir parcaya kopyalar; secim bossa null. */
export function extractPatch(grid, mask) {
  const bounds = maskBounds(mask, grid.width, grid.height);
  if (!bounds) {
    return null;
  }
  const width = bounds.x1 - bounds.x0 + 1;
  const height = bounds.y1 - bounds.y0 + 1;
  const values = new Uint8Array(width * height);
  const local = new Uint8Array(width * height);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const source = (bounds.y0 + y) * grid.width + bounds.x0 + x;
      if (mask[source]) {
        local[y * width + x] = 1;
        values[y * width + x] = grid.data[source];
      }
    }
  }
  return { x0: bounds.x0, y0: bounds.y0, width, height, values, mask: local };
}

/**
 * Parcayi kendi sinir kutusunda yatay ve/veya dikey aynalar (yeni parca; konum ve boyut ayni).
 * Cevirme dondurme/oteleme donusumunden once parca iceriginde yapilir; boylece donusum rijit kalir.
 */
export function flipPatch(patch, horizontal, vertical) {
  const values = new Uint8Array(patch.values.length);
  const mask = new Uint8Array(patch.mask.length);
  for (let y = 0; y < patch.height; y++) {
    for (let x = 0; x < patch.width; x++) {
      const source = (vertical ? patch.height - 1 - y : y) * patch.width + (horizontal ? patch.width - 1 - x : x);
      values[y * patch.width + x] = patch.values[source];
      mask[y * patch.width + x] = patch.mask[source];
    }
  }
  return { ...patch, values, mask };
}

/** Parcadaki secili hucre sayisi. */
export function patchCount(patch) {
  return maskCount(patch.mask);
}

/**
 * Pivot noktasi etrafinda theta [rad] dondurup (dx, dy) oteleyen donusum:
 * p' = R(p - pivot) + pivot + (dx, dy). Hucre cercevesinde y asagi bakar; theta
 * ekranda saat yonu pozitiftir.
 */
export function poseAbout(pivot, dx, dy, theta) {
  const rotated = applyTransform({ tx: 0, ty: 0, theta }, -pivot[0], -pivot[1]);
  return { tx: rotated.x + pivot[0] + dx, ty: rotated.y + pivot[1] + dy, theta };
}

/** Parcanin donusumden sonraki dort kosesinin hucre koordinatlari. */
export function transformedCorners(patch, transform) {
  const { x0, y0, width, height } = patch;
  return [[x0, y0], [x0 + width, y0], [x0 + width, y0 + height], [x0, y0 + height]]
    .map(([x, y]) => applyTransform(transform, x, y));
}

/**
 * Donusturulmus parcanin hedef hucrelerini bulur. Hedef hucre merkezi ters donusumle
 * kaynak parcaya eslenir; secili kaynak hucreye dusuyorsa hucre kapsanir.
 * preserveWalls: her hucre 2x2 alt ornekle okunur; herhangi bir ornek dolu hucreye
 * duserse hucre dolu olur (cizgi duvar hicbir aciyla kopmaz, en fazla 1 hucre kalinlasir).
 * Donus: {indices: Int32Array, values: Uint8Array}.
 */
export function transformedCells(patch, transform, gridWidth, gridHeight, { preserveWalls = false } = {}) {
  const corners = transformedCorners(patch, transform);
  const minX = Math.max(0, Math.floor(Math.min(...corners.map((p) => p.x))));
  const maxX = Math.min(gridWidth - 1, Math.ceil(Math.max(...corners.map((p) => p.x))));
  const minY = Math.max(0, Math.floor(Math.min(...corners.map((p) => p.y))));
  const maxY = Math.min(gridHeight - 1, Math.ceil(Math.max(...corners.map((p) => p.y))));
  const inverse = invertTransform(transform);
  const offsets = preserveWalls
    ? [[-SUBSAMPLE_OFFSET, -SUBSAMPLE_OFFSET], [SUBSAMPLE_OFFSET, -SUBSAMPLE_OFFSET],
      [-SUBSAMPLE_OFFSET, SUBSAMPLE_OFFSET], [SUBSAMPLE_OFFSET, SUBSAMPLE_OFFSET]]
    : [[0, 0]];
  const indices = [];
  const values = [];
  for (let y = minY; y <= maxY; y++) {
    for (let x = minX; x <= maxX; x++) {
      let covered = false;
      let value = 0;
      for (const [ox, oy] of offsets) {
        const source = applyTransform(inverse, x + 0.5 + ox, y + 0.5 + oy);
        const sx = Math.floor(source.x) - patch.x0;
        const sy = Math.floor(source.y) - patch.y0;
        if (sx < 0 || sy < 0 || sx >= patch.width || sy >= patch.height || !patch.mask[sy * patch.width + sx]) {
          continue;
        }
        const sampled = patch.values[sy * patch.width + sx];
        // Dolu hucre ornekte varsa dolu kazanir; yoksa ilk bulunan deger.
        if (!covered || sampled === OCCUPIED) {
          value = sampled;
        }
        covered = true;
      }
      if (covered) {
        indices.push(y * gridWidth + x);
        values.push(value);
      }
    }
  }
  return { indices: Int32Array.from(indices), values: Uint8Array.from(values) };
}

/**
 * Parcayi donusturup izgaraya yazar. vacateValue verilirse (sayi) parcanin kaynak
 * hucreleri once bu degerle bosaltilir (tasima/kesme); null ise kaynak degismez (kopya).
 * vacatePatch verilirse bosaltma o parcanin maskesiyle yapilir (cevrilmis parca icin).
 * Donus: yazilan hedef hucre dizinleri.
 */
export function applyPatchTransform(recorder, patch, transform, { vacateValue = null, preserveWalls = false, vacatePatch = null } = {}) {
  const grid = recorder.grid;
  if (vacateValue !== null) {
    // Cevrilmis parcada bosaltilacak yer, cevirmeden onceki (orijinal) parcanin maskesidir.
    const source = vacatePatch ?? patch;
    for (let y = 0; y < source.height; y++) {
      for (let x = 0; x < source.width; x++) {
        if (source.mask[y * source.width + x]) {
          recorder.set(source.x0 + x, source.y0 + y, vacateValue);
        }
      }
    }
  }
  const cells = transformedCells(patch, transform, grid.width, grid.height, { preserveWalls });
  for (let k = 0; k < cells.indices.length; k++) {
    const index = cells.indices[k];
    recorder.set(index % grid.width, Math.floor(index / grid.width), cells.values[k]);
  }
  return cells.indices;
}

/** Secili hucreleri verilen degerle boyar (silme/doldurma). */
export function fillMask(recorder, mask, value) {
  const { width, height } = recorder.grid;
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      if (mask[y * width + x]) {
        recorder.set(x, y, value);
      }
    }
  }
}
