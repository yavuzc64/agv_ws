// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Iki kat haritasini hizalama yardimcilari (DOM'suz): otomatik ince ayar (chamfer eslestirme)
 * ve iki harita arasindaki fark. Donusumler hucre cercevesindedir: referans hucresi -> etkin
 * hucre (transform2d {tx, ty, theta}).
 */

import { distanceToSource } from './filters/distance.mjs';
import { OCCUPIED } from './grid.mjs';
import { extractPatch, transformedCells } from './selection.mjs';
import { applyTransform, composeTransforms } from './transform2d.mjs';

/** Fark degerleri: yalniz etkinde dolu, yalniz referansta dolu, ikisinde dolu. */
export const DIFF = { NONE: 0, ACTIVE_ONLY: 1, REF_ONLY: 2, BOTH: 3 };

/** Ince ayarda kullanilan en cok ornek sayisi (hiz icin dolu hucreler seyreltilir). */
const MAX_SAMPLES = 40000;
/** Bir ornegin maliyeti bu uzakligi [hucre] asamaz: kat farklarina (asansor odasi) dayanikli. */
const DEFAULT_CAP_CELLS = 20;
/** Arama adimi: baslangic ve durma esikleri [hucre] ve [rad]. */
const START_STEP_CELLS = 4;
const START_STEP_RAD = (1 * Math.PI) / 180;
const MIN_STEP_CELLS = 0.05;
const MIN_STEP_RAD = (0.01 * Math.PI) / 180;
const MAX_ITERATIONS = 400;

/** Izgaranin dolu hucrelerinin merkezlerini en cok MAX_SAMPLES olacak sekilde dondurur. */
function occupiedSamples(grid) {
  const cells = [];
  for (let y = 0; y < grid.height; y++) {
    for (let x = 0; x < grid.width; x++) {
      if (grid.data[y * grid.width + x] === OCCUPIED) {
        cells.push([x + 0.5, y + 0.5]);
      }
    }
  }
  const stride = Math.max(1, Math.ceil(cells.length / MAX_SAMPLES));
  return cells.filter((_, k) => k % stride === 0);
}

/**
 * Referans haritanin dolu hucrelerini etkin haritaninkilere oturtmak icin donusumu iyilestirir.
 * Baslangic donusumu (initial) kullanicidan gelir; arama yalnizca yerel iyilestirmedir.
 * Donus: {transform, rmsCells, inlierRatio, costBefore, costAfter} veya ornek yoksa null.
 */
export function refineAlignment(activeGrid, refGrid, initial, { capCells = DEFAULT_CAP_CELLS } = {}) {
  const samples = occupiedSamples(refGrid);
  if (samples.length === 0) {
    return null;
  }
  const activeOccupied = new Uint8Array(activeGrid.width * activeGrid.height);
  let anyActive = false;
  for (let k = 0; k < activeOccupied.length; k++) {
    if (activeGrid.data[k] === OCCUPIED) {
      activeOccupied[k] = 1;
      anyActive = true;
    }
  }
  if (!anyActive) {
    return null;
  }
  const distance = distanceToSource(activeOccupied, activeGrid.width, activeGrid.height);
  const moved = samples.map(([x, y]) => applyTransform(initial, x, y));
  const center = moved.reduce((acc, p) => ({ x: acc.x + p.x / moved.length, y: acc.y + p.y / moved.length }), { x: 0, y: 0 });

  // Duzeltme: initial uygulanmis noktalar merkez etrafinda dondurulur ve oteleenir.
  const cost = (correction) => {
    const c = Math.cos(correction.theta);
    const s = Math.sin(correction.theta);
    let sum = 0;
    for (const point of moved) {
      const dx = point.x - center.x;
      const dy = point.y - center.y;
      const x = Math.floor(c * dx - s * dy + center.x + correction.tx);
      const y = Math.floor(s * dx + c * dy + center.y + correction.ty);
      const d = activeGrid.inBounds(x, y) ? distance[y * activeGrid.width + x] : capCells;
      sum += Math.min(d, capCells);
    }
    return sum / moved.length;
  };

  let best = { tx: 0, ty: 0, theta: 0 };
  const costBefore = cost(best);
  let bestCost = costBefore;
  let stepCells = START_STEP_CELLS;
  let stepRad = START_STEP_RAD;
  for (let iteration = 0; iteration < MAX_ITERATIONS && (stepCells > MIN_STEP_CELLS || stepRad > MIN_STEP_RAD); iteration++) {
    let improved = false;
    const candidates = [
      { ...best, tx: best.tx + stepCells }, { ...best, tx: best.tx - stepCells },
      { ...best, ty: best.ty + stepCells }, { ...best, ty: best.ty - stepCells },
      { ...best, theta: best.theta + stepRad }, { ...best, theta: best.theta - stepRad },
    ];
    for (const candidate of candidates) {
      const value = cost(candidate);
      if (value < bestCost - 1e-9) {
        best = candidate;
        bestCost = value;
        improved = true;
      }
    }
    if (!improved) {
      stepCells /= 2;
      stepRad /= 2;
    }
  }
  // Duzeltmeyi (merkez etrafinda donme + oteleme) tek rijit donusume cevirip initial ile birlestir.
  const c = Math.cos(best.theta);
  const s = Math.sin(best.theta);
  const correction = {
    tx: center.x + best.tx - (c * center.x - s * center.y),
    ty: center.y + best.ty - (s * center.x + c * center.y),
    theta: best.theta,
  };
  const transform = composeTransforms(correction, initial);
  let squared = 0;
  let inliers = 0;
  for (const point of moved) {
    const mapped = applyTransform(correction, point.x, point.y);
    const x = Math.floor(mapped.x);
    const y = Math.floor(mapped.y);
    const d = activeGrid.inBounds(x, y) ? distance[y * activeGrid.width + x] : capCells;
    if (d < capCells) {
      squared += d * d;
      inliers += 1;
    }
  }
  return {
    transform, costBefore, costAfter: bestCost,
    rmsCells: inliers > 0 ? Math.sqrt(squared / inliers) : capCells,
    inlierRatio: inliers / moved.length,
  };
}

/**
 * Etkin ve (donusturulmus) referans haritanin dolu hucre farki; etkin izgara boyutunda
 * Uint8Array (DIFF degerleri). Referansin kapsamadigi hucreler "referansta dolu degil" sayilir.
 */
export function diffGrids(activeGrid, refGrid, transform) {
  const everything = new Uint8Array(refGrid.width * refGrid.height).fill(1);
  const patch = extractPatch(refGrid, everything);
  const cells = transformedCells(patch, transform, activeGrid.width, activeGrid.height, { preserveWalls: true });
  const refOccupied = new Uint8Array(activeGrid.width * activeGrid.height);
  for (let k = 0; k < cells.indices.length; k++) {
    if (cells.values[k] === OCCUPIED) {
      refOccupied[cells.indices[k]] = 1;
    }
  }
  const diff = new Uint8Array(activeGrid.width * activeGrid.height);
  for (let k = 0; k < diff.length; k++) {
    const active = activeGrid.data[k] === OCCUPIED ? 1 : 0;
    diff[k] = active | (refOccupied[k] << 1);
  }
  return diff;
}
