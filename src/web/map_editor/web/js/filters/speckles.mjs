// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F2: onayli kucuk iz silme (masa ayagi korumali). Boyut tek basina gurultuyu ayaktan
 * ayirmaz; bu yuzden bilesenin yakin cevresi ve sekli de siniflandirmaya girer. Buyuk
 * (duvar) bilesenlere hic dokunulmaz; kesin karar kullanicidadir.
 */

import { makeCandidate } from './candidates.mjs';
import { labelComponents, componentCells, principalAxes } from './components.mjs';
import { distanceToSource } from './distance.mjs';
import { L_FREE, L_OCC, L_UNK } from './labels.mjs';

/** F2 varsayilan parametreleri (saha kalibrasyonu gerekir). */
export const SPECKLE_DEFAULTS = {
  max_speckle_area_m2: 0.01,
  min_wall_distance_m: 0.10,
  cluster_radius_m: 1.0,
};

/** Kume dogrusal sayilmak icin gereken en az nokta ve uzama orani. */
const LINE_MIN_POINTS = 4;
const LINE_MIN_ELONGATION = 5;
/** Tek bilesen serit sayilmak icin gereken en az hucre ve uzama orani. */
const STRIP_MIN_CELLS = 3;
const STRIP_MIN_ELONGATION = 3;

/** Bilesenin merkezini [x, y] hucre koordinatinda verir. */
function centroidOf(cells, width) {
  let sx = 0;
  let sy = 0;
  for (const cell of cells) {
    const x = cell % width;
    sx += x;
    sy += (cell - x) / width;
  }
  return [sx / cells.length, sy / cells.length];
}

/** Merkezleri yaricap kutulu kovalara koyup her biri icin yaricap icindeki komsulari verir. */
function neighborsWithin(centroids, radiusCells) {
  const buckets = new Map();
  const key = (bx, by) => `${bx},${by}`;
  centroids.forEach(([x, y], index) => {
    const k = key(Math.floor(x / radiusCells), Math.floor(y / radiusCells));
    if (!buckets.has(k)) buckets.set(k, []);
    buckets.get(k).push(index);
  });
  return centroids.map(([x, y], self) => {
    const bx = Math.floor(x / radiusCells);
    const by = Math.floor(y / radiusCells);
    const found = [];
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        for (const other of buckets.get(key(bx + dx, by + dy)) ?? []) {
          if (other !== self && Math.hypot(centroids[other][0] - x, centroids[other][1] - y) <= radiusCells) {
            found.push(other);
          }
        }
      }
    }
    return found;
  });
}

/** Silinen hucrenin yeni etiketi: 8 komsunun tamami (kendi bileseni haric) bossa bos, yoksa bilinmeyen. */
function replacementLabels(cells, labels, width, height) {
  const own = new Set(cells);
  return Array.from(cells, (cell) => {
    const x = cell % width;
    const y = (cell - x) / width;
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        const nx = x + dx;
        const ny = y + dy;
        if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
          return L_UNK;
        }
        const neighbor = ny * width + nx;
        if (!own.has(neighbor) && labels[neighbor] !== L_FREE) {
          return L_UNK;
        }
      }
    }
    return L_FREE;
  });
}

/** Yakinlik grafindaki bagli grup etiketlerini (her bilesen icin grup no) verir. */
function proximityGroups(near) {
  const group = new Int32Array(near.length).fill(-1);
  let count = 0;
  for (let start = 0; start < near.length; start++) {
    if (group[start] >= 0) continue;
    group[start] = count;
    const stack = [start];
    while (stack.length) {
      for (const other of near[stack.pop()]) {
        if (group[other] < 0) {
          group[other] = count;
          stack.push(other);
        }
      }
    }
    count += 1;
  }
  return group;
}

/**
 * Kategori kararini verir: person, furniture veya single. Insan izi, birbirine yakin
 * noktalarin olusturdugu grubun dogrusal dizilmesidir (masa ayaklari kare/dikdortgen dizilir).
 */
function classify({ neighborCount, groupCentroids, elongation, cellCount, width }) {
  if (groupCentroids.length >= LINE_MIN_POINTS) {
    const points = Int32Array.from(groupCentroids.map(([x, y]) => Math.round(y) * width + Math.round(x)));
    if (principalAxes(points, width).elongation >= LINE_MIN_ELONGATION) {
      return 'person';
    }
  }
  if (neighborCount > 0) {
    return 'furniture';
  }
  return cellCount >= STRIP_MIN_CELLS && elongation >= STRIP_MIN_ELONGATION ? 'person' : 'single';
}

/**
 * Kucuk dolu bilesenleri aday olarak bulur. Adaylar kategori ile gelir; mobilya adaylari
 * varsayilan olarak secili degildir (korunur). protect (Uint8Array veya null) icindeki
 * hucreye dokunan aday uretilmez.
 */
export function findSpeckles({ labels, width, height, resolution, params, protect }) {
  const p = { ...SPECKLE_DEFAULTS, ...params };
  const occupied = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) occupied[i] = labels[i] === L_OCC ? 1 : 0;
  const components = labelComponents(occupied, width, height, 8);
  const maxCells = Math.floor(p.max_speckle_area_m2 / (resolution * resolution) + 1e-9);
  const bigMask = new Uint8Array(labels.length);
  const small = [];
  for (let id = 1; id <= components.count; id++) {
    if (components.areas[id] > maxCells) {
      for (const cell of componentCells(components, id)) bigMask[cell] = 1;
    } else {
      small.push(id);
    }
  }
  const wallDistance = distanceToSource(bigMask, width, height);
  const minDistanceCells = p.min_wall_distance_m / resolution;
  const eligible = small.filter((id) => componentCells(components, id)
    .every((cell) => wallDistance[cell] > minDistanceCells));
  const cellLists = small.map((id) => componentCells(components, id));
  const centroids = cellLists.map((cells) => centroidOf(cells, width));
  const near = neighborsWithin(centroids, p.cluster_radius_m / resolution);
  const eligibleSet = new Set(eligible);
  const groups = proximityGroups(near);
  const groupMembers = new Map();
  groups.forEach((group, index) => {
    if (!groupMembers.has(group)) groupMembers.set(group, []);
    groupMembers.get(group).push(centroids[index]);
  });
  const candidates = [];
  small.forEach((id, index) => {
    const cells = cellLists[index];
    if (!eligibleSet.has(id) || (protect && cells.some((cell) => protect[cell]))) {
      return;
    }
    const elongation = principalAxes(cells, width).elongation;
    const category = classify({
      neighborCount: near[index].length, groupCentroids: groupMembers.get(groups[index]),
      elongation, cellCount: cells.length, width,
    });
    candidates.push(makeCandidate({
      step: 'f2', category, indices: cells, width, resolution,
      newLabels: replacementLabels(cells, labels, width, height),
      defaultSelected: category !== 'furniture',
      features: { neighbors: near[index].length, elongation: Number(elongation.toFixed(2)), cells: cells.length },
    }));
  });
  return candidates;
}
