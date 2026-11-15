// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F6: erisilebilirlik ve sikisma analizi. Haritayi degistirmez; yalniz hesaplar.
 * Engel kumesi: dolu hucreler, unknown_is_obstacle ise bilinmeyenler de.
 * Robot merkezi uygun hucre kumesi C: engele uzaklik >= inscribed + clearance_margin.
 */

import { componentCells, labelComponents } from './components.mjs';
import { buildCostmap, costFromDistance } from './costmap.mjs';
import { distanceToSource } from './distance.mjs';
import { L_FREE, L_OCC, L_UNK } from './labels.mjs';
import { findEndpointsAndJunctions, skeletonize, skeletonNeighbors } from './skeleton.mjs';

/** Overlay kodlari; buyuk kod ustte cizilir. */
export const OV = {
  NONE: 0, NOTURN: 1, HIGHCOST: 2, NARROW: 3, UNREACHABLE: 4, ACCESS_LOSS: 5, DEADEND: 6,
};

/** F6 varsayilan parametreleri (sahada kalibre edilecek). */
export const REACH_DEFAULTS = {
  clearance_margin_m: 0.05,
  narrow_margin_m: 0.10,
  min_region_area_m2: 0.1,
  high_cost_threshold: 128,
};

/** Engel maskesini (dolu + gerekirse bilinmeyen) uretir. */
export function obstacleMask(labels, unknownIsObstacle) {
  const mask = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) {
    mask[i] = labels[i] === L_OCC || (unknownIsObstacle && labels[i] === L_UNK) ? 1 : 0;
  }
  return mask;
}

/** Engele uzakliklari [m] verir. */
export function distanceMeters(labels, width, height, resolution, unknownIsObstacle) {
  const cells = distanceToSource(obstacleMask(labels, unknownIsObstacle), width, height);
  for (let i = 0; i < cells.length; i++) {
    cells[i] *= resolution;
  }
  return cells;
}

/** Hucre listesindeki bos hucre sayisi (disaridaki bilinmeyen alan bolge sayilmasin diye). */
function countFree(cells, labels) {
  let free = 0;
  for (const cell of cells) {
    if (labels[cell] === L_FREE) {
      free += 1;
    }
  }
  return free;
}

/** Ana bolgeyi secer: tohum varsa onu iceren, yoksa en cok bos hucre iceren bilesen. */
function pickMainComponent(components, labels, seeds) {
  for (const seed of seeds ?? []) {
    if (components.ids[seed]) {
      return components.ids[seed];
    }
  }
  // Bilinmeyen engel sayilmiyorsa bina disindaki bilinmeyen alan en buyuk bilesen olabilir;
  // bu yuzden boyut bos hucre sayisiyla olculur.
  let best = 0;
  let bestFree = -1;
  for (let id = 1; id <= components.count; id++) {
    let free = 0;
    for (const cell of componentCells(components, id)) {
      if (labels[cell] === L_FREE) {
        free += 1;
      }
    }
    if (free > bestFree) {
      best = id;
      bestFree = free;
    }
  }
  return best;
}

/**
 * Iskelet uc noktasindan, robotun donebilecegi bir yere (engel uzakligi >= circumscribed)
 * veya bir kavsaga kadar en kisa yolu (BFS) bulur. Yol yalniz donemeyecek hucrelerden
 * gecer; boylece yolun tamami "donemez" olur. Donus: yol, uzunluk [m]. Cikis yoksa null.
 */
function walkToExit(skeleton, width, height, start, junctions, distance, resolution, turnRadius) {
  const parent = new Map([[start, -1]]);
  const queue = [start];
  let found = -1;
  for (let head = 0; head < queue.length && found < 0; head++) {
    for (const next of skeletonNeighbors(skeleton, width, height, queue[head])) {
      if (parent.has(next)) {
        continue;
      }
      parent.set(next, queue[head]);
      if (junctions.has(next) || distance[next] >= turnRadius) {
        found = next;
        break;
      }
      queue.push(next);
    }
  }
  if (found < 0) {
    return null;
  }
  const path = [];
  let length = 0;
  for (let cell = found; cell !== -1; cell = parent.get(cell)) {
    path.push(cell);
    const previous = parent.get(cell);
    if (previous !== -1) {
      const diagonal = cell % width !== previous % width && Math.floor(cell / width) !== Math.floor(previous / width);
      length += (diagonal ? Math.SQRT2 : 1) * resolution;
    }
  }
  return { path, length };
}

/**
 * Ana bolge iskeletindeki cikmaz sokaklari bulur ve overlay'e yazar. Uc noktadan baslayan
 * ve robot boyundan uzun, tamami donemeyecek darlikta olan kol cikmaz sokaktir.
 */
function findDeadEnds(skeleton, width, height, distance, profile, resolution, overlay) {
  const { endpoints, junctions } = findEndpointsAndJunctions(skeleton, width, height);
  let count = 0;
  for (const endpoint of endpoints) {
    if (distance[endpoint] >= profile.circumscribed_radius_m) {
      continue;
    }
    const walk = walkToExit(skeleton, width, height, endpoint, junctions, distance, resolution,
      profile.circumscribed_radius_m);
    if (walk && walk.length > profile.robot_length_m) {
      count += 1;
      for (const cell of walk.path) {
        overlay[cell] = OV.DEADEND;
      }
    }
  }
  return count;
}

/** Hucre kumesinin (maske) 8-komsu bilesenlerinden alani en az minCells olanlarin sayisi. */
function countClusters(mask, width, height, minCells) {
  const components = labelComponents(mask, width, height, 8);
  let count = 0;
  for (let id = 1; id <= components.count; id++) {
    if (components.areas[id] >= minCells) {
      count += 1;
    }
  }
  return count;
}

/**
 * F6 analizini calistirir. profile deriveProfile ciktisidir (can_reach true olmali).
 * Donus: dist [m], main (ana bolge maskesi), overlay (OV kodlari), cost (profil
 * uygunsa, yoksa null) ve stats.
 */
export function analyzeReachability({ labels, width, height, resolution, profile, params, seeds }) {
  const p = { ...REACH_DEFAULTS, ...params };
  const distance = distanceMeters(labels, width, height, resolution, profile.unknown_is_obstacle);
  const threshold = profile.inscribed_radius_m + p.clearance_margin_m;
  const reachable = new Uint8Array(labels.length);
  for (let i = 0; i < reachable.length; i++) {
    reachable[i] = distance[i] >= threshold && !(labels[i] === L_OCC
      || (profile.unknown_is_obstacle && labels[i] === L_UNK)) ? 1 : 0;
  }
  const components = labelComponents(reachable, width, height, 8);
  const mainId = components.count ? pickMainComponent(components, labels, seeds) : 0;
  const main = new Uint8Array(labels.length);
  const overlay = new Uint8Array(labels.length);
  const minCells = p.min_region_area_m2 / (resolution * resolution);
  let unreachableCount = 0;
  let unreachableCells = 0;
  for (let id = 1; id <= components.count; id++) {
    const cells = componentCells(components, id);
    if (id === mainId) {
      for (const cell of cells) main[cell] = 1;
    } else if (countFree(cells, labels) >= minCells) {
      unreachableCount += 1;
      unreachableCells += countFree(cells, labels);
      for (const cell of cells) {
        if (labels[cell] === L_FREE) overlay[cell] = OV.UNREACHABLE;
      }
    }
  }
  const stats = {
    main_area_m2: components.areas[mainId] * resolution * resolution || 0,
    unreachable_count: unreachableCount,
    unreachable_area_m2: unreachableCells * resolution * resolution,
    dead_end_count: 0, narrow_count: 0, noturn_area_m2: 0, high_cost_count: 0,
  };
  analyzeMainRegion({ main, labels, width, height, resolution, profile, p, distance, overlay, stats });
  const cost = profile.can_costmap ? buildCostmap(distance, labels, profile) : null;
  return { dist: distance, main, overlay, cost, stats };
}

/** Ana bolge icin dar gecit, donemez bolge, yuksek maliyet ve cikmaz sokak hesaplarini yapar. */
function analyzeMainRegion({ main, labels, width, height, resolution, profile, p, distance, overlay, stats }) {
  const skeleton = skeletonize(main, width, height);
  const narrowLimit = profile.inscribed_radius_m + p.clearance_margin_m + p.narrow_margin_m;
  const narrow = new Uint8Array(main.length);
  const highCost = new Uint8Array(main.length);
  let noTurnCells = 0;
  for (let i = 0; i < main.length; i++) {
    if (!main[i]) {
      continue;
    }
    if (distance[i] < profile.circumscribed_radius_m) {
      noTurnCells += 1;
      overlay[i] = OV.NOTURN;
    }
    if (!skeleton[i]) {
      continue;
    }
    if (distance[i] < narrowLimit) {
      narrow[i] = 1;
    }
    if (profile.can_costmap && costFromDistance(distance[i], profile) >= p.high_cost_threshold) {
      highCost[i] = 1;
    }
  }
  paint(overlay, highCost, OV.HIGHCOST);
  paint(overlay, narrow, OV.NARROW);
  stats.noturn_area_m2 = noTurnCells * resolution * resolution;
  stats.narrow_count = countClusters(narrow, width, height, 2);
  stats.high_cost_count = countClusters(highCost, width, height, 2);
  stats.dead_end_count = findDeadEnds(skeleton, width, height, distance, profile, resolution, overlay);
}

/** Maskedeki hucrelere overlay kodu yazar (yalniz daha dusuk kodun ustune). */
function paint(overlay, mask, code) {
  for (let i = 0; i < mask.length; i++) {
    if (mask[i] && overlay[i] < code) {
      overlay[i] = code;
    }
  }
}
