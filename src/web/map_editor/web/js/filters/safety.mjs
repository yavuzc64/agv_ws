// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F7.2: orijinal ve duzenlenmis harita karsilastirmasi, AMCL guvenlik kontrolleri ve
 * rapor ozeti. Rapor red bayragi tasir: kirmizi uyari varsa kayit kullanici onayi ister.
 */

import { boundsDiagonal, labelComponents } from './components.mjs';
import { distanceToSource } from './distance.mjs';
import { L_FREE, L_OCC, L_UNK } from './labels.mjs';
import { OV } from './reachability.mjs';

/** Fark kodlari (diff overlay). */
export const DIFF = { NONE: 0, ADDED_OCC: 1, REMOVED_OCC: 2, FREE_TO_UNK: 3, UNK_TO_FREE: 4 };

/** Duvar sayilan bilesen icin varsayilan en kisa uzunluk [m] (F3 min_wall_length_m ile ayni). */
export const WALL_MIN_LENGTH_M = 0.30;

/** Duvar yakini degisim yaricapi [hucre] (spesifikasyon: 2 hucre). */
const NEAR_WALL_CELLS = 2;

/** Iki etiket dizisinin farkini kodlar ve sayar. */
export function compareLabels(base, current) {
  const diff = new Uint8Array(base.length);
  const counts = { added_occ: 0, removed_occ: 0, free_to_unknown: 0, unknown_to_free: 0 };
  for (let i = 0; i < base.length; i++) {
    const before = base[i];
    const after = current[i];
    if (before === after) {
      continue;
    }
    if (after === L_OCC) {
      diff[i] = DIFF.ADDED_OCC;
      counts.added_occ += 1;
    } else if (before === L_OCC) {
      diff[i] = DIFF.REMOVED_OCC;
      counts.removed_occ += 1;
    } else if (before === L_FREE && after === L_UNK) {
      diff[i] = DIFF.FREE_TO_UNK;
      counts.free_to_unknown += 1;
    } else {
      diff[i] = DIFF.UNK_TO_FREE;
      counts.unknown_to_free += 1;
    }
  }
  return { diff, counts };
}

/** Orijinaldeki buyuk duvar maskesini (8-komsu bilesenler, koseogen >= minLength) uretir. */
export function bigWallMask(base, width, height, resolution, minLengthM = WALL_MIN_LENGTH_M) {
  const occupied = new Uint8Array(base.length);
  for (let i = 0; i < base.length; i++) {
    occupied[i] = base[i] === L_OCC ? 1 : 0;
  }
  const components = labelComponents(occupied, width, height, 8);
  const big = new Uint8Array(base.length);
  const minCells = minLengthM / resolution;
  for (let id = 1; id <= components.count; id++) {
    if (boundsDiagonal(components.bounds[id]) < minCells) {
      continue;
    }
    for (let k = components.starts[id]; k < components.starts[id] + components.areas[id]; k++) {
      big[components.order[k]] = 1;
    }
  }
  return big;
}

/** Duvar kaybi ve duvar yakini degisim sayilari. */
export function wallMetrics(base, current, diff, width, height, resolution) {
  const wall = bigWallMask(base, width, height, resolution);
  const nearDistance = distanceToSource(wall, width, height);
  let wallLoss = 0;
  let nearChanges = 0;
  for (let i = 0; i < base.length; i++) {
    if (wall[i] && current[i] !== L_OCC) {
      wallLoss += 1;
    }
    if (diff[i] && nearDistance[i] <= NEAR_WALL_CELLS) {
      nearChanges += 1;
    }
  }
  return { wall_loss_cells: wallLoss, near_wall_changes: nearChanges };
}

/**
 * Ana bolgenin kayboldigi hucreleri (once vardi, simdi yok) overlay'e yazar; sayisini verir.
 * Yalnizca orijinalde bos olan hucreler sayilir: bilinmeyen alana gidebilmek hedef degildir.
 */
export function markAccessLoss(baseLabels, baseMain, currentMain, overlay) {
  let lost = 0;
  for (let i = 0; i < baseMain.length; i++) {
    if (baseMain[i] && !currentMain[i] && baseLabels[i] === L_FREE) {
      overlay[i] = OV.ACCESS_LOSS;
      lost += 1;
    }
  }
  return lost;
}

/** Tek rapor satiri. */
function item(id, level, text, value) {
  return { id, level, text, value };
}

/** Sayilari kirmizi / sari / bilgi uyarilarina cevirir; red bayragini hesaplar. */
export function buildReport({ stats, baseStats, counts, wall, accessLossM2, resolution, minRegionM2 }) {
  const items = [];
  if (stats.unreachable_count > 0) {
    items.push(item('unreachable', 'red',
      `Ulaşılamayan ${stats.unreachable_count} bölge (${stats.unreachable_area_m2.toFixed(2)} m²): robot oraya hiç gidemez`,
      stats.unreachable_count));
  }
  if (accessLossM2 >= minRegionM2) {
    items.push(item('access_loss', 'red',
      `Erişim kaybı ${accessLossM2.toFixed(2)} m²: önceden gidilebilen alan artık ana bölgede değil`, accessLossM2));
  }
  if (stats.dead_end_count > 0) {
    items.push(item('dead_end', 'red',
      `${stats.dead_end_count} çıkmaz sokak: robot girer, dönemez, geri çıkması gerekir`, stats.dead_end_count));
  }
  if (stats.narrow_count > 0) {
    items.push(item('narrow', 'yellow', `${stats.narrow_count} dar geçit`, stats.narrow_count));
  }
  if (stats.high_cost_count > 0) {
    items.push(item('high_cost', 'yellow',
      `${stats.high_cost_count} yüksek maliyetli koridor (planner kaçınabilir)`, stats.high_cost_count));
  }
  if (wall.wall_loss_cells > 0) {
    items.push(item('wall_loss', 'yellow',
      `Büyük duvarlardan ${wall.wall_loss_cells} hücre silinmiş (yalnız manuel silgiyle olabilir)`, wall.wall_loss_cells));
  }
  if (wall.near_wall_changes > 0) {
    items.push(item('near_wall', 'yellow',
      `Duvarların ${NEAR_WALL_CELLS} hücre yakınında ${wall.near_wall_changes} hücre değişti`, wall.near_wall_changes));
  }
  items.push(item('noturn', 'info',
    `Dönemez bölge ${stats.noturn_area_m2.toFixed(2)} m² (kare tabanda pivot dönüş çarpar)`, stats.noturn_area_m2));
  items.push(item('added', 'info',
    `Eklenen dolu ${counts.added_occ} hücre (yaklaşık ${(counts.added_occ * resolution).toFixed(2)} m), silinen dolu ${counts.removed_occ} hücre`,
    counts.added_occ));
  const red = items.some((entry) => entry.level === 'red');
  const yellow = items.some((entry) => entry.level === 'yellow');
  return {
    level: red ? 'red' : (yellow ? 'yellow' : 'ok'),
    red,
    items,
    summary: {
      main_area_m2: stats.main_area_m2,
      base_main_area_m2: baseStats ? baseStats.main_area_m2 : null,
      unreachable_count: stats.unreachable_count,
      access_loss_m2: accessLossM2,
      dead_end_count: stats.dead_end_count,
      narrow_count: stats.narrow_count,
      ...counts,
      ...wall,
    },
  };
}
