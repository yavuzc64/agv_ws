// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F3: duvar boslugu kapatma. Global closing yerine iskelet uc noktalari eslestirilir ve
 * yalniz robotun zaten gecemeyecegi darlikta bosluklar kapatilir; gercek kapilar korunur.
 * Elle sanal duvar plani da burada hesaplanir (uygulama editorun isidir).
 */

import { makeCandidate } from './candidates.mjs';
import { boundsDiagonal, labelComponents, principalAxes } from './components.mjs';
import { distanceToSource } from './distance.mjs';
import { L_OCC } from './labels.mjs';
import { findEndpointsAndJunctions, skeletonize, skeletonNeighbors } from './skeleton.mjs';
import { lineCells } from '../raster.mjs';

/** F3 varsayilan parametreleri. */
export const GAP_DEFAULTS = {
  max_gap_m: 0.25,
  min_wall_length_m: 0.30,
  tail_length_m: 0.20,
  max_angle_deg: 15,
};

/** Duvar kalinligi icin ust sinir [hucre]. */
const MAX_THICKNESS_CELLS = 2;
/** Yerel kalinlik olcumunde dik yonde bakilan en uzak adim [hucre]. */
const MAX_THICKNESS_PROBE_CELLS = 4;

/** Iskelet ucundan en cok tailCells adim geriye giden iskelet hucrelerini verir. */
function traceTail(skeleton, width, height, start, tailCells) {
  const depth = new Map([[start, 0]]);
  const queue = [start];
  for (let head = 0; head < queue.length; head++) {
    const current = queue[head];
    if (depth.get(current) >= tailCells) continue;
    for (const next of skeletonNeighbors(skeleton, width, height, current)) {
      if (!depth.has(next)) {
        depth.set(next, depth.get(current) + 1);
        queue.push(next);
      }
    }
  }
  return queue;
}

/** Uc nokta icin disari bakan birim yonu (iskelet kuyrugunun PCA ekseni) verir; yoksa null. */
function outwardDirection(tail, endpoint, width) {
  if (tail.length < 3) return null;
  const axes = principalAxes(Int32Array.from(tail), width);
  let dx = Math.cos(axes.angle);
  let dy = Math.sin(axes.angle);
  const ex = endpoint % width;
  const ey = (endpoint - ex) / width;
  if ((ex - axes.center[0]) * dx + (ey - axes.center[1]) * dy < 0) {
    dx = -dx;
    dy = -dy;
  }
  return [dx, dy];
}

/** Iki birim vektor arasindaki aci [derece]. */
function angleBetween(a, b) {
  const dot = Math.max(-1, Math.min(1, a[0] * b[0] + a[1] * b[1]));
  return Math.acos(dot) * 180 / Math.PI;
}

/**
 * Cizgi uzerindeki acik (dolu olmayan) hucre araligini verir; araliga dolu hucre girerse
 * veya hic acik hucre yoksa null. Uclardaki dolu hucreler duvarin kendisidir.
 */
function openRun(line, labels, width) {
  const open = line.map(([x, y]) => labels[y * width + x] !== L_OCC);
  const first = open.indexOf(true);
  const last = open.lastIndexOf(true);
  if (first < 0) return null;
  for (let k = first; k <= last; k++) {
    if (!open[k]) return null;
  }
  return line.slice(first, last + 1);
}

/** Cizgiyi gerekirse dik komsu hucreyle kalinlastirir; yalniz dolu olmayan hucreleri verir. */
function thicken(run, thickness, labels, width, height) {
  const cells = new Map();
  const add = (x, y) => {
    if (x >= 0 && y >= 0 && x < width && y < height && labels[y * width + x] !== L_OCC) {
      cells.set(y * width + x, true);
    }
  };
  const [x0, y0] = run[0];
  const [x1, y1] = run[run.length - 1];
  const horizontal = Math.abs(x1 - x0) >= Math.abs(y1 - y0);
  for (const [x, y] of run) {
    add(x, y);
    if (thickness >= 2) {
      add(horizontal ? x : x + 1, horizontal ? y + 1 : y);
    }
  }
  return [...cells.keys()];
}

/**
 * Iskelet ucundan disari bakan dogrultuda dolu hucreler bitene kadar ilerleyip gercek
 * duvar ucunu verir. Iskelet duvarin ortasindan gectigi icin ucu duvar kalinligi kadar
 * iceride kalir; bosluk mesafesi bu yuzden gercek duvar uclarindan olculur.
 */
function wallEndOf(info, labels, width, height) {
  const reach = Math.ceil(2 * info.radius) + 2;
  let end = [info.x, info.y];
  for (let step = 1; step <= reach; step++) {
    const x = Math.round(info.x + info.direction[0] * step);
    const y = Math.round(info.y + info.direction[1] * step);
    if (x < 0 || y < 0 || x >= width || y >= height || labels[y * width + x] !== L_OCC) break;
    end = [x, y];
  }
  return end;
}

/** Duvar ucunda dogrultuya dik yonde ardisik dolu hucreleri sayip yerel duvar kalinligini [hucre] verir. */
function thicknessAt(end, direction, labels, width, height) {
  const normal = [-direction[1], direction[0]];
  let count = 1;
  for (const sign of [1, -1]) {
    for (let step = 1; step <= MAX_THICKNESS_PROBE_CELLS; step++) {
      const x = Math.round(end[0] + sign * normal[0] * step);
      const y = Math.round(end[1] + sign * normal[1] * step);
      if (x < 0 || y < 0 || x >= width || y >= height || labels[y * width + x] !== L_OCC) break;
      count += 1;
    }
  }
  return count;
}

/** Uc nokta bilgilerini (yon, duvar yaricapi, gercek duvar ucu, kalinlik) hesaplar. */
function describeEndpoints(skeleton, endpoints, wallRadius, labels, p, resolution, width, height) {
  const tailCells = Math.max(3, Math.round(p.tail_length_m / resolution));
  return endpoints.map((cell) => {
    const direction = outwardDirection(traceTail(skeleton, width, height, cell, tailCells), cell, width);
    if (!direction) return null;
    const info = { cell, x: cell % width, y: Math.floor(cell / width), direction, radius: wallRadius[cell] };
    const [ex, ey] = wallEndOf(info, labels, width, height);
    return { ...info, ex, ey, thickness: thicknessAt([ex, ey], direction, labels, width, height) };
  }).filter(Boolean);
}

/** Bir uc cifti hizali ve ters yonde bakiyorsa aci farklarini verir, yoksa null. */
function alignedPair(a, b, maxAngle) {
  const length = Math.hypot(b.ex - a.ex, b.ey - a.ey);
  if (length === 0) return null;
  const toB = [(b.ex - a.ex) / length, (b.ey - a.ey) / length];
  const angleA = angleBetween(a.direction, toB);
  const angleB = angleBetween(b.direction, [-toB[0], -toB[1]]);
  return angleA <= maxAngle && angleB <= maxAngle ? Math.max(angleA, angleB) : null;
}

/**
 * Duvar boslugu adaylarini bulur. Mesafe iskelet uclarindan degil gercek duvar uclarindan
 * olculur. Profil (robot_min_width_m) zorunludur: bosluk
 * robot genisliginden dar olmali ki robotun erisimi degismesin.
 */
export function findGaps({ labels, width, height, resolution, params, profile, protect }) {
  if (!profile || profile.robot_min_width_m === null || profile.robot_min_width_m === undefined) {
    throw new Error('F3 otomatik mod icin robot profili (footprint) gerekli');
  }
  const p = { ...GAP_DEFAULTS, ...params };
  const occupied = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) occupied[i] = labels[i] === L_OCC ? 1 : 0;
  const components = labelComponents(occupied, width, height, 8);
  const wall = new Uint8Array(labels.length);
  const minCells = p.min_wall_length_m / resolution;
  for (let id = 1; id <= components.count; id++) {
    if (boundsDiagonal(components.bounds[id]) < minCells) continue;
    for (let k = components.starts[id]; k < components.starts[id] + components.areas[id]; k++) {
      wall[components.order[k]] = 1;
    }
  }
  const skeleton = skeletonize(wall, width, height);
  const { endpoints } = findEndpointsAndJunctions(skeleton, width, height);
  const notWall = wall.map((value) => 1 - value);
  const wallRadius = distanceToSource(notWall, width, height);
  const infos = describeEndpoints(skeleton, endpoints, wallRadius, labels, p, resolution, width, height);
  const hardLimitM = profile.robot_min_width_m - 2 * resolution;
  const pairs = [];
  for (let i = 0; i < infos.length; i++) {
    for (let j = i + 1; j < infos.length; j++) {
      const distanceM = Math.hypot(infos[i].ex - infos[j].ex, infos[i].ey - infos[j].ey) * resolution;
      if (distanceM > p.max_gap_m || distanceM >= hardLimitM) continue;
      const angle = alignedPair(infos[i], infos[j], p.max_angle_deg);
      if (angle !== null) pairs.push({ a: infos[i], b: infos[j], distanceM, angle });
    }
  }
  pairs.sort((first, second) => first.distanceM - second.distanceM);
  const used = new Set();
  const candidates = [];
  for (const { a, b, distanceM, angle } of pairs) {
    if (used.has(a.cell) || used.has(b.cell)) continue;
    const run = openRun(lineCells(a.ex, a.ey, b.ex, b.ey), labels, width);
    if (!run) continue;
    const thickness = Math.min(MAX_THICKNESS_CELLS, Math.max(1, Math.round((a.thickness + b.thickness) / 2)));
    const cells = thicken(run, thickness, labels, width, height);
    if (cells.length === 0 || (protect && cells.some((cell) => protect[cell]))) continue;
    used.add(a.cell);
    used.add(b.cell);
    candidates.push(makeCandidate({
      step: 'f3', category: 'gap', indices: cells, newLabels: L_OCC, width, resolution,
      features: { gap_m: Number((run.length * resolution).toFixed(3)), thickness, angle_deg: Number(angle.toFixed(1)), endpoint_m: Number(distanceM.toFixed(3)) },
    }));
  }
  return candidates;
}

/** Noktaya en yakin dolu hucreyi yaricap icinde arar; bulamazsa null. */
function nearestOccupied(labels, width, height, [px, py], radius) {
  let best = null;
  let bestDistance = Infinity;
  for (let y = Math.max(0, py - radius); y <= Math.min(height - 1, py + radius); y++) {
    for (let x = Math.max(0, px - radius); x <= Math.min(width - 1, px + radius); x++) {
      const distance = Math.hypot(x - px, y - py);
      if (labels[y * width + x] === L_OCC && distance <= radius && distance < bestDistance) {
        best = [x, y];
        bestDistance = distance;
      }
    }
  }
  return best;
}

/**
 * Elle sanal duvar plani: iki tiklamayi en yakin dolu hucreye yapistirir (snap) ve
 * cizilecek hucreleri verir. warnDoor, kapatilan acikligin robotun gecebilecegi genislikte
 * olup olmadigini soyler ("bu bir kapi olabilir").
 */
export function planVirtualWall({ labels, width, height, resolution, profile, from, to, snapRadiusM = 0.3, thickness = 2 }) {
  const radius = Math.max(1, Math.round(snapRadiusM / resolution));
  const start = nearestOccupied(labels, width, height, from, radius) ?? from;
  const end = nearestOccupied(labels, width, height, to, radius) ?? to;
  const line = lineCells(start[0], start[1], end[0], end[1]);
  const run = openRun(line, labels, width) ?? line.filter(([x, y]) => labels[y * width + x] !== L_OCC);
  const cells = run.length ? thicken(run, thickness, labels, width, height) : [];
  const openLengthM = run.length * resolution;
  const minWidth = profile && profile.robot_min_width_m ? profile.robot_min_width_m : null;
  return {
    cells, start, end, openLengthM,
    snapped: [start !== from, end !== to],
    warnDoor: minWidth !== null && openLengthM >= minWidth,
  };
}
