// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F4: dis sizinti temizligi. Yalnizca baglantililiga dayanir (4-komsu bos hucre): ic
 * alana bagli olmayan her bos bilesen aday bolgedir ve kabul edilirse unknown olur.
 * Sizinti suruyorsa tohumdan harita kenarina (veya kullanicinin gosterdigi dis noktaya)
 * giden en kisa bos yol gosterilir; yol kapatilmamis acikligi isaret eder.
 */

import { makeCandidate } from './candidates.mjs';
import { componentCells, labelComponents } from './components.mjs';
import { L_FREE, L_OCC, L_UNK } from './labels.mjs';

/** F4 varsayilan parametreleri. */
export const LEAK_DEFAULTS = {
  max_open_edge_m: 0.3,
  clear_outer_occupied: false,
};

const NEIGHBORS_4 = [[1, 0], [-1, 0], [0, 1], [0, -1]];

/** Bos hucreler uzerinde 4-komsu BFS ile kaynaklardan hedeflere en kisa yolu bulur; yoksa null. */
export function shortestFreePath(labels, width, height, sources, isTarget) {
  const parent = new Int32Array(labels.length).fill(-2);
  const queue = [];
  for (const source of sources) {
    if (labels[source] === L_FREE && parent[source] === -2) {
      parent[source] = -1;
      queue.push(source);
    }
  }
  for (let head = 0; head < queue.length; head++) {
    const current = queue[head];
    if (isTarget(current)) {
      const path = [];
      for (let cell = current; cell !== -1; cell = parent[cell]) path.push(cell);
      return path.reverse();
    }
    const x = current % width;
    const y = (current - x) / width;
    for (const [dx, dy] of NEIGHBORS_4) {
      const nx = x + dx;
      const ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
      const next = ny * width + nx;
      if (labels[next] === L_FREE && parent[next] === -2) {
        parent[next] = current;
        queue.push(next);
      }
    }
  }
  return null;
}

/** Ic alan bilesenlerini secer: tohumlari iceren bilesenler, tohum yoksa en buyuk bos bilesen. */
export function pickInner(components, seeds) {
  const inner = new Set();
  for (const seed of seeds ?? []) {
    if (components.ids[seed]) inner.add(components.ids[seed]);
  }
  if (inner.size === 0 && components.count > 0) {
    let best = 1;
    for (let id = 2; id <= components.count; id++) {
      if (components.areas[id] > components.areas[best]) best = id;
    }
    inner.add(best);
  }
  return inner;
}

/** Ic bos hucrelerle 4-komsu unknown olan kenar hucrelerini kumeleyip uzunluklariyla verir. */
function findOpenEdges(labels, width, height, resolution, innerMask, maxEdgeM) {
  const edge = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) {
    if (!innerMask[i]) continue;
    const x = i % width;
    const y = (i - x) / width;
    for (const [dx, dy] of NEIGHBORS_4) {
      const nx = x + dx;
      const ny = y + dy;
      if (nx >= 0 && ny >= 0 && nx < width && ny < height && labels[ny * width + nx] === L_UNK) {
        edge[i] = 1;
        break;
      }
    }
  }
  const clusters = labelComponents(edge, width, height, 8);
  const edges = [];
  for (let id = 1; id <= clusters.count; id++) {
    const lengthM = clusters.areas[id] * resolution;
    if (lengthM > maxEdgeM) {
      edges.push({ indices: Array.from(componentCells(clusters, id)), length_m: lengthM });
    }
  }
  return edges;
}

/** Ic alana bitisik olmayan dolu bilesenleri (bina disi yapilar) aday yapar. */
function outerOccupied(labels, width, height, resolution, innerMask) {
  const occupied = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) occupied[i] = labels[i] === L_OCC ? 1 : 0;
  const components = labelComponents(occupied, width, height, 8);
  const candidates = [];
  for (let id = 1; id <= components.count; id++) {
    const cells = componentCells(components, id);
    const touchesInner = cells.some((cell) => {
      const x = cell % width;
      const y = (cell - x) / width;
      for (let dy = -1; dy <= 1; dy++) {
        for (let dx = -1; dx <= 1; dx++) {
          const nx = x + dx;
          const ny = y + dy;
          if (nx >= 0 && ny >= 0 && nx < width && ny < height && innerMask[ny * width + nx]) return true;
        }
      }
      return false;
    });
    if (!touchesInner) {
      candidates.push(makeCandidate({
        step: 'f4', category: 'outer_occ', indices: cells, newLabels: L_UNK, width, resolution,
        defaultSelected: false, features: { cells: cells.length },
      }));
    }
  }
  return candidates;
}

/**
 * F4 analizi. seeds: ic alan tohum hucreleri; outsideSeeds: kullanicinin "burasi dis"
 * dedigi bos hucreler (sizinti yolu hedefi). Donus: candidates, extras {leakPath,
 * openEdges, innerCells}.
 */
export function findLeaks({ labels, width, height, resolution, params, seeds, outsideSeeds, protect }) {
  const p = { ...LEAK_DEFAULTS, ...params };
  const free = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) free[i] = labels[i] === L_FREE ? 1 : 0;
  const components = labelComponents(free, width, height, 4);
  const inner = pickInner(components, seeds);
  const innerMask = new Uint8Array(labels.length);
  let innerCells = 0;
  const candidates = [];
  for (let id = 1; id <= components.count; id++) {
    const cells = componentCells(components, id);
    if (inner.has(id)) {
      for (const cell of cells) innerMask[cell] = 1;
      innerCells += cells.length;
    } else if (!(protect && cells.some((cell) => protect[cell]))) {
      candidates.push(makeCandidate({
        step: 'f4', category: 'leak', indices: cells, newLabels: L_UNK, width, resolution,
        defaultSelected: false, features: { cells: cells.length },
      }));
    }
  }
  if (p.clear_outer_occupied) {
    candidates.push(...outerOccupied(labels, width, height, resolution, innerMask));
  }
  const outside = new Set(outsideSeeds ?? []);
  const onBorder = (cell) => {
    const x = cell % width;
    const y = (cell - x) / width;
    return x === 0 || y === 0 || x === width - 1 || y === height - 1;
  };
  const sources = seeds && seeds.length ? seeds : representativeSource(components, inner);
  const leakPath = shortestFreePath(labels, width, height, sources,
    (cell) => outside.has(cell) || onBorder(cell));
  return {
    candidates,
    extras: {
      leakPath,
      openEdges: findOpenEdges(labels, width, height, resolution, innerMask, p.max_open_edge_m),
      innerCells,
    },
  };
}

/** Tohum verilmediyse BFS icin ic bilesenin ilk hucresini kaynak alir. */
function representativeSource(components, inner) {
  const [id] = inner;
  return id ? [components.order[components.starts[id]]] : [];
}
