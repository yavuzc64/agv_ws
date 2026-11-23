// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F5: ic unknown cep doldurma. Oda ortasinda taranmamis kucuk leke, unknown engel sayilirsa
 * planner'i gereksiz dolandirir; bu hucreler bos yapilabilir. Buyuk veya duvar icindeki
 * (siniri cogunlukla dolu) unknown alanlar aday olmaz.
 */

import { makeCandidate } from './candidates.mjs';
import { labelComponents, componentCells } from './components.mjs';
import { L_FREE, L_UNK } from './labels.mjs';

/** F5 varsayilan parametreleri. */
export const POCKET_DEFAULTS = {
  max_pocket_area_m2: 0.25,
  min_free_border_ratio: 0.8,
};

/** Bilesenin 4-komsu siniri olan bilesen disi hucrelerin kumesi ve bilesenin kenara degip degmedigi. */
function borderOf(cells, width, height) {
  const own = new Set(cells);
  const border = new Set();
  let touchesEdge = false;
  for (const cell of cells) {
    const x = cell % width;
    const y = (cell - x) / width;
    const around = [[x - 1, y], [x + 1, y], [x, y - 1], [x, y + 1]];
    for (const [nx, ny] of around) {
      if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
        touchesEdge = true;
      } else if (!own.has(ny * width + nx)) {
        border.add(ny * width + nx);
      }
    }
  }
  return { border, touchesEdge };
}

/**
 * Kucuk ic unknown ceplerini aday olarak bulur. Harita kenarina degen unknown bilesenleri
 * (bina disi) aday degildir. Adaylarin yeni etiketi bos.
 */
export function findPockets({ labels, width, height, resolution, params, protect }) {
  const p = { ...POCKET_DEFAULTS, ...params };
  const unknown = new Uint8Array(labels.length);
  for (let i = 0; i < labels.length; i++) unknown[i] = labels[i] === L_UNK ? 1 : 0;
  const components = labelComponents(unknown, width, height, 4);
  const maxCells = p.max_pocket_area_m2 / (resolution * resolution);
  const candidates = [];
  for (let id = 1; id <= components.count; id++) {
    if (components.areas[id] > maxCells) {
      continue;
    }
    const cells = componentCells(components, id);
    if (protect && cells.some((cell) => protect[cell])) {
      continue;
    }
    const { border, touchesEdge } = borderOf(cells, width, height);
    if (touchesEdge || border.size === 0) {
      continue;
    }
    let free = 0;
    for (const cell of border) {
      if (labels[cell] === L_FREE) free += 1;
    }
    const ratio = free / border.size;
    if (ratio < p.min_free_border_ratio) {
      continue;
    }
    candidates.push(makeCandidate({
      step: 'f5', category: 'pocket', indices: cells, newLabels: L_FREE, width, resolution,
      features: { free_border_ratio: Number(ratio.toFixed(2)), cells: cells.length },
    }));
  }
  return candidates;
}
