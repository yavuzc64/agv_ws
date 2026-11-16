// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Nokta secerken yakalama (DOM'suz): hucre merkezi, hucre kosesi, dolu hucre kenari ve
 * aci kilidi. Olcum, secim hizalama ve kat hizalama araclari ayni yakalamayi kullanir.
 * Koordinatlar surekli hucre koordinatidir (hucre (x, y) merkezi x + 0.5, y + 0.5).
 */

import { OCCUPIED } from './grid.mjs';

/** Yakalama kipleri. */
export const SNAP_MODES = ['auto', 'center', 'corner', 'edge', 'none'];

/** Dolu hucre kenari aramasinin varsayilan yaricapi [hucre]. */
const DEFAULT_EDGE_RADIUS_CELLS = 2;

/** Noktayi en yakin hucre merkezine oturtur. */
export function snapToCellCenter(point) {
  return { x: Math.floor(point.x) + 0.5, y: Math.floor(point.y) + 0.5, kind: 'center' };
}

/** Noktayi en yakin hucre kosesine (tamsayi koordinat) oturtur. */
export function snapToCellCorner(point) {
  return { x: Math.round(point.x), y: Math.round(point.y), kind: 'corner' };
}

/**
 * Noktayi, yaricap icindeki en yakin dolu hucrenin kenarina oturtur. Nokta dolu hucrenin
 * icindeyse hucrenin en yakin kenarina cikarilir. Dolu hucre yoksa null doner.
 */
export function snapToOccupiedEdge(grid, point, radiusCells = DEFAULT_EDGE_RADIUS_CELLS) {
  const centerX = Math.floor(point.x);
  const centerY = Math.floor(point.y);
  const reach = Math.ceil(radiusCells);
  let best = null;
  for (let y = centerY - reach; y <= centerY + reach; y++) {
    for (let x = centerX - reach; x <= centerX + reach; x++) {
      if (grid.get(x, y) !== OCCUPIED) {
        continue;
      }
      // Hucre karesine en yakin nokta: nokta karenin disindaysa karenin kenarina kirpilir.
      const nearestX = Math.min(x + 1, Math.max(x, point.x));
      const nearestY = Math.min(y + 1, Math.max(y, point.y));
      const distance = Math.hypot(nearestX - point.x, nearestY - point.y);
      if (distance <= radiusCells && (!best || distance < best.distance)) {
        best = { x: nearestX, y: nearestY, distance, cellX: x, cellY: y };
      }
    }
  }
  if (!best) {
    return null;
  }
  if (best.distance === 0) {
    return { ...pushToCellBorder(best, point), kind: 'edge' };
  }
  return { x: best.x, y: best.y, kind: 'edge' };
}

/** Hucrenin icindeki noktayi hucrenin en yakin kenarina iter. */
function pushToCellBorder(best, point) {
  const gaps = [
    { x: best.cellX, y: point.y, d: point.x - best.cellX },
    { x: best.cellX + 1, y: point.y, d: best.cellX + 1 - point.x },
    { x: point.x, y: best.cellY, d: point.y - best.cellY },
    { x: point.x, y: best.cellY + 1, d: best.cellY + 1 - point.y },
  ];
  const nearest = gaps.reduce((a, b) => (b.d < a.d ? b : a));
  return { x: nearest.x, y: nearest.y };
}

/**
 * Secilen kipe gore noktayi yakalar. "auto": dolu hucre kenari varsa o, yoksa hucre
 * merkezi. "none": nokta aynen doner. Donus: {x, y, kind}.
 */
export function snapPoint(grid, point, { mode = 'auto', radiusCells = DEFAULT_EDGE_RADIUS_CELLS } = {}) {
  if (mode === 'none') {
    return { x: point.x, y: point.y, kind: 'free' };
  }
  if (mode === 'center') {
    return snapToCellCenter(point);
  }
  if (mode === 'corner') {
    return snapToCellCorner(point);
  }
  const edge = snapToOccupiedEdge(grid, point, radiusCells);
  if (mode === 'edge') {
    return edge ?? { x: point.x, y: point.y, kind: 'free' };
  }
  return edge ?? snapToCellCenter(point);
}

/**
 * Bitis noktasini baslangica gore, ekran eksenlerine gore verilen aci adiminin (rad)
 * katina kilitler. viewRotation gorunum donusudur: fark vektoru ekran cercevesine
 * cevrilir, aci yuvarlanir, uzunluk korunur ve hucre cercevesine geri cevrilir.
 */
export function lockAngle(start, end, stepRad, viewRotation = 0) {
  const c = Math.cos(viewRotation);
  const s = Math.sin(viewRotation);
  const dx = end.x - start.x;
  const dy = end.y - start.y;
  const view = { x: c * dx - s * dy, y: s * dx + c * dy };
  const angle = Math.round(Math.atan2(view.y, view.x) / stepRad) * stepRad;
  const length = Math.hypot(view.x, view.y);
  const locked = { x: Math.cos(angle) * length, y: Math.sin(angle) * length };
  return {
    x: start.x + c * locked.x + s * locked.y,
    y: start.y - s * locked.x + c * locked.y,
  };
}
