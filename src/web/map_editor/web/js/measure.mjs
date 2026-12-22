// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Olcum hesaplari (DOM'suz). Olcumler map cercevesinde METRE noktalaridir; boylece gorunum
 * donusunden, kip degisiminden ve (ileride) baska katin ustunde cizilmekten etkilenmez.
 *
 * Olcum nesnesi: {id, kind, points: [[x, y], ...]} ve kind:
 *   distance (2 nokta), path (>= 2), circle (3 nokta, cevre uzerinde), angle (3 nokta:
 *   kol, tepe, kol), area (>= 3), clearance (2 nokta: acikligin iki ucu, merkez ortadadir).
 */

import { OCCUPIED } from './grid.mjs';

/** Olcum turleri ve gorunen adlari. */
export const MEASURE_KINDS = {
  distance: 'Mesafe',
  path: 'Çoklu çizgi',
  circle: 'Yarıçap',
  angle: 'Açı',
  area: 'Alan',
  clearance: 'Açıklık',
};

/** Ucuncu noktanin dogruya uzakligi bu degerin [m] altindaysa noktalar dogrusal sayilir. */
const COLLINEAR_EPSILON_M = 1e-6;
/** Aciklik isinlarinin aci adimi [derece] ve isin ilerleme adimi [hucre]. */
const RAY_ANGLE_STEP_DEG = 5;
const RAY_STEP_CELLS = 0.1;
/** Isabet noktasini inceltme tekrari (adim 0.1 hucre -> yaklasik 1e-4 hucre). */
const RAY_REFINE_ITERATIONS = 10;

/** Iki nokta arasindaki mesafe. */
export function distance(a, b) {
  return Math.hypot(b[0] - a[0], b[1] - a[1]);
}

/** Cizgi parcasi bilgisi: uzunluk, farklar ve map cercevesinde yon acisi [derece]. */
export function segmentInfo(a, b) {
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  return { length: Math.hypot(dx, dy), dx, dy, angleDeg: (Math.atan2(dy, dx) * 180) / Math.PI };
}

/** Noktalar dizisinin toplam uzunlugu ve parca uzunluklari. */
export function polylineLength(points) {
  const parts = [];
  for (let k = 1; k < points.length; k++) {
    parts.push(distance(points[k - 1], points[k]));
  }
  return { total: parts.reduce((sum, part) => sum + part, 0), parts };
}

/** Cokgenin alani (mutlak) ve cevresi. */
export function polygonAreaPerimeter(points) {
  let twiceArea = 0;
  let perimeter = 0;
  for (let k = 0; k < points.length; k++) {
    const [x1, y1] = points[k];
    const [x2, y2] = points[(k + 1) % points.length];
    twiceArea += x1 * y2 - x2 * y1;
    perimeter += Math.hypot(x2 - x1, y2 - y1);
  }
  return { area: Math.abs(twiceArea) / 2, perimeter };
}

/** Uc noktadan gecen cember; noktalar dogrusalsa null. */
export function circleFromThreePoints(p1, p2, p3) {
  // Iki kirisin orta dikmelerinin kesisimi: dogrusal denklem sisteminin determinanti
  // sifira yakinsa noktalar bir dogru uzerindedir.
  const [ax, ay] = p1;
  const [bx, by] = p2;
  const [cx, cy] = p3;
  const determinant = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
  if (Math.abs(determinant) < COLLINEAR_EPSILON_M) {
    return null;
  }
  const a2 = ax * ax + ay * ay;
  const b2 = bx * bx + by * by;
  const c2 = cx * cx + cy * cy;
  const x = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / determinant;
  const y = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / determinant;
  return { center: [x, y], radius: Math.hypot(ax - x, ay - y) };
}

/** Tepe noktasindaki ic aci [derece, 0-180]; kol sifir uzunluksa null. */
export function angleAtVertex(vertex, a, b) {
  const ux = a[0] - vertex[0];
  const uy = a[1] - vertex[1];
  const vx = b[0] - vertex[0];
  const vy = b[1] - vertex[1];
  const lengths = Math.hypot(ux, uy) * Math.hypot(vx, vy);
  if (lengths === 0) {
    return null;
  }
  const cosine = Math.min(1, Math.max(-1, (ux * vx + uy * vy) / lengths));
  return (Math.acos(cosine) * 180) / Math.PI;
}

/**
 * Hucre noktasindan verilen yonde ilk dolu hucreye kadar isin atar. Koordinatlar surekli
 * hucre koordinatidir; donus {distance [hucre], x, y} veya maxCells icinde engel yoksa null.
 */
export function castRay(grid, x, y, dirX, dirY, maxCells) {
  const norm = Math.hypot(dirX, dirY);
  const stepX = (dirX / norm) * RAY_STEP_CELLS;
  const stepY = (dirY / norm) * RAY_STEP_CELLS;
  const steps = Math.ceil(maxCells / RAY_STEP_CELLS);
  let px = x;
  let py = y;
  for (let k = 1; k <= steps; k++) {
    px += stepX;
    py += stepY;
    const cellX = Math.floor(px);
    const cellY = Math.floor(py);
    if (!grid.inBounds(cellX, cellY)) {
      return null;
    }
    if (grid.get(cellX, cellY) === OCCUPIED) {
      return refineHit(grid, x, y, stepX, stepY, k);
    }
  }
  return null;
}

/**
 * Adim kuantalamasini gidermek icin sinir noktasini ikili aramayla inceltir: k-1. adim
 * bos, k. adim doludur; aradaki yarim adimlar bu araligi daraltir.
 */
function refineHit(grid, x, y, stepX, stepY, k) {
  let low = k - 1;
  let high = k;
  for (let iteration = 0; iteration < RAY_REFINE_ITERATIONS; iteration++) {
    const middle = (low + high) / 2;
    const occupied = grid.get(Math.floor(x + stepX * middle), Math.floor(y + stepY * middle)) === OCCUPIED;
    if (occupied) {
      high = middle;
    } else {
      low = middle;
    }
  }
  return { distance: high * RAY_STEP_CELLS, x: x + stepX * high, y: y + stepY * high };
}

/**
 * Noktadaki en dar acikligi bulur: zit yonlu isin ciftlerinin toplam uzunlugunu
 * her RAY_ANGLE_STEP_DEG'de hesaplar, en kisasini verir. Iki ucu da bulunmayan yonler
 * atlanir. Donus {widthCells, angleDeg, a: [x, y], b: [x, y]} (hucre koordinati) veya null.
 */
export function narrowestOpening(grid, x, y, maxCells) {
  let best = null;
  for (let angle = 0; angle < 180; angle += RAY_ANGLE_STEP_DEG) {
    const radians = (angle * Math.PI) / 180;
    const dx = Math.cos(radians);
    const dy = Math.sin(radians);
    const forward = castRay(grid, x, y, dx, dy, maxCells);
    const backward = castRay(grid, x, y, -dx, -dy, maxCells);
    if (!forward || !backward) {
      continue;
    }
    const widthCells = forward.distance + backward.distance;
    if (!best || widthCells < best.widthCells) {
      best = {
        widthCells, angleDeg: angle,
        a: [forward.x, forward.y], b: [backward.x, backward.y],
      };
    }
  }
  return best;
}

/** Uzunlugu okunur metne cevirir: 1 m alti santimetre, ustu metre. */
export function formatLength(meters) {
  const abs = Math.abs(meters);
  if (abs < 0.1) {
    return `${(meters * 100).toFixed(1)} cm`;
  }
  if (abs < 1) {
    return `${(meters * 100).toFixed(0)} cm`;
  }
  return `${meters.toFixed(2)} m`;
}

/** Alani okunur metne cevirir. */
export function formatArea(squareMeters) {
  return squareMeters < 0.1 ? `${(squareMeters * 10000).toFixed(0)} cm²` : `${squareMeters.toFixed(2)} m²`;
}

/**
 * Aciklik genisligi icin robot yargisi. profile: {can_reach, robot_min_width_m,
 * circumscribed_radius_m}; profil eksikse null (yalniz mesafe gosterilir).
 */
export function robotVerdict(widthMeters, profile) {
  if (!profile || !profile.can_reach || profile.robot_min_width_m === null) {
    return null;
  }
  if (widthMeters < profile.robot_min_width_m) {
    return 'robot geçemez';
  }
  if (profile.circumscribed_radius_m !== null && widthMeters < 2 * profile.circumscribed_radius_m) {
    return 'robot geçer, dönemez';
  }
  return 'robot geçer ve dönebilir';
}

/**
 * Olcumun etiket satirlarini verir; ilk satir ana degerdir. profile yalniz aciklik
 * olcumunde robot yargisi icin kullanilir.
 */
export function describeMeasurement(measurement, profile = null) {
  const { kind, points } = measurement;
  if (kind === 'distance') {
    const info = segmentInfo(points[0], points[1]);
    return [formatLength(info.length),
      `Δx ${formatLength(info.dx)} · Δy ${formatLength(info.dy)}`, `${info.angleDeg.toFixed(1)}°`];
  }
  if (kind === 'path') {
    const { total, parts } = polylineLength(points);
    return [`Toplam ${formatLength(total)}`, `${parts.length} parça`];
  }
  if (kind === 'circle') {
    const circle = circleFromThreePoints(points[0], points[1], points[2]);
    if (!circle) {
      return ['noktalar doğrusal'];
    }
    return [`r ${formatLength(circle.radius)}`, `Ø ${formatLength(2 * circle.radius)}`,
      `merkez (${circle.center[0].toFixed(2)}, ${circle.center[1].toFixed(2)}) m`];
  }
  if (kind === 'angle') {
    const angle = angleAtVertex(points[1], points[0], points[2]);
    return [angle === null ? 'kol uzunluğu sıfır' : `${angle.toFixed(1)}°`];
  }
  if (kind === 'area') {
    const { area, perimeter } = polygonAreaPerimeter(points);
    return [formatArea(area), `çevre ${formatLength(perimeter)}`];
  }
  if (kind === 'clearance') {
    const width = distance(points[0], points[1]);
    const verdict = robotVerdict(width, profile);
    return verdict ? [formatLength(width), verdict] : [formatLength(width)];
  }
  return [];
}

/** Yazilan uzunlugu ("1,25" veya "1.25") sayiya cevirir; gecersiz veya pozitif degilse null. */
export function parseLengthInput(text) {
  const value = Number(String(text).trim().replace(',', '.'));
  return Number.isFinite(value) && value > 0 ? value : null;
}

/** "genislik x yukseklik" (x, X, * veya × ayiracli; ikincisi yoksa kare) yazisini {a, b}'ye cevirir; gecersizse null. */
export function parseSizeInput(text) {
  const parts = String(text).toLowerCase().replace(/[*×]/g, 'x').split('x').filter((part) => part !== '');
  if (parts.length === 0 || parts.length > 2) {
    return null;
  }
  const a = parseLengthInput(parts[0]);
  const b = parts.length === 2 ? parseLengthInput(parts[1]) : a;
  return a === null || b === null ? null : { a, b };
}

/** from noktasindan toward noktasina dogru length kadar ilerlenen nokta; yon yoksa +x kullanilir. */
export function pointAtDistance(from, toward, length) {
  let dx = toward ? toward[0] - from[0] : 1;
  let dy = toward ? toward[1] - from[1] : 0;
  const norm = Math.hypot(dx, dy);
  if (norm === 0) {
    dx = 1;
    dy = 0;
  } else {
    dx /= norm;
    dy /= norm;
  }
  return [from[0] + dx * length, from[1] + dy * length];
}
