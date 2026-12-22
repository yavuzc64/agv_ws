// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Bagli bilesen etiketleme (4 veya 8 komsuluk) ve bilesen ozellikleri.
 * Kural: dolu hucreler 8-komsulukla, bos ve bilinmeyen bolgeler 4-komsulukla bulunur.
 */

const NEIGHBORS_4 = [[1, 0], [-1, 0], [0, 1], [0, -1]];
const NEIGHBORS_8 = [...NEIGHBORS_4, [1, 1], [1, -1], [-1, 1], [-1, -1]];

/** Baglanti turunun komsu ofsetlerini verir. */
export function neighborOffsets(connectivity) {
  return connectivity === 8 ? NEIGHBORS_8 : NEIGHBORS_4;
}

/**
 * mask[i] != 0 olan hucrelerin bagli bilesenlerini bulur.
 * Donus: ids (hucre -> bilesen no, 0 = yok, 1'den baslar), count, order (hucreler
 * bilesen bilesen dizili), starts (bilesen no -> order baslangici, count + 2 uzunlukta),
 * areas (hucre sayisi) ve bounds (x0, y0, x1, y1).
 */
export function labelComponents(mask, width, height, connectivity) {
  const offsets = neighborOffsets(connectivity);
  const ids = new Int32Array(width * height);
  const order = new Int32Array(width * height);
  const starts = [0, 0];
  const areas = [0];
  const bounds = [null];
  let fill = 0;
  let count = 0;
  for (let seed = 0; seed < ids.length; seed++) {
    if (!mask[seed] || ids[seed]) {
      continue;
    }
    count += 1;
    const begin = fill;
    ids[seed] = count;
    order[fill++] = seed;
    let head = begin;
    let x0 = width;
    let y0 = height;
    let x1 = 0;
    let y1 = 0;
    while (head < fill) {
      const index = order[head++];
      const x = index % width;
      const y = (index - x) / width;
      if (x < x0) x0 = x;
      if (x > x1) x1 = x;
      if (y < y0) y0 = y;
      if (y > y1) y1 = y;
      for (const [dx, dy] of offsets) {
        const nx = x + dx;
        const ny = y + dy;
        if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
          continue;
        }
        const next = ny * width + nx;
        if (mask[next] && !ids[next]) {
          ids[next] = count;
          order[fill++] = next;
        }
      }
    }
    starts[count + 1] = fill;
    starts[count] = begin;
    areas.push(fill - begin);
    bounds.push({ x0, y0, x1, y1 });
  }
  return { ids, count, order, starts, areas, bounds, width, height };
}

/** Bilesenin hucre indekslerini (order'dan alt dizi) verir. */
export function componentCells(result, id) {
  return result.order.subarray(result.starts[id], result.starts[id] + result.areas[id]);
}

/** Bilesenin sinir kutusu kosegeni [hucre]. */
export function boundsDiagonal(box) {
  return Math.hypot(box.x1 - box.x0 + 1, box.y1 - box.y0 + 1);
}

/**
 * Hucre kumesinin ana ekseni: elongation (uzun / kisa eksen standart sapma orani, tek
 * hucrede 1), angle [rad] uzun eksenin x ile acisi, center (x, y).
 */
export function principalAxes(cells, width) {
  const n = cells.length;
  let mx = 0;
  let my = 0;
  for (let k = 0; k < n; k++) {
    const x = cells[k] % width;
    mx += x;
    my += (cells[k] - x) / width;
  }
  mx /= n;
  my /= n;
  let sxx = 0;
  let syy = 0;
  let sxy = 0;
  for (let k = 0; k < n; k++) {
    const x = cells[k] % width - mx;
    const y = Math.floor(cells[k] / width) - my;
    sxx += x * x;
    syy += y * y;
    sxy += x * y;
  }
  sxx /= n;
  syy /= n;
  sxy /= n;
  const trace = sxx + syy;
  const spread = Math.sqrt(Math.max(0, (sxx - syy) * (sxx - syy) / 4 + sxy * sxy));
  const major = trace / 2 + spread;
  const minor = Math.max(0, trace / 2 - spread);
  // Tek hucre veya duz cizgi (kisa eksen 0) icin oran sinirsiz olmasin diye yarim hucre
  // varyansi tabani konur (tek hucrenin kendi varyansi 1/12'dir).
  const floor = 1 / 12;
  return {
    elongation: Math.sqrt((major + floor) / (minor + floor)),
    angle: 0.5 * Math.atan2(2 * sxy, sxx - syy),
    center: [mx, my],
  };
}
