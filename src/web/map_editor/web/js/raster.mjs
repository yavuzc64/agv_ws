// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Hucre izgarasina kenar yumusatmasiz (antialiassiz) cizim algoritmalari.
 * Tarayici canvas'i ara gri tonlar urettigi icin kullanilmaz; harita yalnizca
 * secilen degeri (0, 205, 254) almalidir. Tum fonksiyonlar EditRecorder'a yazar.
 */

/** Iki hucre arasindaki Bresenham dogrusu uzerindeki hucreleri sirayla dondurur. */
export function lineCells(x0, y0, x1, y1) {
  // Bresenham: hata terimi, gercek dogrunun hangi komsu hucreye daha yakin
  // gectigini tamsayi aritmetigiyle izler; her adimda x, y veya ikisi ilerler.
  const cells = [];
  const dx = Math.abs(x1 - x0);
  const dy = -Math.abs(y1 - y0);
  const sx = x0 < x1 ? 1 : -1;
  const sy = y0 < y1 ? 1 : -1;
  let error = dx + dy;
  let x = x0;
  let y = y0;
  for (;;) {
    cells.push([x, y]);
    if (x === x1 && y === y1) {
      return cells;
    }
    const doubled = 2 * error;
    if (doubled >= dy) {
      error += dy;
      x += sx;
    }
    if (doubled <= dx) {
      error += dx;
      y += sy;
    }
  }
}

/** Verilen capta dairesel firca izinin hucre ofsetlerini dondurur. */
export function discOffsets(diameter) {
  // Hucre merkezi daire merkezinden en fazla yaricap kadar uzaksa ize girer;
  // capi 1 olan iz tek hucredir.
  if (diameter <= 1) {
    return [[0, 0]];
  }
  const radius = diameter / 2;
  const reach = Math.floor(radius);
  const offsets = [];
  for (let dy = -reach; dy <= reach; dy++) {
    for (let dx = -reach; dx <= reach; dx++) {
      if (dx * dx + dy * dy <= radius * radius) {
        offsets.push([dx, dy]);
      }
    }
  }
  return offsets;
}

/** Hucre merkezli dairesel firca izi basar. */
export function stampDisc(recorder, cx, cy, diameter, value) {
  for (const [dx, dy] of discOffsets(diameter)) {
    recorder.set(cx + dx, cy + dy, value);
  }
}

/** Verilen kalinlikta (hucre) dogru cizer; uclar yuvarlaktir. */
export function drawLine(recorder, x0, y0, x1, y1, width, value) {
  const offsets = discOffsets(width);
  for (const [x, y] of lineCells(x0, y0, x1, y1)) {
    for (const [dx, dy] of offsets) {
      recorder.set(x + dx, y + dy, value);
    }
  }
}

/** Iki kose hucresi arasindaki dikdortgeni (kenarlar dahil) doldurur. */
export function fillRect(recorder, x0, y0, x1, y1, value) {
  const grid = recorder.grid;
  const left = Math.max(0, Math.min(x0, x1));
  const right = Math.min(grid.width - 1, Math.max(x0, x1));
  const top = Math.max(0, Math.min(y0, y1));
  const bottom = Math.min(grid.height - 1, Math.max(y0, y1));
  for (let y = top; y <= bottom; y++) {
    for (let x = left; x <= right; x++) {
      recorder.set(x, y, value);
    }
  }
}

/** Dikdortgenin cercevesini verilen kalinlikta cizer. */
export function strokeRect(recorder, x0, y0, x1, y1, width, value) {
  strokePolygon(recorder, [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], width, value, true);
}

/** Kose hucreleri sirasiyla verilen cokgenin kenarlarini cizer. */
export function strokePolygon(recorder, points, width, value, closed) {
  const count = closed ? points.length : points.length - 1;
  for (let k = 0; k < count; k++) {
    const [ax, ay] = points[k];
    const [bx, by] = points[(k + 1) % points.length];
    drawLine(recorder, ax, ay, bx, by, width, value);
  }
  if (points.length === 1) {
    stampDisc(recorder, points[0][0], points[0][1], width, value);
  }
}

/** Kose hucreleriyle verilen cokgenin icini ve kenarini doldurur. */
export function fillPolygon(recorder, points, value) {
  // Kosekler hucre merkezinde oldugundan alt ve sag kenar hucreleri merkez
  // testinde disarida kalabilir; bu yuzden ic dolgudan sonra 1 hucrelik cerceve
  // de cizilir.
  if (points.length < 3) {
    strokePolygon(recorder, points, 1, value, true);
    return;
  }
  fillPolygonContinuous(recorder, points.map(([x, y]) => [x + 0.5, y + 0.5]), value);
  strokePolygon(recorder, points, 1, value, true);
}

/**
 * Surekli hucre koordinatlariyla (hucre (x, y) merkezi x + 0.5, y + 0.5) verilen cokgenin
 * icinde merkezi kalan hucreleri doldurur. Dondurulmus dikdortgen gibi koseleri hucre
 * merkezine oturmayan sekiller icindir.
 */
export function fillPolygonContinuous(recorder, corners, value) {
  // Tarama cizgisi (scanline), cift-tek kurali: her satirin hucre merkezi
  // yuksekliginde (y + 0.5) kenar kesisimleri bulunur, siralanir ve ciftler
  // arasindaki hucreler doldurulur. Kenar alt ucu dahil, ust ucu haric sayilir
  // ki ayni koseden gecen iki kenar iki kez sayilmasin.
  if (corners.length < 3) {
    return;
  }
  const grid = recorder.grid;
  const centers = corners;
  const ys = centers.map((p) => p[1]);
  const top = Math.max(0, Math.floor(Math.min(...ys)));
  const bottom = Math.min(grid.height - 1, Math.ceil(Math.max(...ys)));
  for (let row = top; row <= bottom; row++) {
    const scanY = row + 0.5;
    const crossings = [];
    for (let k = 0; k < centers.length; k++) {
      const [ax, ay] = centers[k];
      const [bx, by] = centers[(k + 1) % centers.length];
      if ((ay <= scanY && by > scanY) || (by <= scanY && ay > scanY)) {
        crossings.push(ax + ((scanY - ay) / (by - ay)) * (bx - ax));
      }
    }
    crossings.sort((a, b) => a - b);
    for (let k = 0; k + 1 < crossings.length; k += 2) {
      const first = Math.max(0, Math.ceil(crossings[k] - 0.5));
      const last = Math.min(grid.width - 1, Math.floor(crossings[k + 1] - 0.5));
      for (let x = first; x <= last; x++) {
        recorder.set(x, row, value);
      }
    }
  }
}

/** Tohum hucresiyle ayni degerdeki 4-komsulu bolgeyi yeni degerle doldurur. */
export function floodFill(recorder, x, y, value) {
  // Yigin tabanli doldurma: hucre yigina konurken boyanir, boylece her hucre
  // en fazla bir kez yigina girer ve yigin hucre sayisini asamaz.
  const grid = recorder.grid;
  const target = grid.get(x, y);
  if (target < 0 || target === value) {
    return;
  }
  const width = grid.width;
  const stack = new Int32Array(grid.width * grid.height);
  let size = 0;
  recorder.set(x, y, value);
  stack[size++] = y * width + x;
  while (size > 0) {
    const index = stack[--size];
    const cx = index % width;
    const cy = (index - cx) / width;
    const neighbors = [[cx + 1, cy], [cx - 1, cy], [cx, cy + 1], [cx, cy - 1]];
    for (const [nx, ny] of neighbors) {
      if (grid.get(nx, ny) === target) {
        recorder.set(nx, ny, value);
        stack[size++] = ny * width + nx;
      }
    }
  }
}

/** Bitis noktasini baslangica gore en yakin 45 derecelik yone yaslar. */
export function snapToAngle(x0, y0, x1, y1) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const step = Math.PI / 4;
  const angle = Math.round(Math.atan2(dy, dx) / step) * step;
  // Hucre izgarasinda 45 derecelik yon her eksende -1, 0 veya +1 adimdir; kosegen
  // de yatay/dikey ile ayni adim sayisini kullanir ki hucre merkezlerinden gecsin.
  const length = Math.max(Math.abs(dx), Math.abs(dy));
  return [x0 + Math.round(Math.cos(angle)) * length, y0 + Math.round(Math.sin(angle)) * length];
}

/** Bitis kosesini kare olusturacak sekilde ayarlar. */
export function snapToSquare(x0, y0, x1, y1) {
  const side = Math.max(Math.abs(x1 - x0), Math.abs(y1 - y0));
  return [x0 + Math.sign(x1 - x0 || 1) * side, y0 + Math.sign(y1 - y0 || 1) * side];
}

/**
 * Merkezi (cx, cy) [surekli hucre koordinati], yari eksenleri radiusA ve radiusB [hucre] olan
 * elipsi doldurur. Eksenler gorunum cercevesindedir: rotation gorunum donusu [rad] (donuk
 * gorunumde elips ekrana hizali kalir, haritaya egik yazilir). ringWidth > 0 ise yalniz o
 * kalinlikta halka (cerceve) yazilir. Hucre merkezi elips icindeyse hucre yazilir.
 */
export function fillEllipse(recorder, cx, cy, radiusA, radiusB, rotation, value, ringWidth = 0) {
  const grid = recorder.grid;
  const reach = Math.ceil(Math.max(radiusA, radiusB)) + 1;
  const c = Math.cos(rotation);
  const s = Math.sin(rotation);
  const innerA = radiusA - ringWidth;
  const innerB = radiusB - ringWidth;
  for (let y = Math.max(0, Math.floor(cy) - reach); y <= Math.min(grid.height - 1, Math.floor(cy) + reach); y++) {
    for (let x = Math.max(0, Math.floor(cx) - reach); x <= Math.min(grid.width - 1, Math.floor(cx) + reach); x++) {
      const dx = x + 0.5 - cx;
      const dy = y + 0.5 - cy;
      const vx = c * dx - s * dy;
      const vy = s * dx + c * dy;
      if ((vx * vx) / (radiusA * radiusA) + (vy * vy) / (radiusB * radiusB) > 1) {
        continue;
      }
      const inside = ringWidth > 0 && innerA > 0 && innerB > 0
        && (vx * vx) / (innerA * innerA) + (vy * vy) / (innerB * innerB) <= 1;
      if (!inside) {
        recorder.set(x, y, value);
      }
    }
  }
}
