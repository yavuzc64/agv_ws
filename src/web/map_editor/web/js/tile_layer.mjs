// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Bir hucre izgarasinin ekran gosterimi: 256x256 parca canvas'lari, palet ve bekleyen
 * boyama dikdortgeni. Gorunum (MapView) birden cok katman tutabilir; her katmanin kendi
 * hucre-cercevesi donusumu (pose) vardir ve CSS matrisine kamerayla birlikte uygulanir.
 *
 * Neden parca: duzenleme yalnizca dokundugu parcalari boyar, kamera degisince hicbir
 * parca yeniden boyanmaz (yalniz kabin CSS donusumu degisir).
 */

import { FREE, OCCUPIED, UNKNOWN } from './grid.mjs';
import { IDENTITY } from './transform2d.mjs';

/** Harita parca boyutu [hucre]. */
const TILE_SIZE = 256;
/**
 * Parcalar komsularina bu kadar tasar [hucre]. Donuk veya kesirli olcekte parca kenarlari
 * kenar yumusatmasiyla cizilir; ortusen ayni icerik sac teli gibi bosluklari gizler.
 */
const TILE_OVERLAP = 1;

/** Hucre degerinin goruntu rengi [r, g, b]. */
export const VALUE_COLORS = {
  [OCCUPIED]: [24, 30, 42],
  [FREE]: [238, 241, 245],
  [UNKNOWN]: [128, 137, 150],
};

/** 0-255 her piksel degeri icin RGBA tablosu (little-endian Uint32); renk dizisinin 4. ogesi alfa (varsayilan 255). */
export function buildPalette(colors = VALUE_COLORS) {
  const palette = new Uint32Array(256);
  for (let value = 0; value < 256; value++) {
    const [r, g, b, a = 255] = colors[value] ?? [value, value, value];
    palette[value] = (a << 24) | (b << 16) | (g << 8) | r;
  }
  return palette;
}

/** Iki dikdortgeni kapsayan dikdortgeni dondurur; biri null olabilir. */
export function unionBounds(a, b) {
  if (!a) return b;
  if (!b) return a;
  return {
    x0: Math.min(a.x0, b.x0), y0: Math.min(a.y0, b.y0),
    x1: Math.max(a.x1, b.x1), y1: Math.max(a.y1, b.y1),
  };
}

/** Bir izgaranin parca canvas'lari. */
export class TileLayer {
  /** Katmani kap ogesine ve palete baglar. */
  constructor(container, palette = buildPalette()) {
    this.container = container;
    this.palette = palette;
    this.grid = null;
    this.tiles = [];
    this.pendingBounds = null;
    // Katmanin hucre cercevesindeki konumu (referans katman icin); etkin katmanda ozdes.
    this.pose = { ...IDENTITY };
  }

  /** Izgarayi yukler, parcalari olusturup tamamini boyar. */
  setGrid(grid) {
    this.grid = grid;
    this.tiles = createTiles(grid.width, grid.height);
    this.container.replaceChildren(...this.tiles.map((tile) => tile.canvas));
    this.pendingBounds = null;
    this.paintRegion({ x0: 0, y0: 0, x1: grid.width - 1, y1: grid.height - 1 });
  }

  /** Hucre dikdortgenini (dahil) bir sonraki boyama icin isaretler. */
  markDirty(bounds) {
    this.pendingBounds = unionBounds(this.pendingBounds, bounds);
  }

  /** Bekleyen boyama varsa true. */
  hasPending() {
    return this.pendingBounds !== null;
  }

  /** Bekleyen dikdortgeni boyar; harcanan sureyi [ms] verir (bekleyen yoksa 0). */
  flush() {
    if (!this.pendingBounds) {
      return 0;
    }
    const started = performance.now();
    this.paintRegion(this.pendingBounds);
    this.pendingBounds = null;
    return performance.now() - started;
  }

  /** Bolgeyi, kesistigi her parcaya yalnizca kesisim boyutunda bir ImageData ile boyar. */
  paintRegion(bounds) {
    for (const tile of this.tiles) {
      const x0 = Math.max(bounds.x0, tile.x0);
      const y0 = Math.max(bounds.y0, tile.y0);
      const x1 = Math.min(bounds.x1, tile.x0 + tile.width - 1);
      const y1 = Math.min(bounds.y1, tile.y0 + tile.height - 1);
      if (x0 > x1 || y0 > y1) {
        continue;
      }
      tile.context.putImageData(this.colorize(x0, y0, x1, y1), x0 - tile.x0, y0 - tile.y0);
    }
  }

  /** Hucre dikdortgenini (dahil) paletle renklendirilmis ImageData'ya cevirir. */
  colorize(x0, y0, x1, y1) {
    const { width, data } = this.grid;
    const regionWidth = x1 - x0 + 1;
    const regionHeight = y1 - y0 + 1;
    const region = new ImageData(regionWidth, regionHeight);
    const words = new Uint32Array(region.data.buffer);
    for (let y = 0; y < regionHeight; y++) {
      const source = (y0 + y) * width + x0;
      const target = y * regionWidth;
      for (let x = 0; x < regionWidth; x++) {
        words[target + x] = this.palette[data[source + x]];
      }
    }
    return region;
  }

  /** Kabin CSS donusumunu verilen matrisle (kamera x katman konumu) ayarlar. */
  setTransform(matrix) {
    this.container.style.transform = `matrix(${matrix.join(', ')})`;
  }
}

/** Harita boyutunu kapsayan, komsularina TILE_OVERLAP kadar tasan parca canvas'lari kurar. */
function createTiles(width, height) {
  const tiles = [];
  for (let y = 0; y < height; y += TILE_SIZE) {
    for (let x = 0; x < width; x += TILE_SIZE) {
      const x0 = Math.max(0, x - TILE_OVERLAP);
      const y0 = Math.max(0, y - TILE_OVERLAP);
      const x1 = Math.min(width, x + TILE_SIZE + TILE_OVERLAP);
      const y1 = Math.min(height, y + TILE_SIZE + TILE_OVERLAP);
      const canvas = document.createElement('canvas');
      canvas.width = x1 - x0;
      canvas.height = y1 - y0;
      canvas.className = 'map-tile';
      canvas.style.left = `${x0}px`;
      canvas.style.top = `${y0}px`;
      canvas.style.width = `${x1 - x0}px`;
      canvas.style.height = `${y1 - y0}px`;
      tiles.push({ x0, y0, width: x1 - x0, height: y1 - y0, canvas, context: canvas.getContext('2d') });
    }
  }
  return tiles;
}
