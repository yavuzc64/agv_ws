// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Analiz testleri icin sentetik harita yapicilari (satir 0 haritanin ustu). */

import { deriveProfile, emptyRawProfile } from '../../../web/js/filters/profile.mjs';

export const OCC_PIXEL = 0;
export const FREE_PIXEL = 254;
export const UNK_PIXEL = 205;
export const META = { resolution: 0.05, occupied_thresh: 0.65, free_thresh: 0.196 };

/** Verilen dolgu degeriyle bir harita (pixels, width, height) olusturur. */
export function makeMap(width, height, fill = UNK_PIXEL) {
  return { width, height, pixels: new Uint8Array(width * height).fill(fill) };
}

/** Dikdortgeni (dahil) verilen degerle doldurur. */
export function fillRect(map, x0, y0, x1, y1, value) {
  for (let y = y0; y <= y1; y++) {
    for (let x = x0; x <= x1; x++) {
      map.pixels[y * map.width + x] = value;
    }
  }
}

/** Dolu duvarla cevrili bos bir oda cizer (dis sinir dahil). */
export function room(map, x0, y0, x1, y1) {
  fillRect(map, x0, y0, x1, y1, OCC_PIXEL);
  fillRect(map, x0 + 1, y0 + 1, x1 - 1, y1 - 1, FREE_PIXEL);
}

/** Kare footprint (yari kenar halfM) ve bilinmeyen engel sayilmayan profil uretir. */
export function squareProfile(halfM, overrides = {}) {
  const raw = {
    ...emptyRawProfile(),
    footprint: [[halfM, halfM], [halfM, -halfM], [-halfM, -halfM], [-halfM, halfM]],
    track_unknown_space: true,
    allow_unknown: true,
    inflation_radius: 0.65,
    cost_scaling_factor: 3.0,
    ...overrides,
  };
  return deriveProfile(raw);
}

/** Kopya haritadan degistirilebilir yeni harita verir. */
export function cloneMap(map) {
  return { ...map, pixels: Uint8Array.from(map.pixels) };
}
