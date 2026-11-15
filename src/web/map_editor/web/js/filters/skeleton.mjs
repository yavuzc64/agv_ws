// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Zhang-Suen inceltme ve iskelet grafigi yardimcilari (yalniz analiz icin). */

import { neighborOffsets } from './components.mjs';

/** Piksel (x, y) icin P2..P9 komsulari saat yonunde (kuzeyden) verir; disari 0. */
function ring(image, width, height, x, y, out) {
  const at = (nx, ny) => (nx < 0 || ny < 0 || nx >= width || ny >= height ? 0 : image[ny * width + nx]);
  out[0] = at(x, y - 1);
  out[1] = at(x + 1, y - 1);
  out[2] = at(x + 1, y);
  out[3] = at(x + 1, y + 1);
  out[4] = at(x, y + 1);
  out[5] = at(x - 1, y + 1);
  out[6] = at(x - 1, y);
  out[7] = at(x - 1, y - 1);
}

/** Bir inceltme gecisi; silinen piksel sayisini verir. */
function thinPass(image, width, height, firstPass) {
  const p = new Uint8Array(8);
  const remove = [];
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      if (!image[y * width + x]) {
        continue;
      }
      ring(image, width, height, x, y, p);
      const neighbors = p[0] + p[1] + p[2] + p[3] + p[4] + p[5] + p[6] + p[7];
      if (neighbors < 2 || neighbors > 6) {
        continue;
      }
      let transitions = 0;
      for (let k = 0; k < 8; k++) {
        if (!p[k] && p[(k + 1) % 8]) {
          transitions += 1;
        }
      }
      if (transitions !== 1) {
        continue;
      }
      const cond1 = firstPass ? p[0] * p[2] * p[4] : p[0] * p[2] * p[6];
      const cond2 = firstPass ? p[2] * p[4] * p[6] : p[0] * p[4] * p[6];
      if (cond1 === 0 && cond2 === 0) {
        remove.push(y * width + x);
      }
    }
  }
  for (const index of remove) {
    image[index] = 0;
  }
  return remove.length;
}

/** Ikili goruntunun (mask != 0) Zhang-Suen iskeletini yeni Uint8Array olarak verir. */
export function skeletonize(mask, width, height) {
  const image = new Uint8Array(width * height);
  for (let i = 0; i < image.length; i++) {
    image[i] = mask[i] ? 1 : 0;
  }
  let changed = 1;
  while (changed > 0) {
    changed = thinPass(image, width, height, true);
    changed += thinPass(image, width, height, false);
  }
  return image;
}

/** Iskelet hucresinin 8-komsu iskelet komsularinin indekslerini verir. */
export function skeletonNeighbors(skeleton, width, height, index) {
  const x = index % width;
  const y = (index - x) / width;
  const result = [];
  for (const [dx, dy] of neighborOffsets(8)) {
    const nx = x + dx;
    const ny = y + dy;
    if (nx >= 0 && ny >= 0 && nx < width && ny < height && skeleton[ny * width + nx]) {
      result.push(ny * width + nx);
    }
  }
  return result;
}

/** Hucrenin halka etrafindaki 0 -> 1 gecis sayisi (3 ve uzeri kavsak demektir). */
export function crossingNumber(skeleton, width, height, index) {
  const p = new Uint8Array(8);
  const x = index % width;
  ring(skeleton, width, height, x, (index - x) / width, p);
  let transitions = 0;
  for (let k = 0; k < 8; k++) {
    if (!p[k] && p[(k + 1) % 8]) {
      transitions += 1;
    }
  }
  return transitions;
}

/**
 * Iskeletin uc noktalari (tek komsu) ve kavsaklari (gecis sayisi >= 3). Kavsak olcutu
 * komsu sayisi degil gecis sayisidir; merdiven seklindeki kalinlasmalar sahte kavsak olmasin.
 */
export function findEndpointsAndJunctions(skeleton, width, height) {
  const endpoints = [];
  const junctions = new Set();
  for (let i = 0; i < skeleton.length; i++) {
    if (!skeleton[i]) {
      continue;
    }
    if (skeletonNeighbors(skeleton, width, height, i).length === 1) {
      endpoints.push(i);
    } else if (crossingNumber(skeleton, width, height, i) >= 3) {
      junctions.add(i);
    }
  }
  return { endpoints, junctions };
}
