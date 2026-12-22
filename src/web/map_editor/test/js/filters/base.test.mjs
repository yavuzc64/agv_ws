// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Analiz temel modulleri (etiket, bilesen, uzaklik, iskelet) icin Node birim testleri. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { labelComponents, principalAxes } from '../../../web/js/filters/components.mjs';
import { distanceToSource } from '../../../web/js/filters/distance.mjs';
import {
  hasCanonicalValues, labelsFromPixels, L_FREE, L_OCC, L_UNK, representativeValues,
} from '../../../web/js/filters/labels.mjs';
import { findEndpointsAndJunctions, skeletonize } from '../../../web/js/filters/skeleton.mjs';

const META = { occupied_thresh: 0.65, free_thresh: 0.196 };

test('trinary etiketleme 0, 205 ve 254 degerlerini dogru siniflar', () => {
  const labels = labelsFromPixels(Uint8Array.from([0, 205, 254, 80, 250]), META);
  assert.deepEqual([...labels], [L_OCC, L_UNK, L_FREE, L_OCC, L_FREE]);
  assert.equal(hasCanonicalValues(META), true);
  assert.equal(hasCanonicalValues({ occupied_thresh: 1.0, free_thresh: 0.196 }), false);
});

test('sinif temsilcisi haritada en sik kullanilan degerdir', () => {
  const pixels = Uint8Array.from([0, 0, 10, 254, 254, 252, 205]);
  const labels = labelsFromPixels(pixels, META);
  assert.deepEqual(representativeValues(pixels, labels), [0, 254, 205]);
});

test('capraz tek piksel 8-komsulukta tek, 4-komsulukta ayri bilesen olur', () => {
  const mask = Uint8Array.from([
    1, 0, 0,
    0, 1, 0,
    0, 0, 1,
  ]);
  assert.equal(labelComponents(mask, 3, 3, 8).count, 1);
  assert.equal(labelComponents(mask, 3, 3, 4).count, 3);
});

test('bilesen alani, sinir kutusu ve hucre sirasi tutarlidir', () => {
  const mask = new Uint8Array(25);
  mask[6] = mask[7] = mask[11] = 1;
  mask[24] = 1;
  const result = labelComponents(mask, 5, 5, 4);
  assert.equal(result.count, 2);
  assert.equal(result.areas[1], 3);
  assert.deepEqual(result.bounds[1], { x0: 1, y0: 1, x1: 2, y1: 1 + 1 });
  assert.equal(result.areas[2], 1);
});

test('ana eksen cizgide uzama oranini buyuk, karede 1e yakin verir', () => {
  const line = Int32Array.from({ length: 10 }, (_, i) => i);
  assert.ok(principalAxes(line, 20).elongation > 3);
  const square = Int32Array.from([0, 1, 20, 21]);
  assert.ok(principalAxes(square, 20).elongation < 1.5);
});

test('uzaklik donusumu brute force ile ayni sonucu verir', () => {
  const width = 17;
  const height = 11;
  const source = new Uint8Array(width * height);
  source[3 * width + 4] = 1;
  source[9 * width + 14] = 1;
  source[0] = 1;
  const result = distanceToSource(source, width, height);
  const points = [];
  for (let i = 0; i < source.length; i++) {
    if (source[i]) points.push([i % width, Math.floor(i / width)]);
  }
  for (let i = 0; i < result.length; i++) {
    const x = i % width;
    const y = Math.floor(i / width);
    const expected = Math.min(...points.map(([px, py]) => Math.hypot(px - x, py - y)));
    assert.ok(Math.abs(result[i] - expected) < 1e-4, `hucre ${x},${y}`);
  }
});

test('kaynak yoksa uzaklik cok buyuk olur', () => {
  assert.ok(distanceToSource(new Uint8Array(9), 3, 3)[4] > 1e5);
});

test('kalin cizgi iskeleti tek parca olur ve iki ucu vardir', () => {
  const width = 30;
  const height = 9;
  const mask = new Uint8Array(width * height);
  for (let y = 3; y <= 5; y++) {
    for (let x = 2; x < 28; x++) {
      mask[y * width + x] = 1;
    }
  }
  const skeleton = skeletonize(mask, width, height);
  const { endpoints, junctions } = findEndpointsAndJunctions(skeleton, width, height);
  assert.equal(labelComponents(skeleton, width, height, 8).count, 1);
  assert.equal(endpoints.length, 2);
  assert.equal(junctions.size, 0);
});
