// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** selection: maske, sihirli degnek, parca donusumu, duvar baglantisi, iki nokta hizalama. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { EditRecorder, FREE, Grid, OCCUPIED, UNKNOWN } from '../../web/js/grid.mjs';
import {
  applyPatchTransform, combineMasks, extractPatch, fillMask, flipPatch, maskBounds, maskCount,
  maskFromPolygon, poseAbout, transformedCells, wandMask,
} from '../../web/js/selection.mjs';
import { applyTransform, fromPointPairs } from '../../web/js/transform2d.mjs';

/** Bos (FREE) izgara kurar. */
function blank(width, height) {
  return new Grid(width, height, new Uint8Array(width * height).fill(FREE));
}

/** Izgaradaki dolu hucrelerin [x, y] listesini verir. */
function occupied(grid) {
  const cells = [];
  for (let y = 0; y < grid.height; y++) {
    for (let x = 0; x < grid.width; x++) {
      if (grid.get(x, y) === OCCUPIED) cells.push([x, y]);
    }
  }
  return cells;
}

/** Dolu hucrelerin 8-komsulukla tek bilesen olup olmadigini soyler. */
function isEightConnected(cells) {
  const keys = new Set(cells.map(([x, y]) => `${x},${y}`));
  const seen = new Set([`${cells[0][0]},${cells[0][1]}`]);
  const stack = [cells[0]];
  while (stack.length) {
    const [x, y] = stack.pop();
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        const key = `${x + dx},${y + dy}`;
        if (keys.has(key) && !seen.has(key)) {
          seen.add(key);
          stack.push([x + dx, y + dy]);
        }
      }
    }
  }
  return seen.size === keys.size;
}

test('cokgen maskesi merkez kuraliyla secer; birlestirme ve fark', () => {
  const rect = maskFromPolygon(10, 10, [[2, 2], [6, 2], [6, 5], [2, 5]]);
  assert.equal(maskCount(rect), 12);
  assert.deepEqual(maskBounds(rect, 10, 10), { x0: 2, y0: 2, x1: 5, y1: 4 });
  const other = maskFromPolygon(10, 10, [[5, 3], [8, 3], [8, 6], [5, 6]]);
  assert.equal(maskCount(combineMasks(rect, other, 'add')), 12 + 9 - 2);
  assert.equal(maskCount(combineMasks(rect, other, 'subtract')), 12 - 2);
  assert.equal(maskCount(combineMasks(rect, other, 'replace')), 9);
  assert.equal(maskBounds(new Uint8Array(100), 10, 10), null);
});

test('sihirli degnek: dolu capraz duvar tek parca, bos alan 4-komsu', () => {
  const grid = blank(8, 8);
  for (let k = 0; k < 8; k++) grid.data[k * 8 + k] = OCCUPIED;
  assert.equal(maskCount(wandMask(grid, 3, 3)), 8);
  // Capraz duvar bos alani ikiye boler: 4-komsulukla tek taraf secilir.
  assert.equal(maskCount(wandMask(grid, 6, 1)), 28);
  assert.equal(maskCount(wandMask(grid, -1, 0)), 0);
});

test('tasima: kaynak bosalir, hedef birebir ayni degerleri alir, tek kayit', () => {
  const grid = blank(20, 10);
  for (let x = 2; x <= 6; x++) grid.data[3 * 20 + x] = OCCUPIED;
  grid.data[3 * 20 + 4] = UNKNOWN;
  const mask = maskFromPolygon(20, 10, [[2, 3], [7, 3], [7, 4], [2, 4]]);
  const patch = extractPatch(grid, mask);
  const recorder = new EditRecorder(grid);
  applyPatchTransform(recorder, patch, poseAbout([4.5, 3.5], 10, 2, 0), { vacateValue: UNKNOWN });
  const entry = recorder.finish({ tool: 'transform' });
  assert.deepEqual([12, 13, 14, 15, 16].map((x) => grid.get(x, 5)), [OCCUPIED, OCCUPIED, UNKNOWN, OCCUPIED, OCCUPIED]);
  assert.deepEqual([2, 3, 4, 5, 6].map((x) => grid.get(x, 3)), [UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN, UNKNOWN]);
  // Geri alma: tum degisiklik tek adimda baslangica doner.
  for (let k = 0; k < entry.indices.length; k++) grid.data[entry.indices[k]] = entry.oldValues[k];
  assert.deepEqual(occupied(grid).length, 4);
  assert.equal(grid.get(4, 3), UNKNOWN);
});

test('kopya: vacateValue null iken kaynak degismez', () => {
  const grid = blank(12, 6);
  grid.data[2 * 12 + 2] = OCCUPIED;
  const patch = extractPatch(grid, maskFromPolygon(12, 6, [[2, 2], [3, 2], [3, 3], [2, 3]]));
  const recorder = new EditRecorder(grid);
  applyPatchTransform(recorder, patch, poseAbout([2.5, 2.5], 5, 0, 0), { vacateValue: null });
  assert.deepEqual(occupied(grid), [[2, 2], [7, 2]]);
});

test('90 derece dondurme 5x1 cubugu 1x5 yapar ve cikti yalniz kaynak degerleri icerir', () => {
  const grid = blank(21, 21);
  for (let x = 8; x <= 12; x++) grid.data[10 * 21 + x] = OCCUPIED;
  const patch = extractPatch(grid, maskFromPolygon(21, 21, [[8, 10], [13, 10], [13, 11], [8, 11]]));
  const recorder = new EditRecorder(grid);
  applyPatchTransform(recorder, patch, poseAbout([10.5, 10.5], 0, 0, Math.PI / 2), { vacateValue: UNKNOWN });
  assert.deepEqual(occupied(grid), [[10, 8], [10, 9], [10, 10], [10, 11], [10, 12]]);
  assert.ok(grid.data.every((v) => [OCCUPIED, FREE, UNKNOWN].includes(v)));
});

test('serbest aci: 1 hucrelik duvar duvar-koru kipinde 8-bagli kalir', () => {
  const grid = blank(80, 80);
  for (let x = 10; x < 60; x++) grid.data[40 * 80 + x] = OCCUPIED;
  const patch = extractPatch(grid, maskFromPolygon(80, 80, [[10, 40], [60, 40], [60, 41], [10, 41]]));
  for (const angle of [3, 7, 13, 29, 45]) {
    const copy = new Grid(80, 80, grid.data.slice());
    const recorder = new EditRecorder(copy);
    applyPatchTransform(recorder, patch, poseAbout([35, 40.5], 0, 0, (angle * Math.PI) / 180),
      { vacateValue: FREE, preserveWalls: true });
    const cells = occupied(copy);
    assert.ok(cells.length >= 45, `${angle} derece: ${cells.length} hucre`);
    assert.ok(isEightConnected(cells), `${angle} derece: duvar koptu`);
  }
});

test('iki nokta hizalama: kaymis duvar noktalari hedefe oturur', () => {
  // Kaynakta (10,10)-(10,40) dikey duvar; hedefte 3 derece egik ve (5, 2) kaymis olmasi istenir.
  const theta = (3 * Math.PI) / 180;
  const truth = poseAbout([10, 25], 5, 2, theta);
  const sources = [{ x: 10, y: 10 }, { x: 10, y: 40 }];
  const targets = sources.map((p) => applyTransform(truth, p.x, p.y));
  const { transform, rms } = fromPointPairs(sources, targets);
  assert.ok(rms < 1e-9);
  const grid = blank(80, 80);
  for (let y = 10; y <= 40; y++) grid.data[y * 80 + 10] = OCCUPIED;
  const patch = extractPatch(grid, maskFromPolygon(80, 80, [[10, 10], [11, 10], [11, 41], [10, 41]]));
  const cells = transformedCells(patch, transform, 80, 80, { preserveWalls: true });
  const x1 = applyTransform(transform, 10.5, 10.5).x;
  const found = [...cells.indices].map((index) => index % 80);
  assert.ok(Math.abs(Math.min(...found) - Math.floor(Math.min(x1, applyTransform(transform, 10.5, 41).x))) <= 1);
});

test('secimi doldurma / silme', () => {
  const grid = blank(6, 6);
  const mask = maskFromPolygon(6, 6, [[1, 1], [4, 1], [4, 3], [1, 3]]);
  const recorder = new EditRecorder(grid);
  fillMask(recorder, mask, OCCUPIED);
  assert.equal(occupied(grid).length, 6);
});

test('cevirme: parca kendi kutusunda aynalanir, iki kez cevirince eski hal', () => {
  const grid = blank(12, 6);
  grid.data[2 * 12 + 3] = OCCUPIED;
  grid.data[2 * 12 + 4] = OCCUPIED;
  grid.data[3 * 12 + 3] = UNKNOWN;
  const patch = extractPatch(grid, maskFromPolygon(12, 6, [[3, 2], [7, 2], [7, 4], [3, 4]]));
  const flippedH = flipPatch(patch, true, false);
  assert.deepEqual([flippedH.values[0], flippedH.values[3]], [patch.values[3], patch.values[0]]);
  assert.equal(flippedH.values[2], OCCUPIED, 'sol ust (3,2) -> sag ust yan');
  const flippedV = flipPatch(patch, false, true);
  assert.equal(flippedV.values[4], OCCUPIED);
  assert.deepEqual(Array.from(flipPatch(flippedH, true, false).values), Array.from(patch.values));
  assert.deepEqual([flippedH.x0, flippedH.y0, flippedH.width, flippedH.height], [patch.x0, patch.y0, patch.width, patch.height]);
});

test('cevirme + tasima: kaynak ORIJINAL maskeyle bosalir, hedefe cevrilmis parca yazilir', () => {
  const grid = blank(20, 8);
  for (let x = 2; x <= 4; x++) grid.data[3 * 20 + x] = OCCUPIED; // 3 uzun sol ucu belirgin
  grid.data[2 * 20 + 2] = OCCUPIED; // sol uste cikinti
  const patch = extractPatch(grid, maskFromPolygon(20, 8, [[2, 2], [5, 2], [5, 4], [2, 4]]));
  const flipped = flipPatch(patch, true, false);
  const recorder = new EditRecorder(grid);
  applyPatchTransform(recorder, flipped, poseAbout([3.5, 3], 10, 0, 0), { vacateValue: UNKNOWN, vacatePatch: patch });
  // Kaynak (2..4, 2..3) tamamen bosaldi; hedefte cikinti sag uste (x = 4 + 10) gecti.
  assert.deepEqual([2, 3, 4].map((x) => grid.get(x, 3)), [UNKNOWN, UNKNOWN, UNKNOWN]);
  assert.equal(grid.get(14, 2), OCCUPIED);
  assert.equal(grid.get(12, 2), FREE);
  assert.deepEqual([12, 13, 14].map((x) => grid.get(x, 3)), [OCCUPIED, OCCUPIED, OCCUPIED]);
});
