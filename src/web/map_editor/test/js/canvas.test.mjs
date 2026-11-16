// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** canvas: kirpma/genisletme hesaplari ve dunya koordinati korunumu. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { checkCanvasRect, clampRectToGrid, croppedMeta, expandedRect, innerAreaRect, knownAreaRect, resizeGrid } from '../../web/js/canvas.mjs';
import { labelsFromPixels } from '../../web/js/filters/labels.mjs';
import { FREE, Grid, OCCUPIED, UNKNOWN } from '../../web/js/grid.mjs';
import { cellToWorldPoint } from '../../web/js/transform2d.mjs';

/** 10x8 bilinmeyen izgara; icinde (3..6, 2..4) bos ve (4,3) dolu. */
function sample() {
  const grid = new Grid(10, 8, new Uint8Array(80).fill(UNKNOWN));
  for (let y = 2; y <= 4; y++) for (let x = 3; x <= 6; x++) grid.data[y * 10 + x] = FREE;
  grid.data[3 * 10 + 4] = OCCUPIED;
  return grid;
}

test('kirpma: hucre icerigi tasinir, dunya koordinati ayni kalir', () => {
  const grid = sample();
  const meta = { resolution: 0.05, origin: [-1, -2, 0], mode: 'trinary' };
  const rect = { x0: 3, y0: 2, width: 4, height: 3 };
  const cropped = resizeGrid(grid, rect);
  const newMeta = croppedMeta(meta, grid.height, rect);
  assert.equal(cropped.get(1, 1), OCCUPIED);
  const before = cellToWorldPoint(meta, grid.height, 4, 3);
  const after = cellToWorldPoint(newMeta, cropped.height, 1, 1);
  assert.ok(Math.abs(before.x - after.x) < 1e-9 && Math.abs(before.y - after.y) < 1e-9);
  assert.equal(newMeta.resolution, 0.05);
});

test('genisletme: eski hucreler dunyada ayni yerde, yeni kenar bilinmeyen', () => {
  const grid = sample();
  const meta = { resolution: 0.05, origin: [-1, -2, 0] };
  const rect = expandedRect(grid, 5);
  const big = resizeGrid(grid, rect);
  assert.equal(big.width, 20);
  assert.equal(big.get(0, 0), UNKNOWN);
  assert.equal(big.get(9, 8), OCCUPIED);
  const newMeta = croppedMeta(meta, grid.height, rect);
  const a = cellToWorldPoint(meta, grid.height, 4, 3);
  const b = cellToWorldPoint(newMeta, big.height, 9, 8);
  assert.ok(Math.abs(a.x - b.x) < 1e-9 && Math.abs(a.y - b.y) < 1e-9);
});

test('bilinen alan sinir kutusu ve pay', () => {
  assert.deepEqual(knownAreaRect(sample(), 1), { x0: 2, y0: 1, width: 6, height: 5 });
  assert.equal(knownAreaRect(new Grid(3, 3, new Uint8Array(9).fill(UNKNOWN)), 1), null);
});

test('tuval denetimi', () => {
  assert.equal(checkCanvasRect({ x0: 0, y0: 0, width: 4, height: 4 }), null);
  assert.ok(checkCanvasRect({ x0: 0, y0: 0, width: 0, height: 4 }));
  assert.ok(checkCanvasRect({ x0: 0.5, y0: 0, width: 4, height: 4 }));
  assert.ok(checkCanvasRect({ x0: 0, y0: 0, width: 5000, height: 5000 }));
});

test('ic alan kirpma: sizinti dis alani degil, kapali ic alani kapsar; tohum secer', () => {
  const width = 60;
  const height = 40;
  const grid = new Grid(width, height, new Uint8Array(width * height).fill(UNKNOWN));
  const put = (x0, y0, x1, y1, v) => { for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) grid.data[y * width + x] = v; };
  put(10, 10, 39, 29, OCCUPIED);
  put(11, 11, 38, 28, FREE); // buyuk ic alan (28x18)
  put(45, 5, 49, 8, FREE); // dista kucuk sahte bos alan
  const meta = { resolution: 0.05, occupied_thresh: 0.65, free_thresh: 0.196 };
  const labels = labelsFromPixels(grid.data, meta);
  const rect = innerAreaRect(labels, width, height, [], 2);
  assert.deepEqual(rect, { x0: 8, y0: 8, width: 28 + 6, height: 18 + 6 });
  const seeded = innerAreaRect(labels, width, height, [6 * width + 46], 0);
  assert.deepEqual(seeded, { x0: 44, y0: 4, width: 7, height: 6 });
  assert.equal(innerAreaRect(labelsFromPixels(new Uint8Array(width * height).fill(205), meta), width, height, [], 2), null);
});

test('kirpma dikdortgeni harita sinirina kirpilir', () => {
  const grid = new Grid(10, 8, new Uint8Array(80).fill(UNKNOWN));
  assert.deepEqual(clampRectToGrid({ x0: -3, y0: 2, width: 20, height: 4 }, grid), { x0: 0, y0: 2, width: 10, height: 4 });
  assert.deepEqual(clampRectToGrid({ x0: 4, y0: 1, width: 3, height: 3 }, grid), { x0: 4, y0: 1, width: 3, height: 3 });
  assert.equal(clampRectToGrid({ x0: 20, y0: 0, width: 3, height: 3 }, grid), null);
});
