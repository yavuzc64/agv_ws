// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** align: chamfer ince ayar ve harita farki. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { DIFF, diffGrids, refineAlignment } from '../../web/js/align.mjs';
import { EditRecorder, FREE, Grid, OCCUPIED } from '../../web/js/grid.mjs';
import { applyPatchTransform, extractPatch, maskFromPolygon, poseAbout } from '../../web/js/selection.mjs';
import { applyTransform, cellTransformFromWorld, worldTransformFromCell, IDENTITY } from '../../web/js/transform2d.mjs';

/** Dis duvar dikdortgeni ve icinde bir bolme duvari olan 160x120 harita. */
function building() {
  const grid = new Grid(160, 120, new Uint8Array(160 * 120).fill(FREE));
  const wall = (x0, y0, x1, y1) => {
    for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) grid.data[y * 160 + x] = OCCUPIED;
  };
  wall(30, 20, 130, 21);
  wall(30, 98, 130, 99);
  wall(30, 20, 31, 99);
  wall(129, 20, 130, 99);
  wall(80, 20, 81, 60);
  return grid;
}

/** Haritayi donusturulmus haline getirir (yeni bos izgaraya yazar). */
function moved(source, transform) {
  const target = new Grid(source.width, source.height, new Uint8Array(source.data.length).fill(FREE));
  const patch = extractPatch(source, maskFromPolygon(source.width, source.height,
    [[0, 0], [source.width, 0], [source.width, source.height], [0, source.height]]));
  const recorder = new EditRecorder(target);
  applyPatchTransform(recorder, patch, transform, { vacateValue: null, preserveWalls: true });
  return target;
}

test('ince ayar: kaymis ve hafif egik harita dis duvarlara oturur', () => {
  const active = building();
  // Referans = aktif haritanin 2 derece dondurulmus ve (5, -3) kaydirilmis hali: dogru donusum bunun tersi.
  const shift = poseAbout([80, 60], 5, -3, (2 * Math.PI) / 180);
  const reference = moved(active, shift);
  const result = refineAlignment(active, reference, IDENTITY);
  assert.ok(result.costAfter < result.costBefore);
  // Referans hucresi p'nin aktifteki karsiligi, shift'in tersi olmalidir.
  const probe = [40.5, 30.5];
  const forward = applyTransform(shift, probe[0], probe[1]);
  const back = applyTransform(result.transform, forward.x, forward.y);
  assert.ok(Math.hypot(back.x - probe[0], back.y - probe[1]) < 1.0, `${back.x},${back.y}`);
  assert.ok(Math.abs(Math.atan2(Math.sin(result.transform.theta + shift.theta), Math.cos(result.transform.theta + shift.theta))) < (0.5 * Math.PI) / 180);
  assert.ok(result.inlierRatio > 0.9 && result.rmsCells < 1);
});

test('ince ayar: asansor odasi gibi fark varken dis duvarlari bozmaz', () => {
  const active = building();
  const reference = moved(active, poseAbout([80, 60], 3, 2, 0));
  // Referansa aktifte olmayan bir oda eklenir (aykiri ornekler).
  for (let y = 40; y < 56; y++) for (let x = 100; x < 116; x++) reference.data[y * 160 + x] = OCCUPIED;
  const result = refineAlignment(active, reference, IDENTITY);
  const back = applyTransform(result.transform, 40.5 + 3, 30.5 + 2);
  assert.ok(Math.hypot(back.x - 40.5, back.y - 30.5) < 1.0);
});

test('bos haritada ince ayar null', () => {
  const empty = new Grid(10, 10, new Uint8Array(100).fill(FREE));
  assert.equal(refineAlignment(building(), empty, IDENTITY), null);
});

test('fark: ayni harita fark uretmez, eksik duvar iki yonde isaretlenir', () => {
  const active = building();
  const same = diffGrids(active, building(), IDENTITY);
  assert.ok(same.every((v) => v === DIFF.NONE || v === DIFF.BOTH));
  const other = building();
  for (let y = 70; y < 80; y++) other.data[y * 160 + 50] = OCCUPIED;
  const diff = diffGrids(active, other, IDENTITY);
  assert.equal(diff.filter((v) => v === DIFF.REF_ONLY).length, 10);
  assert.equal(diff.filter((v) => v === DIFF.ACTIVE_ONLY).length, 0);
});

test('dunya <-> hucre donusumu gidis donus ayni', () => {
  const metaA = { resolution: 0.05, origin: [-10, -10, 0] };
  const metaB = { resolution: 0.05, origin: [-12, -8, 0] };
  const world = { tx: 0.4, ty: -0.3, theta: 0.07 };
  const cell = cellTransformFromWorld(world, metaA, 400, metaB, 300);
  const back = worldTransformFromCell(cell, metaA, 400, metaB, 300);
  assert.ok(Math.abs(back.tx - world.tx) < 1e-9 && Math.abs(back.ty - world.ty) < 1e-9 && Math.abs(back.theta - world.theta) < 1e-9);
});
