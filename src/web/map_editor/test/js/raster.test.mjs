// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Izgara, raster algoritmalari ve gecmis icin Node birim testleri (node --test). */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { EditRecorder, FREE, Grid, OCCUPIED, UNKNOWN } from '../../web/js/grid.mjs';
import { History } from '../../web/js/history.mjs';
import {
  discOffsets, drawLine, fillPolygon, fillPolygonContinuous, fillRect, floodFill, lineCells, snapToAngle, strokeRect,
} from '../../web/js/raster.mjs';

/** Izgaradaki belirli degerdeki hucre sayisini verir. */
function count(grid, value) {
  return grid.data.filter((v) => v === value).length;
}

test('Bresenham cizgisi uclari ve ara hucreleri kapsar', () => {
  assert.deepEqual(lineCells(0, 0, 3, 0), [[0, 0], [1, 0], [2, 0], [3, 0]]);
  assert.deepEqual(lineCells(0, 0, 2, 2), [[0, 0], [1, 1], [2, 2]]);
  assert.equal(lineCells(5, 1, 0, 3).length, 6);
});

test('firca izi capa gore buyur', () => {
  assert.equal(discOffsets(1).length, 1);
  assert.equal(discOffsets(3).length, 9);
  assert.ok(discOffsets(7).length > 30);
});

test('cizim yalnizca secilen degeri yazar, kenar yumusatmasi yok', () => {
  const grid = new Grid(20, 20);
  const recorder = new EditRecorder(grid);
  drawLine(recorder, 1, 1, 18, 13, 3, OCCUPIED);
  assert.deepEqual(new Set(grid.data), new Set([OCCUPIED, UNKNOWN]));
});

test('izgara disina cizim sessizce kirpilir', () => {
  const grid = new Grid(5, 5);
  const recorder = new EditRecorder(grid);
  drawLine(recorder, -10, 2, 20, 2, 1, FREE);
  assert.equal(count(grid, FREE), 5);
});

test('dikdortgen dolgu ve cerceve dogru hucre sayisini verir', () => {
  const grid = new Grid(10, 10);
  fillRect(new EditRecorder(grid), 2, 2, 5, 4, OCCUPIED);
  assert.equal(count(grid, OCCUPIED), 4 * 3);
  const outline = new Grid(10, 10);
  strokeRect(new EditRecorder(outline), 0, 0, 4, 4, 1, OCCUPIED);
  assert.equal(count(outline, OCCUPIED), 16);
});

test('cokgen dolgusu kenarlar dahil ici doldurur', () => {
  const grid = new Grid(10, 10);
  fillPolygon(new EditRecorder(grid), [[1, 1], [6, 1], [6, 4], [1, 4]], FREE);
  assert.equal(count(grid, FREE), 6 * 4);
  const triangle = new Grid(20, 20);
  fillPolygon(new EditRecorder(triangle), [[0, 0], [10, 0], [0, 10]], FREE);
  assert.equal(triangle.get(2, 2), FREE);
  assert.equal(triangle.get(9, 9), UNKNOWN);
});

test('kova bitisik bolgeyi doldurur, duvarda durur', () => {
  const grid = new Grid(10, 5, new Uint8Array(50).fill(FREE));
  const wall = new EditRecorder(grid);
  drawLine(wall, 4, 0, 4, 4, 1, OCCUPIED);
  floodFill(new EditRecorder(grid), 0, 0, UNKNOWN);
  assert.equal(count(grid, UNKNOWN), 4 * 5);
  assert.equal(grid.get(7, 2), FREE);
});

test('kayit, ayni hucre tekrar yazilsa da ilk eski degeri tutar', () => {
  const grid = new Grid(3, 3);
  const recorder = new EditRecorder(grid);
  recorder.set(1, 1, FREE);
  recorder.set(1, 1, OCCUPIED);
  const entry = recorder.finish({ tool: 'test' });
  assert.deepEqual([...entry.oldValues], [UNKNOWN]);
  assert.deepEqual([...entry.newValues], [OCCUPIED]);
  assert.equal(new EditRecorder(grid).finish({}), null);
});

test('geri al / yinele ve kirli durum takibi', () => {
  const grid = new Grid(4, 4);
  const history = new History();
  history.markSaved();
  const recorder = new EditRecorder(grid);
  fillRect(recorder, 0, 0, 1, 1, OCCUPIED);
  history.push(recorder.finish({ tool: 'rect' }));
  assert.ok(history.isDirty());
  assert.deepEqual(history.undo(grid).bounds, { x0: 0, y0: 0, x1: 1, y1: 1 });
  assert.equal(count(grid, UNKNOWN), 16);
  assert.ok(!history.isDirty());
  history.redo(grid);
  assert.equal(count(grid, OCCUPIED), 4);
  history.markSaved();
  assert.ok(!history.isDirty());
  assert.deepEqual(history.operations(), { complete: true, operations: [{ tool: 'rect' }] });
});

test('gecmis siniri asilinca eski islemler atilir ve liste eksik isaretlenir', () => {
  const grid = new Grid(4, 1);
  const history = new History(2);
  for (let x = 0; x < 3; x++) {
    const recorder = new EditRecorder(grid);
    recorder.set(x, 0, FREE);
    history.push(recorder.finish({ x }));
  }
  assert.equal(history.operations().operations.length, 2);
  assert.equal(history.operations().complete, false);
});

test('45 derece yaslama', () => {
  assert.deepEqual(snapToAngle(0, 0, 10, 1), [10, 0]);
  assert.deepEqual(snapToAngle(0, 0, 9, 8), [9, 9]);
});

test('dondurulmus dikdortgen dolgusu alanini korur', () => {
  // 20 x 10 hucrelik dikdortgen 30 derece dondurulur; merkez testiyle doldurulan hucre
  // sayisi alana (200) yakin olmali.
  const grid = new Grid(80, 80);
  const angle = Math.PI / 6;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const corners = [[0, 0], [20, 0], [20, 10], [0, 10]]
    .map(([x, y]) => [40 + c * x - s * y, 20 + s * x + c * y]);
  fillPolygonContinuous(new EditRecorder(grid), corners, OCCUPIED);
  const filled = count(grid, OCCUPIED);
  assert.ok(filled > 185 && filled < 215, `dolu hucre ${filled}`);
});

test('elips: alan ~ pi*a*b, halka kalinligi, donuk gorunumde eksenler doner', async () => {
  const { fillEllipse } = await import('../../web/js/raster.mjs');
  const grid = new Grid(120, 120, new Uint8Array(14400).fill(FREE));
  let recorder = new EditRecorder(grid);
  fillEllipse(recorder, 60, 60, 30, 15, 0, OCCUPIED);
  const area = count(grid, OCCUPIED);
  assert.ok(Math.abs(area - Math.PI * 30 * 15) / (Math.PI * 30 * 15) < 0.02, String(area));
  assert.equal(grid.get(60, 60), OCCUPIED);
  assert.equal(grid.get(60 + 31, 60), FREE);
  assert.equal(grid.get(60, 60 + 16), FREE);
  const ring = new Grid(120, 120, new Uint8Array(14400).fill(FREE));
  fillEllipse(new EditRecorder(ring), 60, 60, 30, 30, 0, OCCUPIED, 3);
  assert.equal(ring.get(60, 60), FREE);
  assert.equal(ring.get(60 + 29, 60), OCCUPIED);
  assert.ok(count(ring, OCCUPIED) < Math.PI * 30 * 30 * 0.4);
  // 90 derece donuk gorunum: ekranda yatay olan uzun eksen hucrede dikey olur.
  const turned = new Grid(120, 120, new Uint8Array(14400).fill(FREE));
  fillEllipse(new EditRecorder(turned), 60, 60, 30, 15, Math.PI / 2, OCCUPIED);
  assert.equal(turned.get(60, 60 + 28), OCCUPIED);
  assert.equal(turned.get(60 + 28, 60), FREE);
});
