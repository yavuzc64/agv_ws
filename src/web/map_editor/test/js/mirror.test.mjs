// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** mirror: iki haritaya birlikte yazan kaydedici. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { EditRecorder, FREE, Grid, OCCUPIED } from '../../web/js/grid.mjs';
import { MirrorRecorder } from '../../web/js/mirror.mjs';
import { drawLine } from '../../web/js/raster.mjs';

/** Bos izgara. */
const blank = (w, h) => new Grid(w, h, new Uint8Array(w * h).fill(FREE));

test('tamsayi oteleme: ayni sekil referansta kaymis konumda birebir olusur', () => {
  const active = blank(30, 30);
  const reference = blank(30, 30);
  const recorder = new MirrorRecorder(new EditRecorder(active), new EditRecorder(reference), { tx: 3, ty: -2, theta: 0 }, {});
  drawLine(recorder, 5, 10, 20, 10, 1, OCCUPIED);
  const a = recorder.finish({ tool: 'line' });
  const b = recorder.finishSecondary({ tool: 'line' });
  assert.equal(a.indices.length, 16);
  assert.equal(b.indices.length, 16);
  for (let x = 5; x <= 20; x++) {
    assert.equal(active.get(x, 10), OCCUPIED);
    assert.equal(reference.get(x + 3, 8), OCCUPIED);
  }
  assert.equal(b.operation.mirrored_from, 'line');
});

test('egik hizalama: referansta bosluk kalmaz (8-bagli dolu cizgi)', () => {
  const active = blank(60, 60);
  const reference = blank(60, 60);
  const theta = (7 * Math.PI) / 180;
  const recorder = new MirrorRecorder(new EditRecorder(active), new EditRecorder(reference), { tx: 4, ty: 1, theta }, {});
  drawLine(recorder, 5, 30, 50, 30, 1, OCCUPIED);
  recorder.finishSecondary({ tool: 'line' });
  const cells = [];
  for (let y = 0; y < 60; y++) for (let x = 0; x < 60; x++) if (reference.get(x, y) === OCCUPIED) cells.push(x);
  assert.ok(cells.length >= 45);
  const columns = new Set(cells);
  const min = Math.min(...columns);
  const max = Math.max(...columns);
  for (let x = min; x <= max; x++) assert.ok(columns.has(x), `sutun ${x} bos`);
});

test('geri alma iki girdiyle ayri ayri baslangica doner', () => {
  const active = blank(10, 10);
  const reference = blank(10, 10);
  const recorder = new MirrorRecorder(new EditRecorder(active), new EditRecorder(reference), { tx: 0, ty: 0, theta: 0 }, {});
  recorder.set(2, 2, OCCUPIED);
  const a = recorder.finish({});
  const b = recorder.finishSecondary({});
  for (let k = 0; k < a.indices.length; k++) active.data[a.indices[k]] = a.oldValues[k];
  for (let k = 0; k < b.indices.length; k++) reference.data[b.indices[k]] = b.oldValues[k];
  assert.equal(active.get(2, 2), FREE);
  assert.equal(reference.get(2, 2), FREE);
});
