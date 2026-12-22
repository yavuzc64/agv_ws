// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** snap: hucre merkezi/kosesi, dolu hucre kenari ve aci kilidi. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { FREE, Grid, OCCUPIED } from '../../web/js/grid.mjs';
import { lockAngle, snapPoint, snapToCellCenter, snapToCellCorner, snapToOccupiedEdge } from '../../web/js/snap.mjs';

/** Tek dolu hucresi (5, 5) olan 12x12 bos izgara. */
function gridWithWall() {
  const grid = new Grid(12, 12, new Uint8Array(144).fill(FREE));
  grid.data[5 * 12 + 5] = OCCUPIED;
  return grid;
}

test('merkez ve kose yakalama', () => {
  assert.deepEqual(snapToCellCenter({ x: 3.2, y: 4.9 }), { x: 3.5, y: 4.5, kind: 'center' });
  assert.deepEqual(snapToCellCorner({ x: 3.2, y: 4.6 }), { x: 3, y: 5, kind: 'corner' });
});

test('dolu hucre kenarina yakalar, yaricap disinda null', () => {
  const grid = gridWithWall();
  const edge = snapToOccupiedEdge(grid, { x: 4.6, y: 5.4 }, 2);
  assert.deepEqual([edge.x, edge.y, edge.kind], [5, 5.4, 'edge']);
  assert.equal(snapToOccupiedEdge(grid, { x: 9.5, y: 9.5 }, 2), null);
});

test('dolu hucrenin icindeki nokta en yakin kenara cikar', () => {
  const edge = snapToOccupiedEdge(gridWithWall(), { x: 5.9, y: 5.5 }, 2);
  assert.deepEqual([edge.x, edge.y], [6, 5.5]);
});

test('auto kip: kenar yoksa hucre merkezi, none aynen birakir', () => {
  const grid = gridWithWall();
  assert.equal(snapPoint(grid, { x: 9.2, y: 9.2 }).kind, 'center');
  assert.equal(snapPoint(grid, { x: 4.6, y: 5.4 }).kind, 'edge');
  assert.deepEqual(snapPoint(grid, { x: 9.2, y: 9.2 }, { mode: 'none' }), { x: 9.2, y: 9.2, kind: 'free' });
});

test('aci kilidi gorunum donukken ekran eksenine gore calisir', () => {
  const step = Math.PI / 4;
  const flat = lockAngle({ x: 0, y: 0 }, { x: 10, y: 1 }, step);
  assert.ok(Math.abs(flat.y) < 1e-9 && Math.abs(flat.x - Math.hypot(10, 1)) < 1e-9);
  // Gorunum 30 derece donukken, ekranda yataya yakin cizgi ekranda yatay olur.
  const rotation = (30 * Math.PI) / 180;
  const end = { x: 10 * Math.cos(-rotation), y: 10 * Math.sin(-rotation) + 0.3 };
  const locked = lockAngle({ x: 0, y: 0 }, end, step, rotation);
  const onScreen = { x: Math.cos(rotation) * locked.x - Math.sin(rotation) * locked.y,
    y: Math.sin(rotation) * locked.x + Math.cos(rotation) * locked.y };
  assert.ok(Math.abs(onScreen.y) < 1e-9);
});
