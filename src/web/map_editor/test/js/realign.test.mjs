// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Hizalamayi kalici uygulama icin Node birim testleri (node --test). */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { FREE, Grid, OCCUPIED, UNKNOWN } from '../../web/js/grid.mjs';
import { realignGrid, realignWaypoints, realignZones } from '../../web/js/realign.mjs';
import { applyTransform, cellToWorldPoint } from '../../web/js/transform2d.mjs';
import { createWaypoint, emptyWaypoints, waypointPose } from '../../web/js/waypoints.mjs';

const activeMeta = { resolution: 1, origin: [0, 0, 0] };
const refMeta = { resolution: 1, origin: [10, 20, 0] };

/** Tek dolu hucreli 4x2 referans izgarasi: dolu hucre (x, y). */
function refGrid(x, y) {
  const grid = new Grid(4, 2, new Uint8Array(8).fill(FREE));
  grid.data[y * 4 + x] = OCCUPIED;
  return grid;
}

test('saf oteleme pikselleri aynen birakir, origin kayar', () => {
  const grid = refGrid(1, 0);
  const result = realignGrid(grid, refMeta, { tx: 1.5, ty: -2, theta: 0 }, activeMeta, 10);
  assert.deepEqual([...result.data], [...grid.data]);
  assert.deepEqual(result.origin, [11.5, 18]);
  assert.equal(result.rotated, false);
});

test('90 derece donuste dolu hucre dunyada W ile eslesir', () => {
  const world = { tx: 3, ty: 1, theta: Math.PI / 2 };
  const grid = refGrid(2, 0);
  const result = realignGrid(grid, refMeta, world, activeMeta, 10);
  assert.equal(result.rotated, true);
  assert.equal(result.width * result.height, 8);
  const occupied = [];
  result.data.forEach((v, i) => { if (v === OCCUPIED) occupied.push(i); });
  assert.equal(occupied.length, 1);
  const cx = occupied[0] % result.width;
  const cy = Math.floor(occupied[0] / result.width);
  const newMeta = { resolution: 1, origin: [...result.origin, 0] };
  const got = cellToWorldPoint(newMeta, result.height, cx + 0.5, cy + 0.5);
  const refCenter = cellToWorldPoint(refMeta, 2, 2.5, 0.5);
  const expected = applyTransform(world, refCenter.x, refCenter.y);
  assert.ok(Math.hypot(got.x - expected.x, got.y - expected.y) < 1e-9, `${got.x},${got.y} vs ${expected.x},${expected.y}`);
  assert.ok(result.data.every((v) => v === OCCUPIED || v === FREE || v === UNKNOWN));
});

test('eğik donuste 1 hucrelik duvar kopmaz', () => {
  const grid = new Grid(40, 5, new Uint8Array(200).fill(FREE));
  for (let x = 0; x < 40; x++) grid.data[2 * 40 + x] = OCCUPIED;
  const result = realignGrid(grid, refMeta, { tx: 0, ty: 0, theta: 0.12 }, activeMeta, 100);
  const walls = [];
  result.data.forEach((v, i) => { if (v === OCCUPIED) walls.push([i % result.width, Math.floor(i / result.width)]); });
  walls.sort((a, b) => a[0] - b[0]);
  for (let k = 1; k < walls.length; k++) {
    assert.ok(Math.abs(walls[k][0] - walls[k - 1][0]) <= 1 || Math.abs(walls[k][1] - walls[k - 1][1]) <= 1);
  }
  assert.ok(walls.length >= 40);
});

test('cozunurluk farkliysa donme reddedilir', () => {
  assert.throws(() => realignGrid(refGrid(0, 0), { resolution: 0.5, origin: [0, 0, 0] },
    { tx: 0, ty: 0, theta: 0.3 }, activeMeta, 10), /çözünürlüğü/);
});

test('bolge ve nokta W ile tasinir, yon aciya gore doner', () => {
  const world = { tx: 1, ty: 2, theta: Math.PI / 2 };
  const zones = { version: 1, frame: 'map', layers: [{ id: 'k', zones: [{ id: 'z', polygon: [[1, 0], [0, 1], [0, 0]] }] }] };
  const moved = realignZones(zones, world);
  assert.deepEqual(moved.layers[0].zones[0].polygon, [[1, 3], [0, 2], [1, 2]]);
  assert.deepEqual(zones.layers[0].zones[0].polygon[0], [1, 0]);
  const document = emptyWaypoints();
  document.waypoints.push(createWaypoint({ id: 'a', x: 1, y: 0, yaw: 0 }));
  const pose = waypointPose(realignWaypoints(document, world).waypoints[0]);
  assert.ok(Math.abs(pose.x - 1) < 1e-9 && Math.abs(pose.y - 3) < 1e-9);
  assert.ok(Math.abs(pose.yaw - Math.PI / 2) < 1e-9);
});
