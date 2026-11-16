// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** transform2d: rijit donusum, nokta ciftlerinden hizalama, CSS matrisi ve hucre/dunya. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  applyTransform, cellToWorldPoint, cellTransformFromWorld, composeTransforms, fromPointPairs,
  IDENTITY, invertTransform, isIdentity, multiplyCssMatrices, toCssMatrix, worldToCellPoint,
} from '../../web/js/transform2d.mjs';

/** Iki sayinin yakin oldugunu denetler. */
function near(actual, expected, tolerance = 1e-9) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `${actual} != ${expected}`);
}

test('bilesim ve ters donusum ozdese gider', () => {
  const a = { tx: 3, ty: -2, theta: 0.7 };
  const b = { tx: -1, ty: 5, theta: -1.2 };
  const both = composeTransforms(a, b);
  const point = applyTransform(both, 2, 4);
  const stepwise = applyTransform(a, ...Object.values(applyTransform(b, 2, 4)));
  near(point.x, stepwise.x);
  near(point.y, stepwise.y);
  assert.ok(isIdentity(composeTransforms(a, invertTransform(a)), 1e-9));
  assert.ok(isIdentity(IDENTITY));
});

test('nokta ciftlerinden bilinen donusum geri bulunur', () => {
  const truth = { tx: 12.5, ty: -4, theta: 0.05 };
  const sources = [{ x: 0, y: 0 }, { x: 10, y: 0 }, { x: 3, y: 8 }, { x: -6, y: 2 }];
  const targets = sources.map((p) => applyTransform(truth, p.x, p.y));
  const { transform, rms } = fromPointPairs(sources, targets);
  near(transform.theta, truth.theta);
  near(transform.tx, truth.tx);
  near(transform.ty, truth.ty);
  near(rms, 0);
});

test('gurultulu ciftlerde rms sifirdan buyuk, iki cift yeterli', () => {
  const noisy = fromPointPairs([{ x: 0, y: 0 }, { x: 10, y: 0 }], [{ x: 1, y: 1 }, { x: 11, y: 1.2 }]);
  assert.ok(noisy.rms > 0);
  assert.throws(() => fromPointPairs([{ x: 0, y: 0 }], [{ x: 1, y: 1 }]));
  assert.throws(() => fromPointPairs([{ x: 1, y: 1 }, { x: 1, y: 1 }], [{ x: 0, y: 0 }, { x: 0, y: 0 }]));
});

test('CSS matrisi carpimi uygulama sirasini korur', () => {
  const camera = [2, 0, 0, 2, 10, 20];
  const pose = { tx: 1, ty: 1, theta: Math.PI / 2 };
  const matrix = multiplyCssMatrices(camera, toCssMatrix(pose));
  const [a, b, c, d, e, f] = matrix;
  const point = { x: 3, y: 0 };
  const local = applyTransform(pose, point.x, point.y);
  near(a * point.x + c * point.y + e, camera[0] * local.x + camera[4]);
  near(b * point.x + d * point.y + f, camera[3] * local.y + camera[5]);
  assert.deepEqual(multiplyCssMatrices(camera, toCssMatrix(IDENTITY)), camera);
});

test('hucre ve dunya donusumleri birbirinin tersidir, y yukari bakar', () => {
  const meta = { resolution: 0.05, origin: [-14.76, -15.225, 0] };
  const world = cellToWorldPoint(meta, 756, 100, 756);
  near(world.x, -14.76 + 5);
  near(world.y, -15.225);
  const back = worldToCellPoint(meta, 756, world.x, world.y);
  near(back.x, 100);
  near(back.y, 756);
});

test('dunya donusumu hucre donusumune cevrilir (isaret yansima ile tersine doner)', () => {
  const metaA = { resolution: 0.05, origin: [-10, -10, 0] };
  const metaB = { resolution: 0.05, origin: [-12, -8, 0] };
  const world = { tx: 0.5, ty: -0.25, theta: 0.1 };
  const cell = cellTransformFromWorld(world, metaA, 400, metaB, 300);
  near(cell.theta, -0.1);
  const pointB = { x: 120, y: 80 };
  const viaCells = applyTransform(cell, pointB.x, pointB.y);
  const worldB = cellToWorldPoint(metaB, 300, pointB.x, pointB.y);
  const moved = applyTransform(world, worldB.x, worldB.y);
  const expected = worldToCellPoint(metaA, 400, moved.x, moved.y);
  near(viaCells.x, expected.x, 1e-6);
  near(viaCells.y, expected.y, 1e-6);
  assert.equal(cellTransformFromWorld(world, metaA, 400, { ...metaB, resolution: 0.1 }, 300), null);
});
