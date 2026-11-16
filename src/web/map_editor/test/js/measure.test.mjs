// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** measure: mesafe, cember, aci, alan, aciklik isini ve etiket metinleri. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { FREE, Grid, OCCUPIED } from '../../web/js/grid.mjs';
import {
  angleAtVertex, castRay, circleFromThreePoints, describeMeasurement, formatArea, formatLength,
  narrowestOpening, polygonAreaPerimeter, polylineLength, robotVerdict, segmentInfo,
} from '../../web/js/measure.mjs';

/** Iki sayinin yakin oldugunu denetler. */
function near(actual, expected, tolerance = 1e-9) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `${actual} != ${expected}`);
}

/** Bos izgara; kolay okunur duvarlar icin x ve y araliklarini doldurur. */
function corridor(width, height, wallRows) {
  const grid = new Grid(width, height, new Uint8Array(width * height).fill(FREE));
  for (const row of wallRows) {
    for (let x = 0; x < width; x++) grid.data[row * width + x] = OCCUPIED;
  }
  return grid;
}

test('mesafe, yon acisi ve cok parcali uzunluk', () => {
  const info = segmentInfo([0, 0], [3, 4]);
  near(info.length, 5);
  near(info.angleDeg, (Math.atan2(4, 3) * 180) / Math.PI);
  const { total, parts } = polylineLength([[0, 0], [3, 0], [3, 4]]);
  assert.equal(total, 7);
  assert.deepEqual(parts, [3, 4]);
});

test('uc noktadan cember: merkez ve yaricap, dogrusalsa null', () => {
  const circle = circleFromThreePoints([1, 0], [0, 1], [-1, 0]);
  near(circle.radius, 1);
  near(circle.center[0], 0);
  near(circle.center[1], 0);
  const shifted = circleFromThreePoints([6, 2], [4, 4], [2, 2]);
  near(shifted.radius, 2);
  assert.deepEqual(shifted.center.map((v) => Math.round(v * 1e9) / 1e9), [4, 2]);
  assert.equal(circleFromThreePoints([0, 0], [1, 1], [2, 2]), null);
});

test('ic aci ve alan', () => {
  near(angleAtVertex([0, 0], [1, 0], [0, 1]), 90);
  near(angleAtVertex([0, 0], [1, 0], [-1, 0]), 180);
  near(angleAtVertex([0, 0], [1, 0], [1, 1]), 45);
  assert.equal(angleAtVertex([0, 0], [0, 0], [1, 0]), null);
  const square = polygonAreaPerimeter([[0, 0], [2, 0], [2, 2], [0, 2]]);
  assert.deepEqual([square.area, square.perimeter], [4, 8]);
  assert.equal(polygonAreaPerimeter([[0, 2], [2, 2], [2, 0], [0, 0]]).area, 4, 'yon isaretsiz');
});

test('isin ilk dolu hucreyi bulur, sinirdan cikarsa null', () => {
  const grid = corridor(20, 20, [10]);
  const hit = castRay(grid, 5.5, 5.5, 0, 1, 20);
  near(hit.distance, 4.5, 0.11);
  assert.equal(castRay(grid, 5.5, 5.5, 1, 0, 20), null);
});

test('aciklik en dar zit yonlu cifti bulur ve robot yargisi verir', () => {
  // Iki yatay duvar arasinda 8 hucre (satir 4 ve 13): dikey acikliklar 8 hucre.
  const grid = corridor(30, 18, [4, 13]);
  const opening = narrowestOpening(grid, 15.5, 8.5, 20);
  assert.ok(opening);
  near(opening.widthCells, 8, 0.25);
  assert.equal(opening.angleDeg, 90);
  const profile = { can_reach: true, robot_min_width_m: 0.7, circumscribed_radius_m: 0.495 };
  assert.equal(robotVerdict(0.5, profile), 'robot geçemez');
  assert.equal(robotVerdict(0.8, profile), 'robot geçer, dönemez');
  assert.equal(robotVerdict(1.2, profile), 'robot geçer ve dönebilir');
  assert.equal(robotVerdict(0.8, { can_reach: false }), null);
  assert.equal(narrowestOpening(corridor(10, 10, []), 5, 5, 20), null);
});

test('etiket metinleri', () => {
  assert.equal(formatLength(0.05), '5.0 cm');
  assert.equal(formatLength(0.42), '42 cm');
  assert.equal(formatLength(2), '2.00 m');
  assert.equal(formatArea(0.02), '200 cm²');
  assert.equal(formatArea(3.5), '3.50 m²');
  const distance = describeMeasurement({ kind: 'distance', points: [[0, 0], [3, 4]] });
  assert.equal(distance[0], '5.00 m');
  assert.equal(describeMeasurement({ kind: 'angle', points: [[1, 0], [0, 0], [0, 1]] })[0], '90.0°');
  assert.match(describeMeasurement({ kind: 'circle', points: [[1, 0], [0, 1], [-1, 0]] })[0], /^r 1\.00 m$/);
  assert.equal(describeMeasurement({ kind: 'circle', points: [[0, 0], [1, 1], [2, 2]] })[0], 'noktalar doğrusal');
  const profile = { can_reach: true, robot_min_width_m: 0.7, circumscribed_radius_m: 0.495 };
  assert.deepEqual(describeMeasurement({ kind: 'clearance', points: [[0, 0], [0, 0.5]] }, profile),
    ['50 cm', 'robot geçemez']);
});

test('yazilan uzunluk ve olcu ayristirma, belirli uzaklikta nokta', async () => {
  const { parseLengthInput, parseSizeInput, pointAtDistance } = await import('../../web/js/measure.mjs');
  assert.equal(parseLengthInput('1,25'), 1.25);
  assert.equal(parseLengthInput('0'), null);
  assert.equal(parseLengthInput('abc'), null);
  assert.deepEqual(parseSizeInput('1.2x0.8'), { a: 1.2, b: 0.8 });
  assert.deepEqual(parseSizeInput('2'), { a: 2, b: 2 });
  assert.deepEqual(parseSizeInput('3×1,5'), { a: 3, b: 1.5 });
  assert.equal(parseSizeInput('1x2x3'), null);
  assert.equal(parseSizeInput('x'), null);
  assert.deepEqual(pointAtDistance([1, 1], [4, 5], 10), [7, 9]);
  assert.deepEqual(pointAtDistance([1, 1], null, 2), [3, 1]);
  assert.deepEqual(pointAtDistance([1, 1], [1, 1], 2), [3, 1]);
});
