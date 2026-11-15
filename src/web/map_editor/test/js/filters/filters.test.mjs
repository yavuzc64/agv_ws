// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** F2-F5 filtre adaylari icin Node birim testleri (sentetik haritalar, spesifikasyon 7.1). */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { applyToLabels } from '../../../web/js/filters/candidates.mjs';
import { labelComponents } from '../../../web/js/filters/components.mjs';
import { planVirtualWall } from '../../../web/js/filters/gaps.mjs';
import {
  labelsFromPixels, L_FREE, L_OCC, L_UNK,
} from '../../../web/js/filters/labels.mjs';
import { runStep } from '../../../web/js/filters/steps.mjs';
import {
  FREE_PIXEL, fillRect, makeMap, META, OCC_PIXEL, room, squareProfile, UNK_PIXEL,
} from './helpers.mjs';

/** Haritanin etiketlerini ve ortak girdi alanlarini verir. */
function inputOf(map, extra = {}) {
  return {
    labels: labelsFromPixels(map.pixels, META),
    width: map.width,
    height: map.height,
    resolution: META.resolution,
    params: {},
    ...extra,
  };
}

/** Hucre (x, y) indeksi. */
const at = (map, x, y) => y * map.width + x;

test('F2: masa ayaklari korunur, tekil noktalar secili gelir, duvara dokunulmaz', () => {
  const map = makeMap(140, 100);
  room(map, 2, 2, 137, 97);
  const legs = [[60, 40], [76, 40], [60, 56], [76, 56]];
  const strays = [[110, 20], [20, 80], [115, 85]];
  for (const [x, y] of [...legs, ...strays]) {
    map.pixels[at(map, x, y)] = OCC_PIXEL;
  }
  const input = inputOf(map);
  const { candidates } = runStep('f2', input);
  const byCategory = (name) => candidates.filter((c) => c.category === name);
  assert.equal(byCategory('furniture').length, 4);
  assert.ok(byCategory('furniture').every((c) => c.defaultSelected === false));
  assert.equal(byCategory('single').length, 3);
  assert.ok(byCategory('single').every((c) => c.defaultSelected === true));
  const wallCells = new Set();
  const occupied = input.labels.map((label) => (label === L_OCC ? 1 : 0));
  const components = labelComponents(occupied, map.width, map.height, 8);
  const wallId = components.ids[at(map, 2, 2)];
  for (let i = 0; i < occupied.length; i++) if (components.ids[i] === wallId) wallCells.add(i);
  assert.ok(candidates.every((c) => [...c.indices].every((cell) => !wallCells.has(cell))));
  const after = applyToLabels(input.labels, candidates.filter((c) => c.defaultSelected));
  assert.equal(after[at(map, 110, 20)], L_FREE);
  assert.equal(after[at(map, 60, 40)], L_OCC);
});

test('F2: koruma fircasindaki iz aday olmaz; duvara bitisik cikinti aday degildir', () => {
  const map = makeMap(60, 40);
  room(map, 2, 2, 57, 37);
  map.pixels[at(map, 30, 20)] = OCC_PIXEL;
  map.pixels[at(map, 10, 3)] = OCC_PIXEL;
  map.pixels[at(map, 10, 4)] = OCC_PIXEL;
  const protect = new Uint8Array(map.width * map.height);
  protect[at(map, 30, 20)] = 1;
  const { candidates } = runStep('f2', inputOf(map, { protect }));
  assert.equal(candidates.length, 0);
  const { candidates: unprotected } = runStep('f2', inputOf(map));
  assert.equal(unprotected.length, 1);
});

test('F2: insan izi (dogrusal nokta dizisi) secili, silinen hucre cevresine gore etiketlenir', () => {
  const map = makeMap(100, 90);
  room(map, 2, 2, 97, 87);
  for (let x = 20; x <= 80; x += 12) map.pixels[at(map, x, 20)] = OCC_PIXEL;
  map.pixels[at(map, 50, 70)] = OCC_PIXEL;
  map.pixels[at(map, 50, 69)] = UNK_PIXEL;
  const { candidates } = runStep('f2', inputOf(map));
  const person = candidates.filter((c) => c.category === 'person');
  assert.ok(person.length >= 4, JSON.stringify(candidates.map((c) => c.category)));
  assert.ok(person.every((c) => c.defaultSelected));
  const unknownNeighbor = candidates.find((c) => c.indices.includes(at(map, 50, 70)));
  assert.equal(unknownNeighbor.newLabels[0], L_UNK);
});

/** Ust duvarinda 3 hucrelik bosluk ve 20 hucrelik kapi olan oda. */
function roomWithGapAndDoor() {
  const map = makeMap(140, 100);
  room(map, 2, 2, 137, 97);
  fillRect(map, 40, 2, 42, 3, UNK_PIXEL);
  fillRect(map, 80, 2, 99, 3, UNK_PIXEL);
  return map;
}

test('F3: yalniz 3 hucrelik bosluk aday olur, robot genisliginden genis kapi olmaz', () => {
  const map = roomWithGapAndDoor();
  const { candidates } = runStep('f3', inputOf(map, { profile: squareProfile(0.35) }));
  assert.equal(candidates.length, 1, JSON.stringify(candidates.map((c) => c.features)));
  const xs = [...candidates[0].indices].map((i) => i % map.width);
  assert.ok(Math.min(...xs) >= 38 && Math.max(...xs) <= 44);
  assert.ok(candidates[0].features.gap_m <= 0.25);
});

test('F3: profil yoksa otomatik mod hata verir', () => {
  const map = roomWithGapAndDoor();
  assert.throws(() => runStep('f3', inputOf(map, { profile: null })), /profil/);
});

test('F3 sonrasi F4: dis bos alan aday olur, once sizinti yolu gorunur', () => {
  const map = makeMap(120, 60);
  room(map, 2, 2, 60, 57);
  fillRect(map, 60, 25, 60, 27, FREE_PIXEL);
  fillRect(map, 61, 10, 100, 50, FREE_PIXEL);
  const input = inputOf(map);
  const seed = at(map, 30, 30);
  const outside = at(map, 90, 30);
  const before = runStep('f4', { ...input, seeds: [seed], outsideSeeds: [outside] });
  assert.equal(before.candidates.length, 0);
  assert.ok(before.extras.leakPath && [25, 26, 27].some((y) => before.extras.leakPath.includes(at(map, 60, y))));
  const closed = applyToLabels(input.labels, [{ indices: [at(map, 60, 25), at(map, 60, 26), at(map, 60, 27)], newLabels: [L_OCC, L_OCC, L_OCC] }]);
  const after = runStep('f4', { ...input, labels: closed, seeds: [seed], outsideSeeds: [outside] });
  assert.equal(after.candidates.length, 1);
  assert.equal(after.candidates[0].category, 'leak');
  assert.equal(after.extras.leakPath, null);
  const cleaned = applyToLabels(closed, after.candidates);
  assert.equal(cleaned[outside], L_UNK);
  assert.equal(cleaned[seed], L_FREE);
});

test('F4: capraz tek piksel duvar ic ve disi 4-komsulukla ayirir', () => {
  const map = makeMap(20, 20, FREE_PIXEL);
  for (let i = 0; i < 20; i++) map.pixels[at(map, i, i)] = OCC_PIXEL;
  const { candidates } = runStep('f4', { ...inputOf(map), seeds: [at(map, 2, 15)] });
  assert.equal(candidates.length, 1);
  assert.ok(candidates[0].indices.includes(at(map, 15, 2)));
  assert.ok(!candidates[0].indices.includes(at(map, 2, 15)));
});

test('F4: temizlik sonrasi ic alanin unknown ile acik kenari uzunluguyla raporlanir', () => {
  const map = makeMap(60, 40);
  fillRect(map, 10, 10, 49, 29, FREE_PIXEL);
  const { extras } = runStep('f4', inputOf(map));
  assert.ok(extras.openEdges.length >= 1);
  assert.ok(extras.openEdges[0].length_m > 0.3);
});

test('F5: oda ortasindaki 4 hucrelik unknown leke aday olur ve bos yapilir', () => {
  const map = makeMap(80, 60);
  room(map, 2, 2, 77, 57);
  fillRect(map, 40, 30, 41, 31, UNK_PIXEL);
  const input = inputOf(map);
  const { candidates } = runStep('f5', input);
  assert.equal(candidates.length, 1);
  assert.equal(candidates[0].count, 4);
  assert.equal(applyToLabels(input.labels, candidates)[at(map, 40, 30)], L_FREE);
});

test('F5: harita kenarina degen, buyuk veya duvar ici unknown aday olmaz', () => {
  const map = makeMap(80, 60);
  room(map, 4, 4, 75, 55);
  fillRect(map, 20, 20, 50, 40, UNK_PIXEL);
  fillRect(map, 4, 20, 4, 22, UNK_PIXEL);
  const { candidates } = runStep('f5', inputOf(map));
  assert.equal(candidates.length, 0);
});

test('sanal duvar: kapi genisligindeki aciklik uyari verir, dar bosluk vermez', () => {
  const map = roomWithGapAndDoor();
  const common = { ...inputOf(map), profile: squareProfile(0.35) };
  const door = planVirtualWall({ ...common, from: [78, 2], to: [100, 2] });
  assert.equal(door.warnDoor, true);
  assert.ok(door.cells.length > 15);
  const gap = planVirtualWall({ ...common, from: [39, 2], to: [43, 2] });
  assert.equal(gap.warnDoor, false);
  assert.deepEqual(gap.snapped, [true, true]);
});

test('F3: 2 hucre kalin duvarda da 3 hucrelik bosluk bulunur, kapi bulunmaz', () => {
  const map = makeMap(200, 120);
  fillRect(map, 10, 10, 189, 109, OCC_PIXEL);
  fillRect(map, 12, 12, 187, 107, FREE_PIXEL);
  fillRect(map, 60, 10, 62, 11, UNK_PIXEL);
  fillRect(map, 120, 10, 139, 11, UNK_PIXEL);
  const { candidates } = runStep('f3', inputOf(map, { profile: squareProfile(0.35) }));
  assert.equal(candidates.length, 1, JSON.stringify(candidates.map((c) => c.features)));
  const xs = [...candidates[0].indices].map((i) => i % map.width);
  assert.ok(Math.min(...xs) >= 60 && Math.max(...xs) <= 62);
  assert.equal(candidates[0].features.thickness, 2);
  const after = applyToLabels(inputOf(map).labels, candidates);
  assert.equal(after[at(map, 61, 10)], L_OCC);
  assert.equal(after[at(map, 61, 11)], L_OCC);
  assert.equal(after[at(map, 130, 10)], L_UNK);
});
