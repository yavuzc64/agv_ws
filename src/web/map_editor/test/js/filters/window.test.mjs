// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Analiz penceresi: kirpma/acma ve pencereli sonucun tam izgara sonucuyla ayni olmasi. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { L_FREE, L_UNK } from '../../../web/js/filters/labels.mjs';
import { computeBaseline, computeReport } from '../../../web/js/filters/report.mjs';
import {
  containsWindow, cropArray, expandArray, knownWindow, unionWindows, WindowedAnalysis,
} from '../../../web/js/filters/window.mjs';
import { cloneMap, FREE_PIXEL, fillRect, makeMap, META, OCC_PIXEL, room, squareProfile } from './helpers.mjs';

const PARAMS = { clearance_margin_m: 0.04 };

/** Bilinmeyen deniz icinde iki oda + koridor bulunan 260x200 harita. */
function building() {
  const map = makeMap(260, 200);
  room(map, 60, 50, 120, 110);
  room(map, 130, 50, 190, 110);
  fillRect(map, 120, 70, 130, 90, FREE_PIXEL); // kapi acik
  room(map, 60, 120, 190, 150);
  return map;
}

/** Tam izgara ve pencereli yolun sonuclarini karsilastirir. */
function assertSameResult(base, edited, profile) {
  const full = computeReport({
    ...edited, meta: META, profile, params: PARAMS,
    baseline: computeBaseline({ ...base, meta: META, profile, params: PARAMS }),
  });
  const windowed = new WindowedAnalysis();
  windowed.baseline('k', { ...base, meta: META, profile, params: PARAMS });
  const result = windowed.report('k', { ...edited, meta: META, profile, params: PARAMS });
  // Ana bolge alani pencere icindeki alandir (bilinmeyen dis kenar sayilmaz); digerleri birebir ayni.
  const strip = (report) => {
    const copy = JSON.parse(JSON.stringify(report));
    delete copy.summary.main_area_m2;
    delete copy.summary.base_main_area_m2;
    return copy;
  };
  assert.deepEqual(strip(result.report), strip(full.report));
  assert.ok(result.report.summary.main_area_m2 <= full.report.summary.main_area_m2 + 1e-9);
  assert.deepEqual(Array.from(result.overlay), Array.from(full.overlay));
  assert.deepEqual(Array.from(result.diff), Array.from(full.diff));
  assert.deepEqual(Array.from(result.cost), Array.from(full.cost));
}

test('bilinen alan penceresi, pay ve sinirlar', () => {
  const labels = new Uint8Array(100).fill(L_UNK);
  labels[3 * 10 + 4] = L_FREE;
  labels[6 * 10 + 7] = L_FREE;
  assert.deepEqual(knownWindow(labels, 10, 10, 1), { x0: 3, y0: 2, width: 6, height: 6 });
  assert.deepEqual(knownWindow(labels, 10, 10, 50), { x0: 0, y0: 0, width: 10, height: 10 });
  assert.equal(knownWindow(new Uint8Array(100).fill(L_UNK), 10, 10, 1), null);
});

test('kirp ve ac gidis donus; birlesim ve kapsama', () => {
  const array = Uint8Array.from({ length: 48 }, (_, k) => k + 1);
  const window = { x0: 2, y0: 1, width: 3, height: 2 };
  const cropped = cropArray(array, 8, window);
  assert.deepEqual(Array.from(cropped), [11, 12, 13, 19, 20, 21]);
  const expanded = expandArray(cropped, window, 8, 6);
  assert.equal(expanded[1 * 8 + 2], 11);
  assert.equal(expanded[0], 0);
  assert.deepEqual(unionWindows(window, { x0: 0, y0: 0, width: 2, height: 2 }), { x0: 0, y0: 0, width: 5, height: 3 });
  assert.ok(containsWindow({ x0: 0, y0: 0, width: 9, height: 9 }, window));
  assert.ok(!containsWindow(window, { x0: 0, y0: 0, width: 2, height: 2 }));
});

test('pencereli sonuc tam izgarayla ayni: kapi kapatildi, bilinmeyen engel degil', () => {
  const base = building();
  const edited = cloneMap(base);
  fillRect(edited, 119, 71, 131, 89, OCC_PIXEL); // kapiyi duvarla kapat
  assertSameResult(base, edited, squareProfile(0.2));
});

test('pencereli sonuc tam izgarayla ayni: bilinmeyen engel sayilirsa', () => {
  const base = building();
  const edited = cloneMap(base);
  fillRect(edited, 119, 71, 131, 89, OCC_PIXEL);
  assertSameResult(base, edited, squareProfile(0.2, { track_unknown_space: true, allow_unknown: false }));
});

test('duzenleme bilinen alani pencere disina tasirsa pencere buyur, sonuc yine ayni', () => {
  const base = building();
  const edited = cloneMap(base);
  room(edited, 215, 20, 250, 60); // ilk bilinen alanin 2 m (40 hucre) payi disinda yeni oda
  assertSameResult(base, edited, squareProfile(0.2));
});
