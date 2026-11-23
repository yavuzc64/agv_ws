// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** F1, F6 ve F7 (profil, erisilebilirlik, costmap, guvenlik raporu) Node birim testleri. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { buildCostmap, costFromDistance } from '../../../web/js/filters/costmap.mjs';
import { deriveProfile, emptyRawProfile } from '../../../web/js/filters/profile.mjs';
import { computeBaseline, computeReport } from '../../../web/js/filters/report.mjs';
import {
  cloneMap, FREE_PIXEL, fillRect, makeMap, META, OCC_PIXEL, room, squareProfile,
} from './helpers.mjs';

const PARAMS = { clearance_margin_m: 0.04 };

/** Haritayi baseline olarak alip aynisinin raporunu verir. */
function reportOf(map, profile, base = map) {
  const baseline = computeBaseline({ ...base, meta: META, profile, params: PARAMS });
  return computeReport({ ...map, meta: META, profile, params: PARAMS, baseline });
}

test('profil kare footprint icin inscribed, circumscribed ve genislik turetir', () => {
  const profile = squareProfile(0.35);
  assert.ok(Math.abs(profile.inscribed_radius_m - 0.35) < 1e-9);
  assert.ok(Math.abs(profile.circumscribed_radius_m - 0.35 * Math.SQRT2) < 1e-9);
  assert.ok(Math.abs(profile.robot_min_width_m - 0.7) < 1e-9);
  assert.equal(profile.unknown_is_obstacle, false);
  assert.equal(profile.can_reach, true);
});

test('eksik alan uydurulmaz: profil can_reach false olur ve eksikleri sayar', () => {
  const profile = deriveProfile(emptyRawProfile());
  assert.equal(profile.can_reach, false);
  assert.equal(profile.unknown_is_obstacle, null);
  assert.ok(profile.missing.length >= 3);
  const radius = deriveProfile({ ...emptyRawProfile(), robot_radius: 0.3 });
  assert.equal(radius.inscribed_radius_m, 0.3);
});

test('unknown_is_obstacle yalniz track true ve allow_unknown false iken true olur', () => {
  const make = (track, allow) => deriveProfile({
    ...emptyRawProfile(), robot_radius: 0.3, track_unknown_space: track, allow_unknown: allow,
  });
  assert.equal(make(true, false).unknown_is_obstacle, true);
  assert.equal(make(true, true).unknown_is_obstacle, false);
  assert.equal(make(false, false).unknown_is_obstacle, false);
});

test('costmap Nav2 inflation formulunu kullanir', () => {
  const profile = squareProfile(0.2);
  assert.equal(costFromDistance(0, profile), 254);
  assert.equal(costFromDistance(0.2, profile), 253);
  assert.equal(costFromDistance(0.2 + 0.1, profile), Math.floor(252 * Math.exp(-3 * 0.1)));
  assert.equal(costFromDistance(0.7, profile), 0);
  const cost = buildCostmap(Float32Array.of(0, 1), Uint8Array.of(0, 1), profile);
  assert.deepEqual([...cost], [254, 0]);
});

test('temiz kapali oda kirmizi uyari vermez ve fark yoktur', () => {
  const map = makeMap(70, 50);
  room(map, 2, 2, 67, 47);
  const { report } = reportOf(map, squareProfile(0.2));
  assert.equal(report.red, false);
  assert.equal(report.summary.added_occ + report.summary.removed_occ, 0);
  assert.ok(report.summary.main_area_m2 > 5);
});

test('kor koridor (inscribed ile circumscribed arasi) cikmaz sokak uyarisi verir', () => {
  const map = makeMap(90, 60);
  room(map, 2, 2, 50, 57);
  // 10 hucre (0.5 m) genisliginde, 38 hucre (1.9 m) uzunlugunda kor koridor.
  fillRect(map, 51, 20, 88, 31, OCC_PIXEL);
  fillRect(map, 50, 21, 87, 30, FREE_PIXEL);
  const { report } = reportOf(map, squareProfile(0.2));
  assert.ok(report.summary.dead_end_count >= 1, JSON.stringify(report.items));
  assert.equal(report.red, true);
});

test('genis kor koridor cikmaz sokak sayilmaz', () => {
  const map = makeMap(90, 60);
  room(map, 2, 2, 50, 57);
  fillRect(map, 51, 15, 88, 44, OCC_PIXEL);
  fillRect(map, 50, 16, 87, 43, FREE_PIXEL);
  const { report } = reportOf(map, squareProfile(0.2));
  assert.equal(report.summary.dead_end_count, 0, JSON.stringify(report.items));
});

test('kapiyi kapatan sanal duvar erisim kaybi ve ulasilamayan bolge uretir', () => {
  const base = makeMap(100, 50);
  room(base, 2, 2, 60, 47);
  room(base, 60, 2, 97, 47);
  fillRect(base, 60, 17, 60, 32, FREE_PIXEL);
  const profile = squareProfile(0.2);
  assert.equal(reportOf(base, profile).report.red, false);
  const closed = cloneMap(base);
  fillRect(closed, 60, 17, 60, 32, OCC_PIXEL);
  const { report } = reportOf(closed, profile, base);
  const ids = report.items.map((entry) => entry.id);
  assert.ok(ids.includes('access_loss'), JSON.stringify(report.items));
  assert.ok(ids.includes('unreachable'));
  assert.equal(report.red, true);
});

test('profil eksikse rapor uretilmez', () => {
  const map = makeMap(10, 10);
  assert.throws(() => computeBaseline({
    ...map, meta: META, profile: deriveProfile(emptyRawProfile()), params: {},
  }), /profili eksik/);
});
