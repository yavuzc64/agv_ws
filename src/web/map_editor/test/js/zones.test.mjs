// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Bolge modeli icin Node birim testleri (node --test). */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { History } from '../../web/js/history.mjs';
import {
  emptyZones, hitTestZone, makeLayerId, makeZoneId, nearestEdge, parsePropertyValue,
  pointInPolygon, polygonArea,
} from '../../web/js/zones.mjs';

const square = [[0, 0], [2, 0], [2, 2], [0, 2]];

test('katman kimligi Turkce adi ASCII dosya adina cevirir ve benzersiz yapar', () => {
  assert.equal(makeLayerId('Girilmez Bölge', []), 'girilmez_bolge');
  assert.equal(makeLayerId('Şarj önü', ['sarj_onu']), 'sarj_onu_2');
  assert.equal(makeLayerId('123 alan', []), '123_alan');
  assert.match(makeLayerId('!!!', []), /^katman/);
});

test('bolge kimligi katmanda tekrar etmez', () => {
  assert.equal(makeZoneId({ zones: [{ id: 'z1' }, { id: 'z2' }] }), 'z3');
  assert.equal(makeZoneId({ zones: [{ id: 'z2' }] }), 'z3');
});

test('ozellik metni sayi, mantiksal veya metin olur', () => {
  assert.equal(parsePropertyValue('50'), 50);
  assert.equal(parsePropertyValue('0.3'), 0.3);
  assert.equal(parsePropertyValue('true'), true);
  assert.equal(parsePropertyValue(' keepout '), 'keepout');
  assert.equal(parsePropertyValue(''), '');
});

test('nokta cokgen testi, en yakin kenar ve alan', () => {
  assert.ok(pointInPolygon([1, 1], square));
  assert.ok(!pointInPolygon([3, 1], square));
  const edge = nearestEdge([1, -0.5], square);
  assert.equal(edge.index, 0);
  assert.equal(edge.distance, 0.5);
  assert.equal(polygonArea(square), 4);
});

test('isabet testi gizli katmani atlar ve ustteki katmani secer', () => {
  const zones = emptyZones();
  zones.layers.push({ id: 'alt', visible: true, zones: [{ id: 'z1', polygon: square }] });
  zones.layers.push({ id: 'ust', visible: true, zones: [{ id: 'z1', polygon: square }] });
  assert.deepEqual(hitTestZone(zones, [1, 1]), { layerId: 'ust', zoneId: 'z1' });
  zones.layers[1].visible = false;
  assert.deepEqual(hitTestZone(zones, [1, 1]), { layerId: 'alt', zoneId: 'z1' });
  assert.equal(hitTestZone(zones, [5, 5]), null);
});

test('bolge girdisi gecmiste izgaraya dokunmadan geri alinir', () => {
  const history = new History();
  history.markSaved();
  const entry = { kind: 'zones', before: emptyZones(), after: emptyZones(), operation: { tool: 'zone' } };
  history.push(entry);
  assert.ok(history.isDirty());
  assert.equal(history.undo(null), entry);
  assert.ok(!history.isDirty());
  assert.equal(history.redo(null), entry);
});
