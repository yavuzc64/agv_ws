import test from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const a = require('../../src/mission/addresses');

const item = (id, floor, mapId, room = '') => ({
  id, name: id.toUpperCase(), room, map_id: mapId, floor, global_id: `${mapId}/${id}`,
  terminal: false, x: 0, y: 0, yaw: 0,
});
const table = {
  map_id: 'zemin', floor: '-1',
  addresses: [item('d2', '2', 'kat2', '202'), item('db1', '-1', 'zemin', '101'),
    item('d10', '10', 'kat10', '1001'), item('x', '1', 'kat1', '101'), item('db2', '-1', 'zemin')],
};

test('katlar sayisal artan sirada; kat icinde manager sirasi korunur', () => {
  const list = a.waypointList(table).waypoints;
  assert.deepEqual(list.map((w) => w.id),
    ['zemin/db1', 'zemin/db2', 'kat1/x', 'kat2/d2', 'kat10/d10']);
  assert.deepEqual(a.floorList(table).map((f) => f.floor), ['-1', '1', '2', '10']);
  assert.equal(a.floorList(table)[0].active, true);
});

test('adres once bulunulan katta, sonra yakin katlarda aranir (manager ile ayni)', () => {
  assert.equal(a.findAddress(table, 'kat2/d2').id, 'd2');
  assert.equal(a.findAddress(table, 'd10').global_id, 'kat10/d10');
  // 101 hem zemin hem kat1 odasi: bulunulan kat kazanir.
  assert.equal(a.findAddress(table, '101').global_id, 'zemin/db1');
  assert.equal(a.findAddress(table, '1001').global_id, 'kat10/d10');
  assert.equal(a.findAddress(table, 'yok'), undefined);
  assert.equal(a.findAddress({ ...table, map_id: 'kat1', floor: '1' }, '101').global_id, 'kat1/x');
});

test('oda numarali nokta adinda parantezle gorunur', () => {
  const w = a.waypointList(table).waypoints.find((p) => p.id === 'kat2/d2');
  assert.equal(w.name, 'D2 (202)');
  assert.equal(w.local_id, 'd2');
  assert.equal(w.current, false);
});
