import test from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const c = require('../../src/ros/convert');

test('yaw quaternion dan okunur', () => {
  const half = 0.6;
  assert.ok(Math.abs(c.yawOf({ x: 0, y: 0, z: Math.sin(half), w: Math.cos(half) }) - 1.2) < 1e-9);
});

test('ManagerState isimli JSON olur', () => {
  const msg = {
    mode: 3, task_state: 2, retry_count: 1, message: 'x',
    goal: { pose: { position: { x: 1, y: 2 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
  };
  const json = c.managerStateToJson(msg);
  assert.equal(json.mode, 'NAVIGATING');
  assert.equal(json.task_state, 'FOLLOW');
  assert.deepEqual(json.goal, { x: 1, y: 2, yaw: 0 });
});

test('bilinmeyen mod UNKNOWN doner, batarya yuzdesi -1 ise null', () => {
  assert.equal(c.nameOf(c.MODE_NAMES, 99), 'UNKNOWN_99');
  assert.equal(c.batteryToJson({ percentage: -1, voltage: 48 }).percentage, null);
  assert.equal(c.batteryToJson({ percentage: 0.755, voltage: 48 }).percentage, 75.5);
});

test('asansor modu ve gorev durumlari adlandirilir', () => {
  assert.equal(c.nameOf(c.MODE_NAMES, 7), 'ELEVATOR');
  assert.equal(c.nameOf(c.TASK_NAMES, 14), 'ELEVATOR_WAIT');
});

test('AddressList duz adres tablosu olur', () => {
  const pose = { pose: { position: { x: 1, y: 2 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } };
  const table = c.addressListToJson({ map_id: 'zemin', floor: '0',
    addresses: [{ id: 'db07', name: 'db07', room: '', map_id: 'zemin', floor: '0', pose }] });
  assert.deepEqual(table.addresses[0],
    { id: 'db07', name: 'db07', room: '', map_id: 'zemin', floor: '0', x: 1, y: 2, yaw: 0 });
});

test('asansor hedef kati manager yayinlamiyorsa bos, yayinlarsa metin olarak gecer', () => {
  const base = {
    mode: 7, task_state: 14, retry_count: 0, message: '', map_id: 'a', floor: '0',
    elevator_id: 'a1', elevator_waiting_for: 'door_open',
    goal: { pose: { position: { x: 0, y: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
  };
  assert.equal(c.managerStateToJson(base).elevator_target_floor, '');
  assert.equal(c.managerStateToJson({ ...base, elevator_target_floor: '3' }).elevator_target_floor, '3');
});
