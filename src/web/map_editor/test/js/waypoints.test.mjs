// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Nokta modeli icin Node birim testleri (node --test). */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  cloneWaypoints, createWaypoint, elevatorChains, elevatorInfo, emptyWaypoints, findWaypoint,
  hitTestWaypoint, isValidWaypointId, makeWaypointId, normalizeAngle, quaternionToYaw,
  setElevatorInfo, isTerminal, setTerminal, setWaypointPose, waypointPose, yawToQuaternion,
} from '../../web/js/waypoints.mjs';

test('yaw kuaterniyon gidis donus korunur ve birim uzunluktadir', () => {
  for (const yaw of [0, 0.5, Math.PI / 2, -2.5, Math.PI - 1e-3]) {
    const q = yawToQuaternion(yaw);
    assert.ok(Math.abs(Math.hypot(q.z, q.w) - 1) < 1e-12);
    assert.ok(Math.abs(quaternionToYaw(q) - yaw) < 1e-9);
  }
});

test('negatif w kuaterniyon ayni yonu verir', () => {
  const q = yawToQuaternion(1.0);
  assert.ok(Math.abs(quaternionToYaw({ z: -q.z, w: -q.w }) - 1.0) < 1e-9);
});

test('aci (-pi, pi] araligina sarilir', () => {
  assert.ok(Math.abs(normalizeAngle(3 * Math.PI / 2) + Math.PI / 2) < 1e-12);
  assert.ok(Math.abs(normalizeAngle(-3 * Math.PI + 0.1) - (-Math.PI + 0.1)) < 1e-12);
});

test('kimlik turun onekiyle ilk bos numarayi alir', () => {
  const document = emptyWaypoints();
  document.waypoints.push(createWaypoint({ id: 'hedef_1', x: 0, y: 0 }),
    createWaypoint({ id: 'hedef_3', x: 0, y: 0 }));
  assert.equal(makeWaypointId(document, 'goal'), 'hedef_2');
  assert.equal(makeWaypointId(document, 'via'), 'ara_1');
});

test('kimlik kurali sunucu ile ayni', () => {
  assert.ok(isValidWaypointId('sarj_1'));
  assert.ok(!isValidWaypointId('Sarj'));
  assert.ok(!isValidWaypointId('_x'));
  assert.ok(!isValidWaypointId(''));
});

test('poz guncellenir, kopya bagimsizdir', () => {
  const document = emptyWaypoints();
  document.waypoints.push(createWaypoint({ id: 'a', x: 1, y: 2, yaw: 0.3 }));
  const copy = cloneWaypoints(document);
  setWaypointPose(findWaypoint(document, 'a'), { x: 4, y: 5, yaw: -1 });
  const pose = waypointPose(findWaypoint(document, 'a'));
  assert.deepEqual([pose.x, pose.y], [4, 5]);
  assert.ok(Math.abs(pose.yaw + 1) < 1e-9);
  assert.deepEqual(waypointPose(findWaypoint(copy, 'a')).x, 1);
});

test('isabet testi yaricap icindeki en yakin noktayi secer', () => {
  const document = emptyWaypoints();
  document.waypoints.push(createWaypoint({ id: 'a', x: 0, y: 0 }), createWaypoint({ id: 'b', x: 10, y: 0 }));
  const project = (w) => ({ x: w.pose.position.x, y: w.pose.position.y });
  assert.equal(hitTestWaypoint(document, project, 9, 1, 3).id, 'b');
  assert.equal(hitTestWaypoint(document, project, 5, 0, 3), null);
});

test('asansor bilgisi yazilir, tur via olur, baska ozellikler korunur', () => {
  const waypoint = createWaypoint({ id: 'x', type: 'goal', x: 0, y: 0 });
  waypoint.properties = { room: '204' };
  setElevatorInfo(waypoint, { elevator: ' a1 ', role: 'route', order: 2 });
  assert.equal(waypoint.type, 'via');
  assert.deepEqual(waypoint.properties, { room: '204', elevator: 'a1', role: 'route', order: 2 });
  assert.deepEqual(elevatorInfo(waypoint), { elevator: 'a1', role: 'route', order: 2, door: 'a' });
});

test('order yalniz route icin tutulur, bos kimlik asansor anahtarlarini siler', () => {
  const waypoint = createWaypoint({ id: 'x', type: 'via', x: 0, y: 0 });
  setElevatorInfo(waypoint, { elevator: 'a1', role: 'front', order: 3 });
  assert.deepEqual(waypoint.properties, { elevator: 'a1', role: 'front' });
  setElevatorInfo(waypoint, { elevator: '', role: 'front', order: 3 });
  assert.deepEqual(waypoint.properties, {});
  assert.equal(elevatorInfo(waypoint), null);
});

test('gecersiz rol ve sira asansor bilgisinde bos gorunur', () => {
  const waypoint = createWaypoint({ id: 'x', type: 'via', x: 0, y: 0 });
  waypoint.properties = { elevator: 'a1', role: 'baska', order: 'x' };
  assert.deepEqual(elevatorInfo(waypoint), { elevator: 'a1', role: '', order: null, door: 'a' });
});

test('asansor zinciri rota sirasina gore dizilir', () => {
  const document = emptyWaypoints();
  const add = (id, role, order) => {
    const waypoint = createWaypoint({ id, type: 'via', x: 0, y: 0 });
    setElevatorInfo(waypoint, { elevator: 'a1', role, order });
    document.waypoints.push(waypoint);
  };
  add('c', 'cabin'); add('r2', 'route', 2); add('f', 'front'); add('do', 'door_out');
  add('r1', 'route', 1); add('di', 'door_in');
  document.waypoints.push(createWaypoint({ id: 'serbest', type: 'via', x: 0, y: 0 }));
  assert.deepEqual(elevatorChains(document).a1.map((waypoint) => waypoint.id),
    ['do', 'di', 'r1', 'r2', 'f', 'c']);
  assert.equal(Object.keys(elevatorChains(document)).length, 1);
});

test('B kapisi yazilir; kabin noktasi kapi tasimaz ve iki zincirde de durur', () => {
  const make = (id, role, door) => {
    const waypoint = createWaypoint({ id, type: 'via', x: 0, y: 0, yaw: 0 });
    setElevatorInfo(waypoint, { elevator: 'a1', role, door });
    return waypoint;
  };
  const front = make('fa', 'front', 'a');
  const back = make('fb', 'front', 'b');
  const cabin = make('c', 'cabin', 'b');
  assert.equal(back.properties.door, 'b');
  assert.equal('door' in front.properties, false);
  assert.equal('door' in cabin.properties, false);
  const document = emptyWaypoints();
  document.waypoints.push(cabin, back, front);
  const chains = elevatorChains(document);
  assert.deepEqual(chains.a1.map((item) => item.id), ['fa', 'c']);
  assert.deepEqual(chains['a1:b'].map((item) => item.id), ['fb', 'c']);
});

test('terminal isareti yalniz hedef noktada tutulur', () => {
  const waypoint = createWaypoint({ id: 'sarj', type: 'goal', x: 0, y: 0, yaw: 0 });
  setTerminal(waypoint, true);
  assert.equal(isTerminal(waypoint), true);
  waypoint.type = 'via';
  setTerminal(waypoint, true);
  assert.equal(isTerminal(waypoint), false);
});
