// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Asansor kurucusu icin Node birim testleri (node --test). */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { buildElevatorPoints, isBuiltElevatorPoint } from '../../web/js/elevator_build.mjs';
import { elevatorInfo, waypointPose } from '../../web/js/waypoints.mjs';

const CABIN = { x: 13.0, y: 4.0, yaw: -2.9 };

test('tek kapi: kabin ve A onu kurulur, on nokta tam eksendedir', () => {
  const points = buildElevatorPoints({ number: 2, cabin: CABIN, kind: 'single', depth: 2.0, frontDistance: 1.0 });
  assert.deepEqual(points.map((p) => p.id), ['asansor2_kabin', 'asansor2_on_a']);
  const front = waypointPose(points[1]);
  const dx = CABIN.x - front.x;
  const dy = CABIN.y - front.y;
  const along = dx * Math.cos(front.yaw) + dy * Math.sin(front.yaw);
  const lateral = -dx * Math.sin(front.yaw) + dy * Math.cos(front.yaw);
  assert.ok(Math.abs(along - 2.0) < 1e-9);
  assert.ok(Math.abs(lateral) < 1e-9);
  assert.ok(Math.abs(front.yaw - CABIN.yaw) < 1e-9);
});

test('cift kapi: B onu karsi tarafta ve kabine bakar', () => {
  const points = buildElevatorPoints({ number: 1, cabin: CABIN, kind: 'double', depth: 2.0, frontDistance: 1.0 });
  assert.equal(points.length, 3);
  const back = waypointPose(points[2]);
  assert.ok(Math.abs(Math.hypot(back.x - CABIN.x, back.y - CABIN.y) - 2.0) < 1e-9);
  assert.equal(elevatorInfo(points[2]).door, 'b');
  assert.equal(elevatorInfo(points[2]).role, 'front');
  const toCabin = Math.atan2(CABIN.y - back.y, CABIN.x - back.x);
  assert.ok(Math.abs(Math.atan2(Math.sin(toCabin - back.yaw), Math.cos(toCabin - back.yaw))) < 1e-9);
});

test('uretilen noktalar ara tur, asansor bilgili ve gruptadir', () => {
  const points = buildElevatorPoints({ number: 3, cabin: CABIN, kind: 'single', depth: 2.0, frontDistance: 1.0 });
  for (const point of points) {
    assert.equal(point.type, 'via');
    assert.equal(point.properties.group, 'Asansör 3');
    assert.equal(elevatorInfo(point).elevator, 'asansor3');
  }
  assert.ok(isBuiltElevatorPoint(points[0], 3));
  assert.ok(!isBuiltElevatorPoint(points[0], 2));
});
