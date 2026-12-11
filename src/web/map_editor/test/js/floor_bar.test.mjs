// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

import test from 'node:test';
import assert from 'node:assert/strict';

import { groupByFloor } from '../../web/js/ui/floor_bar.mjs';

test('haritalar kata gore gruplanir, yayinlanan harita basta, katsiz harita disarida', () => {
  const maps = [{ id: 'kat2_cizim', floor: '2' }, { id: 'kat2', floor: '2' },
    { id: 'zemin', floor: '0' }, { id: 'taslak', floor: '' }, { id: 'bodrum', floor: '-1' }];
  const groups = groupByFloor(maps, { 2: { editor_map: 'kat2' } });
  assert.deepEqual(groups.map((group) => group.floor), ['-1', '0', '2']);
  assert.deepEqual(groups[2], { floor: '2', maps: ['kat2', 'kat2_cizim'], published: true });
  assert.equal(groups[1].published, false);
});
