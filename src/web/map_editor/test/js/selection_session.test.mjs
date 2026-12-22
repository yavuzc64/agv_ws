// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** selection_session: adim adim geri alinabilir donusum oturumu. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { EditRecorder, FREE, Grid, OCCUPIED, UNKNOWN } from '../../web/js/grid.mjs';
import { maskFromPolygon } from '../../web/js/selection.mjs';
import { INITIAL_STATE, TransformSession } from '../../web/js/selection_session.mjs';
import { applyTransform } from '../../web/js/transform2d.mjs';

/** 80x60 bos izgara; (20..39, 20..24) dolu bir sul ve (22,22) bilinmeyen leke. */
function scene() {
  const grid = new Grid(80, 60, new Uint8Array(80 * 60).fill(FREE));
  for (let y = 20; y <= 24; y++) for (let x = 20; x <= 39; x++) grid.data[y * 80 + x] = OCCUPIED;
  grid.data[22 * 80 + 22] = UNKNOWN;
  const mask = maskFromPolygon(80, 60, [[20, 20], [40, 20], [40, 25], [20, 25]]);
  return { grid, mask };
}

/** Bir adimi ayri recorder'la cizip girdisini verir. */
function step(session, grid, state) {
  const recorder = new EditRecorder(grid);
  session.render(recorder, { ...state, rendered: true });
  return recorder.finish({});
}

/** Girdiyi geri alir. */
function undo(grid, entry) {
  for (let k = 0; k < entry.indices.length; k++) grid.data[entry.indices[k]] = entry.oldValues[k];
}

test('her adim ayri geri alinir: dondurme, tasima sirasiyla tek tek', () => {
  const { grid, mask } = scene();
  const original = grid.data.slice();
  const session = new TransformSession(grid, { mask, vacateValue: UNKNOWN });
  const e1 = step(session, grid, { ...INITIAL_STATE, dx: 15, dy: 10 });
  const afterMove = grid.data.slice();
  const e2 = step(session, grid, { ...session.state, theta: (20 * Math.PI) / 180 });
  const afterRotate = grid.data.slice();
  assert.notDeepEqual(Array.from(afterRotate), Array.from(afterMove));
  undo(grid, e2);
  assert.deepEqual(Array.from(grid.data), Array.from(afterMove), 'donme geri alinca tasima hali');
  undo(grid, e1);
  assert.deepEqual(Array.from(grid.data), Array.from(original), 'tasima geri alinca orijinal');
});

test('art arda donmeler kalite kaybettirmez: 3 + 2 derece = dogrudan 5 derece', () => {
  const rad = (d) => (d * Math.PI) / 180;
  const a = scene();
  const sa = new TransformSession(a.grid, { mask: a.mask, vacateValue: FREE, preserveWalls: true });
  step(sa, a.grid, { ...INITIAL_STATE, theta: rad(3) });
  step(sa, a.grid, { ...sa.state, theta: rad(5) });
  const b = scene();
  const sb = new TransformSession(b.grid, { mask: b.mask, vacateValue: FREE, preserveWalls: true });
  step(sb, b.grid, { ...INITIAL_STATE, theta: rad(5) });
  assert.deepEqual(Array.from(a.grid.data), Array.from(b.grid.data));
});

test('baska icerigin ustune tasinip geri gelinirse alttaki icerik geri gelir', () => {
  const { grid, mask } = scene();
  grid.data[40 * 80 + 50] = OCCUPIED; // hedefteki duvar hucresi
  const session = new TransformSession(grid, { mask, vacateValue: UNKNOWN });
  step(session, grid, { ...INITIAL_STATE, dx: 20, dy: 20 }); // sul (40..59, 40..44) ustune biner
  assert.equal(grid.get(50, 40), OCCUPIED);
  step(session, grid, { ...session.state, dx: 0, dy: 0 }); // geri: alttaki hucre eskisi gibi
  assert.equal(grid.get(50, 40), OCCUPIED, 'altindaki duvar hucresi geri geldi');
  assert.equal(grid.get(45, 41), FREE, 'diger alt hucreler bos kaldi');
  assert.equal(grid.get(22, 22), UNKNOWN, 'orijinal yerinde leke geri geldi');
});

test('baslangic durumuna donmek orijinali birebir geri verir', () => {
  const { grid, mask } = scene();
  const original = grid.data.slice();
  const session = new TransformSession(grid, { mask, vacateValue: UNKNOWN });
  step(session, grid, { ...INITIAL_STATE, dx: 7, dy: -3, theta: 0.4 });
  step(session, grid, { ...INITIAL_STATE });
  assert.deepEqual(Array.from(grid.data), Array.from(original));
});

test('geri al sonrasi oturum durumu eslenir ve tekrar ilerlenebilir', () => {
  const { grid, mask } = scene();
  const original = grid.data.slice();
  const session = new TransformSession(grid, { mask, vacateValue: UNKNOWN });
  const e1 = step(session, grid, { ...INITIAL_STATE, dx: 10 });
  undo(grid, e1);
  session.setState(grid, { ...INITIAL_STATE });
  assert.deepEqual(Array.from(grid.data), Array.from(original));
  step(session, grid, { ...INITIAL_STATE, dx: 12 }); // yeniden: kaynak tekrar bosalir
  assert.equal(grid.get(25, 22), UNKNOWN);
  assert.equal(grid.get(37, 22), OCCUPIED);
});

test('cevirme parca kutusunda aynalar; kaynak orijinal maskeyle bosalir', () => {
  const { grid, mask } = scene();
  grid.data[20 * 80 + 20] = UNKNOWN; // sol ust kose
  const session = new TransformSession(grid, { mask, vacateValue: FREE });
  step(session, grid, { ...INITIAL_STATE, flipH: true });
  assert.equal(grid.get(39, 20), UNKNOWN, 'sol ust sag uste gecti');
  assert.equal(grid.get(20, 20), OCCUPIED);
});

test('pano oturumu: kaynak yok, ilk adim yapistirma; sonraki adimlar altini korur', () => {
  const { grid, mask } = scene();
  const patchGrid = scene().grid;
  const clip = new TransformSession(patchGrid, { mask, vacateValue: null });
  const patch = clip.original;
  grid.data[5 * 80 + 5] = OCCUPIED;
  const session = new TransformSession(grid, { patch, vacateValue: null });
  const e1 = step(session, grid, { ...INITIAL_STATE, dx: -15, dy: -17 }); // (5..24, 3..7) uzerine
  assert.ok(e1.indices.length > 0);
  step(session, grid, { ...session.state, dx: 0, dy: 40 });
  assert.equal(grid.get(5, 5), OCCUPIED, 'altindaki hucre geri geldi');
});

test('donme merkezini degistirmek donusumu degistirmez', () => {
  const { grid, mask } = scene();
  const session = new TransformSession(grid, { mask, vacateValue: FREE });
  session.state = { ...INITIAL_STATE, dx: 3, dy: -2, theta: 0.5, rendered: true };
  const probe = [25.5, 22.5];
  const before = applyTransform(session.transformOf(), probe[0], probe[1]);
  session.setPivot([22, 21]);
  const after = applyTransform(session.transformOf(), probe[0], probe[1]);
  assert.ok(Math.hypot(before.x - after.x, before.y - after.y) < 1e-9);
});
