// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** MapDocument: yukleme, kirli takibi, islem toplama ve bagli gecmis. */

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { canUndoLinked, DOCUMENT_FIELDS, MapDocument } from '../../web/js/document.mjs';
import { EditRecorder, FREE } from '../../web/js/grid.mjs';

/** Verilen belgeyi 4x4 bos revizyonla yukler. */
function loaded(mapId) {
  const doc = new MapDocument(mapId);
  doc.load('r0001', {
    width: 4, height: 4, pixels: new Uint8Array(16).fill(FREE),
    meta: { resolution: 0.05, origin: [0, 0, 0] }, zones: null, edits: null,
  });
  return doc;
}

/** Hucreyi boyayip belgenin gecmisine girdi ekler. */
function paint(doc, x, link = null) {
  const recorder = new EditRecorder(doc.grid);
  recorder.set(x, 0, 0);
  const entry = recorder.finish({ tool: 'brush', x });
  if (link) {
    entry.link = link;
  }
  doc.history.push(entry);
  return entry;
}

test('yukleme temiz ve kaydedilmis durum kurar', () => {
  const doc = loaded('kat1');
  assert.equal(doc.revision, 'r0001');
  assert.equal(doc.baseRevision, 'r0001');
  assert.equal(doc.isDirty(), false);
  assert.deepEqual(doc.zones.layers, []);
  assert.ok(DOCUMENT_FIELDS.includes('history') && DOCUMENT_FIELDS.includes('analysisState'));
});

test('iki belge birbirinden bagimsiz gecmis ve izgara tutar', () => {
  const first = loaded('kat1');
  const second = loaded('kat2');
  paint(first, 1);
  assert.equal(first.isDirty(), true);
  assert.equal(second.isDirty(), false);
  assert.equal(second.grid.data[1], FREE);
  assert.notEqual(first.history, second.history);
});

test('islemler temel revizyonla birlikte toplanir, geri yuklenenler basa eklenir', () => {
  const doc = loaded('kat1');
  paint(doc, 0);
  doc.restoredOperations = { complete: false, operations: [{ tool: 'earlier' }] };
  const collected = doc.collectOperations();
  assert.equal(collected.base_revision, 'r0001');
  assert.equal(collected.complete, false);
  assert.deepEqual(collected.operations.map((op) => op.tool), ['earlier', 'brush']);
});

test('yeniden yukleme analiz durumunu ve gecmisi sifirlar', () => {
  const doc = loaded('kat1');
  paint(doc, 2);
  doc.analysisState = { editVersion: 3 };
  doc.load('r0002', { width: 4, height: 4, pixels: new Uint8Array(16).fill(FREE), meta: doc.meta });
  assert.equal(doc.analysisState, null);
  assert.equal(doc.isDirty(), false);
  assert.equal(doc.baseRevision, 'r0002');
});

test('yeniden yukleme tuval ofsetini sifirlar', () => {
  const doc = loaded('kat1');
  doc.canvasOffset = { x0: 5, y0: 3 };
  doc.load('r0002', { width: 4, height: 4, pixels: new Uint8Array(16).fill(FREE), meta: doc.meta });
  assert.equal(doc.canvasOffset, null);
});

test('bagli girdi yalniz tum bagli belgelerin tepesindeyse geri alinir', () => {
  const a = loaded('kat1');
  const b = loaded('kat2');
  const docs = new Map([['kat1', a], ['kat2', b]]);
  const link = { id: 'm1', docs: ['kat1', 'kat2'] };
  paint(a, 0, link);
  paint(b, 0, link);
  assert.equal(canUndoLinked(docs, 'kat1'), true);
  paint(b, 1);
  assert.equal(canUndoLinked(docs, 'kat1'), false, 'kat2 tepesi baska islem');
  assert.equal(canUndoLinked(docs, 'kat2'), true);
  b.history.undo(b.grid);
  assert.equal(canUndoLinked(docs, 'kat1'), true);
  assert.equal(canUndoLinked(docs, 'yok'), false);
});
