// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Analiz worker'i: agir hesaplar arayuzu dondurmasin diye ayri is parcaciginda calisir.
 * Mesaj: {id, type, ...}; cevap: {id, ok, result} veya {id, ok: false, error}.
 * Turler: baseline (orijinal haritayi onbellege alir), report (F6 + F7 raporu),
 * candidates (F2-F5 aday listesi; step, params, protect, seeds, outsideSeeds alir).
 */

import { labelsFromPixels } from './labels.mjs';
import { computeBaseline, computeReport } from './report.mjs';
import { runStep } from './steps.mjs';

let baseline = null;

/** Mesaj turune gore isi yapar; transfer edilecek tamponlari da verir. */
function handle(message) {
  if (message.type === 'baseline') {
    baseline = computeBaseline(message);
    return { result: { stats: baseline.reach.stats }, transfer: [] };
  }
  if (message.type === 'report') {
    if (!baseline) {
      throw new Error('once baseline hesaplanmali');
    }
    const { report, overlay, diff, cost } = computeReport({ ...message, baseline });
    const transfer = [overlay.buffer, diff.buffer];
    if (cost) {
      transfer.push(cost.buffer);
    }
    return { result: { report, overlay, diff, cost }, transfer };
  }
  if (message.type === 'candidates') {
    const input = {
      ...message,
      labels: labelsFromPixels(message.pixels, message.meta),
      resolution: message.meta.resolution,
    };
    return { result: runStep(message.step, input), transfer: [] };
  }
  throw new Error(`bilinmeyen is: ${message.type}`);
}

self.onmessage = (event) => {
  const { id } = event.data;
  try {
    const { result, transfer } = handle(event.data);
    self.postMessage({ id, ok: true, result }, transfer);
  } catch (error) {
    self.postMessage({ id, ok: false, error: String(error && error.message ? error.message : error) });
  }
};
