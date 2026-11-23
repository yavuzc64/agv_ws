// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Analiz worker'i: agir hesaplar arayuzu dondurmasin diye ayri is parcaciginda calisir.
 * Mesaj: {id, type, ...}; cevap: {id, ok, result} veya {id, ok: false, error}.
 * Turler: baseline (orijinal haritayi mapKey ile onbellege alir), report (F6 + F7 raporu),
 * candidates (F2-F5 aday listesi; step, params, protect, seeds, outsideSeeds alir).
 */

import { labelsFromPixels } from './labels.mjs';
import { WindowedAnalysis } from './window.mjs';
import { runStep } from './steps.mjs';

/** Harita basina pencereli F6/F7 hesabi ve baseline onbellegi (mapKey ile); birden cok acik harita icin. */
const analysis = new WindowedAnalysis();

/** mapKey verilmediyse kullanilan anahtar. */
const DEFAULT_KEY = 'default';

/** Mesaj turune gore isi yapar; transfer edilecek tamponlari da verir. */
function handle(message) {
  if (message.type === 'baseline') {
    return { result: { stats: analysis.baseline(message.mapKey ?? DEFAULT_KEY, message) }, transfer: [] };
  }
  if (message.type === 'report') {
    const { report, overlay, diff, cost } = analysis.report(message.mapKey ?? DEFAULT_KEY, message);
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
