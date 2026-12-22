// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Analiz penceresi: F6/F7 hesabi tum izgara yerine "bilinen alan + pay" dikdortgeninde yapilir.
 *
 * Neden: bilinmeyen hucreler engel sayilmiyorsa (allow_unknown) haritanin dev bilinmeyen kenari
 * "gecilebilir" olur ve iskelet cikarimi (iterasyon sayisi acik alanin yaricapiyla artar) 4000 x 4000
 * haritada dakikalar surer [ULCULDU: gercek harita 4000 x 4000'in kosesinde > 4 dk]. Bilinmeyen
 * kenar bilgi tasimaz. Pay, esiklerden (inscribed + marjlar, inflation) buyuk secildigi icin
 * bilinen hucrelerin sonucu degismez; test bunu pencere kapali sonucla karsilastirir.
 * Tek fark bilgi amacli "ana bolge alani"dir: pencere icindeki alan sayilir (ana bolgeye bagli
 * bilinmeyen dis kenar pay kadar kisilir).
 */

import { L_UNK, labelsFromPixels } from './labels.mjs';
import { buildCostmap } from './costmap.mjs';
import { computeBaseline, computeReport } from './report.mjs';

/** Bilinen alanin etrafindaki pay [m]; en buyuk esik (inflation ~0.65 m, marjlar) ustundedir. */
export const WINDOW_MARGIN_M = 2.0;

/** Etiketlerde bilinmeyen olmayan hucrelerin sinir kutusu + pay (izgaraya kirpilir); bilinen yoksa null. */
export function knownWindow(labels, width, height, marginCells) {
  let x0 = Infinity;
  let y0 = Infinity;
  let x1 = -Infinity;
  let y1 = -Infinity;
  for (let y = 0; y < height; y++) {
    const row = y * width;
    for (let x = 0; x < width; x++) {
      if (labels[row + x] !== L_UNK) {
        if (x < x0) x0 = x;
        if (x > x1) x1 = x;
        if (y < y0) y0 = y;
        if (y > y1) y1 = y;
      }
    }
  }
  if (x1 < 0) {
    return null;
  }
  const left = Math.max(0, x0 - marginCells);
  const top = Math.max(0, y0 - marginCells);
  const right = Math.min(width - 1, x1 + marginCells);
  const bottom = Math.min(height - 1, y1 + marginCells);
  return { x0: left, y0: top, width: right - left + 1, height: bottom - top + 1 };
}

/** Iki pencerenin birlesimi (a veya b null olabilir). */
export function unionWindows(a, b) {
  if (!a) return b;
  if (!b) return a;
  const x0 = Math.min(a.x0, b.x0);
  const y0 = Math.min(a.y0, b.y0);
  const x1 = Math.max(a.x0 + a.width, b.x0 + b.width);
  const y1 = Math.max(a.y0 + a.height, b.y0 + b.height);
  return { x0, y0, width: x1 - x0, height: y1 - y0 };
}

/** outer, inner pencereyi tamamen kapsiyor mu. */
export function containsWindow(outer, inner) {
  return inner.x0 >= outer.x0 && inner.y0 >= outer.y0
    && inner.x0 + inner.width <= outer.x0 + outer.width
    && inner.y0 + inner.height <= outer.y0 + outer.height;
}

/** Tam boyutlu diziden pencereyi kirpar. */
export function cropArray(array, fullWidth, window) {
  const out = new array.constructor(window.width * window.height);
  for (let y = 0; y < window.height; y++) {
    const start = (window.y0 + y) * fullWidth + window.x0;
    out.set(array.subarray(start, start + window.width), y * window.width);
  }
  return out;
}

/** Pencere boyutlu diziyi tam boyuta acar; disarisi fillValue (varsayilan 0). */
export function expandArray(array, window, fullWidth, fullHeight, fillValue = 0) {
  const out = new array.constructor(fullWidth * fullHeight);
  if (fillValue !== 0) {
    out.fill(fillValue);
  }
  for (let y = 0; y < window.height; y++) {
    out.set(array.subarray(y * window.width, (y + 1) * window.width),
      (window.y0 + y) * fullWidth + window.x0);
  }
  return out;
}

/** Mesaji pencereye kirpar (pixels, width, height degisir). */
function cropMessage(message, window) {
  return {
    ...message, pixels: cropArray(message.pixels, message.width, window),
    width: window.width, height: window.height,
  };
}

/** Pencereli F6/F7 hesabi: harita basina baseline onbellegi tutar. */
export class WindowedAnalysis {
  /** Bos onbellekle baslar. */
  constructor() {
    this.entries = new Map();
  }

  /** Orijinal haritayi pencereli baseline olarak hesaplar ve onbellege alir; baseline istatistiklerini verir. */
  baseline(key, message) {
    const marginCells = Math.ceil(WINDOW_MARGIN_M / message.meta.resolution);
    const labels = labelsFromPixels(message.pixels, message.meta);
    const window = knownWindow(labels, message.width, message.height, marginCells)
      ?? { x0: 0, y0: 0, width: 1, height: 1 };
    const baseline = computeBaseline(cropMessage(message, window));
    this.entries.set(key, { window, baseline, baseMessage: message });
    return baseline.reach.stats;
  }

  /** Duzenlenmis haritanin raporu; pencere buyumesi gerekirse baseline yeniden kurulur. */
  report(key, message) {
    const entry = this.entries.get(key);
    if (!entry) {
      throw new Error('once baseline hesaplanmali');
    }
    const marginCells = Math.ceil(WINDOW_MARGIN_M / message.meta.resolution);
    const current = knownWindow(labelsFromPixels(message.pixels, message.meta),
      message.width, message.height, marginCells);
    if (current && !containsWindow(entry.window, current)) {
      // Duzenleme bilinen alani pencere disina tasidi: pencere buyutulur, baseline ona gore yenilenir.
      entry.window = unionWindows(entry.window, current);
      entry.baseline = computeBaseline(cropMessage(entry.baseMessage, entry.window));
    }
    const { window } = entry;
    const result = computeReport({ ...cropMessage(message, window), baseline: entry.baseline });
    const expand = (array, fill = 0) => (array
      ? expandArray(array, window, message.width, message.height, fill) : array);
    // Pencere disi hucreler bilinmeyen ve engelden uzaktir: maliyetleri o hucrenin maliyetidir.
    const outsideCost = result.cost
      ? buildCostmap(new Float32Array([1e6]), new Uint8Array([L_UNK]), message.profile)[0] : 0;
    return {
      report: result.report, overlay: expand(result.overlay), diff: expand(result.diff),
      cost: expand(result.cost, outsideCost),
    };
  }
}
