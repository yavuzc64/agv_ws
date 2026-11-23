// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Analiz katmanlari: F6 uyari kodlari, F7 fark ve costmap, F2-F5 aday hucreleri.
 * Tum katmanlar harita boyutunda tek canvas'a bir kez boyanir; kamera hareketinde
 * tarayicinin CSS donusumuyle (view.mjs) birlikte tasinir, her karede yeniden cizilmez.
 */

import { DIFF } from '../filters/safety.mjs';
import { OV } from '../filters/reachability.mjs';

/** Little-endian RGBA piksel kelimesi uretir. */
function rgba(r, g, b, a) {
  return ((a << 24) | (b << 16) | (g << 8) | r) >>> 0;
}

/** Sinirdaki bos hucrelere de yazilan (1 hucre kalinlikli) iskelet kodlari. */
const THICKEN = new Set([OV.HIGHCOST, OV.NARROW, OV.DEADEND]);

const OV_COLORS = {
  [OV.NOTURN]: rgba(251, 191, 36, 60),
  [OV.HIGHCOST]: rgba(251, 146, 60, 170),
  [OV.NARROW]: rgba(250, 204, 21, 230),
  [OV.UNREACHABLE]: rgba(239, 68, 68, 120),
  [OV.ACCESS_LOSS]: rgba(239, 68, 68, 200),
  [OV.DEADEND]: rgba(217, 70, 239, 240),
};

const OV_FLAG = {
  [OV.NOTURN]: 'noturn', [OV.HIGHCOST]: 'high_cost', [OV.NARROW]: 'narrow',
  [OV.UNREACHABLE]: 'unreachable', [OV.ACCESS_LOSS]: 'access_loss', [OV.DEADEND]: 'dead_end',
};

const DIFF_COLORS = {
  [DIFF.ADDED_OCC]: rgba(34, 197, 94, 230),
  [DIFF.REMOVED_OCC]: rgba(239, 68, 68, 230),
  [DIFF.FREE_TO_UNK]: rgba(148, 163, 184, 200),
  [DIFF.UNK_TO_FREE]: rgba(59, 130, 246, 200),
};

/** Aday kategorilerinin renkleri (F2: ayak mavi, insan izi turuncu, tekil kirmizi). */
export const CANDIDATE_COLORS = {
  furniture: rgba(59, 130, 246, 220),
  person: rgba(249, 115, 22, 220),
  single: rgba(239, 68, 68, 220),
  gap: rgba(34, 197, 94, 220),
  leak: rgba(148, 163, 184, 200),
  pocket: rgba(168, 85, 247, 220),
  default: rgba(56, 189, 248, 220),
};

/** Koruma fircasi rengi. */
const PROTECT_COLOR = rgba(34, 197, 94, 90);

/** Isaret renkleri. */
export const MARK_COLORS = {
  leak: rgba(34, 211, 238, 255),
  edge: rgba(250, 204, 21, 255),
  seed: rgba(34, 211, 238, 255),
  outside: rgba(217, 70, 239, 255),
};

/** Secili adayin vurgu rengi. */
const SELECTED_COLOR = rgba(255, 255, 255, 255);

/** Costmap degerini isi rengine cevirir (0 saydam). */
function costColor(cost) {
  if (cost === 0 || cost === 255) {
    return 0;
  }
  if (cost >= 254) return rgba(239, 68, 68, 150);
  if (cost === 253) return rgba(249, 115, 22, 140);
  const t = cost / 252;
  return rgba(Math.round(40 + 215 * t), Math.round(120 + 90 * (1 - Math.abs(t - 0.5) * 2)),
    Math.round(255 * (1 - t)), 90);
}

/** Harita boyutlu analiz canvas'i. */
export class AnalysisOverlay {
  /** Canvas'i kaba ekler; boyut setSize ile verilir. */
  constructor(layer) {
    this.layer = layer;
    this.canvas = document.createElement('canvas');
    this.canvas.className = 'map-tile analysis-canvas';
    layer.replaceChildren(this.canvas);
    this.context = this.canvas.getContext('2d');
    this.width = 0;
    this.height = 0;
    this.data = { overlay: null, diff: null, cost: null };
    this.candidates = [];
    this.marks = [];
    this.protect = null;
    this.flags = {};
    this.queued = false;
  }

  /** Harita boyutuna gore canvas'i kurar ve eski verileri atar. */
  setSize(width, height) {
    this.width = width;
    this.height = height;
    this.canvas.width = width;
    this.canvas.height = height;
    this.canvas.style.width = `${width}px`;
    this.canvas.style.height = `${height}px`;
    this.data = { overlay: null, diff: null, cost: null };
    this.candidates = [];
    this.schedule();
  }

  /** Worker sonucunu (OV, fark, costmap dizileri) yerlestirir. */
  setData(data) {
    this.data = data;
    this.schedule();
  }

  /** Aday listesini ({indices, category, selected}) yerlestirir. */
  setCandidates(candidates) {
    this.candidates = candidates;
    this.schedule();
  }

  /** Ek isaretler ([{indices, color, radius}]): sizinti yolu, acik kenar, tohumlar. */
  setMarks(marks) {
    this.marks = marks;
    this.schedule();
  }

  /** Koruma maskesini (Uint8Array veya null) yerlestirir. */
  setProtect(mask) {
    this.protect = mask;
    this.schedule();
  }

  /** Hangi katmanlarin gorunecegini ayarlar. */
  setFlags(flags) {
    this.flags = flags;
    this.schedule();
  }

  /** Boyamayi bir sonraki animasyon karesine birlestirir. */
  schedule() {
    if (this.queued) {
      return;
    }
    this.queued = true;
    requestAnimationFrame(() => {
      this.queued = false;
      this.paint();
    });
  }

  /** Tum katmanlari tek ImageData'ya birlestirip canvas'a yazar. */
  paint() {
    if (!this.width) {
      return;
    }
    const image = new ImageData(this.width, this.height);
    const words = new Uint32Array(image.data.buffer);
    const { overlay, diff, cost } = this.data;
    if (cost && this.flags.cost) {
      for (let i = 0; i < cost.length; i++) words[i] = costColor(cost[i]);
    }
    if (overlay) {
      this.paintReport(words, overlay);
    }
    if (diff && this.flags.diff) {
      for (let i = 0; i < diff.length; i++) {
        if (diff[i]) words[i] = DIFF_COLORS[diff[i]];
      }
    }
    if (this.protect) {
      for (let i = 0; i < this.protect.length; i++) {
        if (this.protect[i]) words[i] = PROTECT_COLOR;
      }
    }
    if (this.flags.candidates !== false) {
      this.paintCandidates(words);
    }
    this.paintMarks(words);
    this.context.putImageData(image, 0, 0);
  }

  /** F6 kodlarini, ince cizgi kodlarini kalinlastirarak boyar. */
  paintReport(words, overlay) {
    const { width, height } = this;
    for (let code = OV.NOTURN; code <= OV.DEADEND; code++) {
      if (!this.flags[OV_FLAG[code]]) {
        continue;
      }
      const color = OV_COLORS[code];
      const thick = THICKEN.has(code);
      for (let i = 0; i < overlay.length; i++) {
        if (overlay[i] !== code) {
          continue;
        }
        words[i] = color;
        if (thick) {
          const x = i % width;
          if (x > 0 && !words[i - 1]) words[i - 1] = color;
          if (x < width - 1 && !words[i + 1]) words[i + 1] = color;
          if (i >= width && !words[i - width]) words[i - width] = color;
          if (i + width < width * height && !words[i + width]) words[i + width] = color;
        }
      }
    }
  }

  /** Isaretleri (yarica p kare) boyar; tek hucreli isaretler gorunsun diye buyutulur. */
  paintMarks(words) {
    const { width, height } = this;
    for (const mark of this.marks) {
      const radius = mark.radius ?? 0;
      for (const index of mark.indices) {
        const cx = index % width;
        const cy = (index - cx) / width;
        for (let y = Math.max(0, cy - radius); y <= Math.min(height - 1, cy + radius); y++) {
          for (let x = Math.max(0, cx - radius); x <= Math.min(width - 1, cx + radius); x++) {
            words[y * width + x] = mark.color;
          }
        }
      }
    }
  }

  /** Aday hucrelerini kategorisine gore boyar; secili olanlarin kenari beyaz vurgulanir. */
  paintCandidates(words) {
    const { width, height } = this;
    for (const candidate of this.candidates) {
      const color = CANDIDATE_COLORS[candidate.category] ?? CANDIDATE_COLORS.default;
      for (const index of candidate.indices) {
        words[index] = color;
      }
      if (!candidate.selected) {
        continue;
      }
      for (const index of candidate.indices) {
        const x = index % width;
        const neighbors = [x > 0 ? index - 1 : -1, x < width - 1 ? index + 1 : -1,
          index >= width ? index - width : -1, index + width < width * height ? index + width : -1];
        for (const neighbor of neighbors) {
          if (neighbor >= 0 && !words[neighbor]) words[neighbor] = SELECTED_COLOR;
        }
      }
    }
  }
}
