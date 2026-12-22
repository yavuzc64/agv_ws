// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Iki haritaya birden cizim (DOM'suz): etkin haritaya yazilan her hucre, hizalama donusumuyle
 * referans haritanin ilgili hucresine de yazilir. EditRecorder ile ayni arayuzu sunar
 * (raster fonksiyonlari ve araclar fark etmez); iki ayri geri alinabilir girdi uretir.
 */

import { applyTransform } from './transform2d.mjs';

/** Ornekleme: donme varsa hucre merkezinin yani sira 2x2 alt ornek yazilir (delik kalmasin). */
const SUBSAMPLE_OFFSET = 0.25;
/** Donme bu degerin altindaysa (rad) ve oteleme tamsayiysa eslesme birebirdir. */
const EXACT_EPSILON = 1e-9;

/** Etkin ve referans izgaraya es zamanli yazan kaydedici. */
export class MirrorRecorder {
  /**
   * primary: etkin harita EditRecorder'i; secondary: referans harita EditRecorder'i;
   * toRef: etkin hucre -> referans hucre donusumu; targetDoc: referans belge.
   */
  constructor(primary, secondary, toRef, targetDoc) {
    this.primary = primary;
    this.secondary = secondary;
    this.toRef = toRef;
    this.targetDoc = targetDoc;
    this.grid = primary.grid;
    this.exact = Math.abs(toRef.theta) < EXACT_EPSILON
      && Math.abs(toRef.tx - Math.round(toRef.tx)) < EXACT_EPSILON
      && Math.abs(toRef.ty - Math.round(toRef.ty)) < EXACT_EPSILON;
  }

  /** Hucreyi etkin haritaya ve referanstaki karsiligina yazar. */
  set(x, y, value) {
    this.primary.set(x, y, value);
    if (this.exact) {
      this.secondary.set(x + Math.round(this.toRef.tx), y + Math.round(this.toRef.ty), value);
      return;
    }
    const offsets = [[0, 0], [-SUBSAMPLE_OFFSET, -SUBSAMPLE_OFFSET], [SUBSAMPLE_OFFSET, -SUBSAMPLE_OFFSET],
      [-SUBSAMPLE_OFFSET, SUBSAMPLE_OFFSET], [SUBSAMPLE_OFFSET, SUBSAMPLE_OFFSET]];
    for (const [ox, oy] of offsets) {
      const point = applyTransform(this.toRef, x + 0.5 + ox, y + 0.5 + oy);
      this.secondary.set(Math.floor(point.x), Math.floor(point.y), value);
    }
  }

  /** Etkin haritanin ekranda yenilenecek dikdortgeni. */
  takeDirty() {
    return this.primary.takeDirty();
  }

  /** Referans haritanin ekranda yenilenecek dikdortgeni. */
  takeSecondaryDirty() {
    return this.secondary.takeDirty();
  }

  /** Etkin harita girdisi. */
  finish(operation) {
    return this.primary.finish(operation);
  }

  /** Referans harita girdisi. */
  finishSecondary(operation) {
    return this.secondary.finish({ ...operation, mirrored_from: operation && operation.tool });
  }
}
