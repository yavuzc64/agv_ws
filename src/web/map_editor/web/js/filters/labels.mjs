// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Piksel degerlerini map_server trinary mantigiyla dolu / bos / bilinmeyen etiketine cevirir.
 * Editor haritalari negate 0 ile tutar (map_files.py), bu yuzden p = (255 - v) / 255.
 * DOGRULANDI (2026-11-15): Jazzy nav2_map_server'a 0-255 arasi 256 degerlik PGM yuklendi,
 * /map ciktisi bu tabloyla hucre hucre ayni cikti (0 fark). Esikler p > occupied_thresh dolu,
 * p < free_thresh bos; kalan unknown.
 */

/** Dolu etiketi. */
export const L_OCC = 0;
/** Bos etiketi. */
export const L_FREE = 1;
/** Bilinmeyen etiketi. */
export const L_UNK = 2;

/** Etiketlerin arayuz adlari. */
export const LABEL_NAMES = ['Dolu', 'Boş', 'Bilinmeyen'];

/** Haritadaki bir hucrenin etiketine karsilik gelen varsayilan piksel degerleri. */
export const DEFAULT_VALUES = [0, 254, 205];

/** 256 degerlik pikselden etikete donusum tablosu uretir. */
export function buildLabelLut(meta) {
  const lut = new Uint8Array(256);
  for (let value = 0; value < 256; value++) {
    const probability = (255 - value) / 255;
    if (probability > meta.occupied_thresh) {
      lut[value] = L_OCC;
    } else if (probability < meta.free_thresh) {
      lut[value] = L_FREE;
    } else {
      lut[value] = L_UNK;
    }
  }
  return lut;
}

/** Piksel dizisini etiket dizisine cevirir. */
export function labelsFromPixels(pixels, meta) {
  const lut = buildLabelLut(meta);
  const labels = new Uint8Array(pixels.length);
  for (let i = 0; i < pixels.length; i++) {
    labels[i] = lut[pixels[i]];
  }
  return labels;
}

/** Her etiket icin haritada en sik kullanilan piksel degerini verir; hic yoksa varsayilan. */
export function representativeValues(pixels, labels) {
  const counts = [new Uint32Array(256), new Uint32Array(256), new Uint32Array(256)];
  for (let i = 0; i < pixels.length; i++) {
    counts[labels[i]][pixels[i]] += 1;
  }
  return counts.map((histogram, label) => {
    let best = -1;
    let bestCount = 0;
    for (let value = 0; value < 256; value++) {
      if (histogram[value] > bestCount) {
        best = value;
        bestCount = histogram[value];
      }
    }
    return best < 0 ? DEFAULT_VALUES[label] : best;
  });
}

/**
 * Editorun cizdigi 0 / 254 / 205 degerlerinin etiketlerinin beklendigi gibi oldugunu denetler.
 * Esikler alisilmadik ayarlandiysa filtreler guvenle calisamaz; false doner.
 */
export function hasCanonicalValues(meta) {
  const lut = buildLabelLut(meta);
  return lut[DEFAULT_VALUES[L_OCC]] === L_OCC && lut[DEFAULT_VALUES[L_FREE]] === L_FREE
    && lut[DEFAULT_VALUES[L_UNK]] === L_UNK;
}

/** Metreyi hucre sayisina cevirir (en yakin tam sayi). */
export function metersToCells(meters, resolution) {
  return Math.round(meters / resolution);
}

/** Alani [m2] hucre sayisina cevirir. */
export function areaToCells(areaM2, resolution) {
  return areaM2 / (resolution * resolution);
}
