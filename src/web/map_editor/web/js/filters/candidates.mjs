// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Ortak aday biciimi (F2-F5). Bir aday, birlikte kabul veya reddedilen hucre grubudur ve
 * her hucrenin yeni etiketini tasir. Hicbir adim haritayi kendiliginden degistirmez;
 * kullanici onayindan sonra editor hucreleri yazar.
 */

import { boundsOfIndices } from '../grid.mjs';

/** FNV-1a ile hucre indekslerinin kararli ozetini 8 haneli onaltilik metin olarak verir. */
export function hashIndices(indices) {
  let hash = 0x811c9dc5;
  for (let k = 0; k < indices.length; k++) {
    let value = indices[k];
    for (let byte = 0; byte < 4; byte++) {
      hash ^= value & 0xff;
      hash = Math.imul(hash, 0x01000193);
      value >>>= 8;
    }
  }
  return (hash >>> 0).toString(16).padStart(8, '0');
}

/**
 * Aday uretir. newLabels hucre basina yeni etiket (L_OCC / L_FREE / L_UNK); tek sayi
 * verilirse tum hucreler icin kullanilir. Kimlik adim ve hucre kumesinden turetilir; boylece
 * ayni aday tekrar hesaplaninca ayni kimligi alir (kabul / ret kaydi icin).
 */
export function makeCandidate({
  step, category, indices, newLabels, width, resolution, defaultSelected = true, features = {},
}) {
  const sorted = Int32Array.from(indices).sort();
  const labels = typeof newLabels === 'number'
    ? new Uint8Array(sorted.length).fill(newLabels)
    : Uint8Array.from(newLabels);
  return {
    id: `${step}-${hashIndices(sorted)}`,
    step,
    category,
    indices: sorted,
    newLabels: labels,
    count: sorted.length,
    area_m2: sorted.length * resolution * resolution,
    bbox: boundsOfIndices(sorted, width),
    defaultSelected,
    features,
  };
}

/** Adaylarda koruma maskesine dokunan en az bir hucresi olani eler. */
export function dropProtected(candidates, protect) {
  if (!protect) {
    return candidates;
  }
  return candidates.filter((candidate) => {
    for (const index of candidate.indices) {
      if (protect[index]) {
        return false;
      }
    }
    return true;
  });
}

/** Adaylarin yeni etiketlerini etiket dizisinin kopyasina uygular (onizleme ve testler icin). */
export function applyToLabels(labels, candidates) {
  const result = Uint8Array.from(labels);
  for (const candidate of candidates) {
    candidate.indices.forEach((index, k) => {
      result[index] = candidate.newLabels[k];
    });
  }
  return result;
}
