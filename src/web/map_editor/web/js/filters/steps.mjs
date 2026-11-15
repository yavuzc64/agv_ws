// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Filtre adimlari kaydi: baslik, parametre tanimi (metre cinsinden), kategori adlari ve
 * hesap fonksiyonu. Arayuz parametre formunu buradan kurar, worker hesabi buradan calistirir.
 */

import { findGaps, GAP_DEFAULTS } from './gaps.mjs';
import { findLeaks, LEAK_DEFAULTS } from './leaks.mjs';
import { findPockets, POCKET_DEFAULTS } from './pockets.mjs';
import { findSpeckles, SPECKLE_DEFAULTS } from './speckles.mjs';

/** Adim kayitlari; bulk false ise toplu secim dugmesi gosterilmez (F4: bolge bolge karar). */
export const STEPS = {
  f2: {
    id: 'f2',
    title: 'F2 · Küçük iz silme',
    help: 'Boş alandaki izole gürültüyü siler; masa/sandalye ayağı gibi kümelenenler seçili gelmez.',
    defaults: SPECKLE_DEFAULTS,
    params: [
      { key: 'max_speckle_area_m2', label: 'En büyük iz alanı', unit: 'm²', step: 0.005, min: 0.0025 },
      { key: 'min_wall_distance_m', label: 'Duvara en az mesafe', unit: 'm', step: 0.05, min: 0.05 },
      { key: 'cluster_radius_m', label: 'Küme yarıçapı', unit: 'm', step: 0.1, min: 0.1 },
    ],
    categories: {
      furniture: 'Muhtemel mobilya ayağı (korunur)',
      person: 'Muhtemel insan izi',
      single: 'Tekil nokta',
    },
    bulk: true,
    run: findSpeckles,
  },
  f3: {
    id: 'f3',
    title: 'F3 · Duvar boşluğu kapatma',
    help: 'Yalnız robotun geçemeyeceği darlıktaki boşlukları kapatır; kapılara dokunmaz. Elle çizim için Sanal duvar aracı (W).',
    defaults: GAP_DEFAULTS,
    params: [
      { key: 'max_gap_m', label: 'En büyük boşluk', unit: 'm', step: 0.05, min: 0.05 },
      { key: 'min_wall_length_m', label: 'En kısa duvar', unit: 'm', step: 0.05, min: 0.1 },
      { key: 'tail_length_m', label: 'Uç yönü uzunluğu', unit: 'm', step: 0.05, min: 0.1 },
      { key: 'max_angle_deg', label: 'Hizalanma toleransı', unit: '°', step: 1, min: 1 },
    ],
    categories: { gap: 'Duvar boşluğu' },
    bulk: true,
    needsProfile: true,
    run: findGaps,
  },
  f4: {
    id: 'f4',
    title: 'F4 · Dış sızıntı temizliği',
    help: 'İç alana bağlı olmayan boş bölgeleri unknown yapar. İç alanı Tohum aracıyla (S) seç; sızıntı yolu için Dış nokta aracı (O).',
    defaults: LEAK_DEFAULTS,
    params: [
      { key: 'max_open_edge_m', label: 'Açık kenar uyarı sınırı', unit: 'm', step: 0.05, min: 0.05 },
      { key: 'clear_outer_occupied', label: 'Dış dolu yapıları da aday yap', unit: '', type: 'boolean' },
    ],
    categories: { leak: 'Dış boş bölge', outer_occ: 'Dış dolu yapı (varsayılan korunur)' },
    bulk: false,
    run: findLeaks,
  },
  f5: {
    id: 'f5',
    title: 'F5 · İç unknown cep doldurma',
    help: 'Oda ortasındaki küçük taranmamış lekeleri boş yapar. Büyük taranmamış alanlar aday olmaz.',
    defaults: POCKET_DEFAULTS,
    params: [
      { key: 'max_pocket_area_m2', label: 'En büyük cep alanı', unit: 'm²', step: 0.05, min: 0.0025 },
      { key: 'min_free_border_ratio', label: 'Sınırda en az boş oranı', unit: '', step: 0.05, min: 0.1 },
    ],
    categories: { pocket: 'İç unknown cep' },
    bulk: true,
    run: findPockets,
  },
};

/** Adim sirasi (arayuz ve is akisi). */
export const STEP_ORDER = ['f2', 'f3', 'f4', 'f5'];

/** Adimi calistirir; {candidates, extras} verir. Sonuc dizi ise extras bos sayilir. */
export function runStep(stepId, input) {
  const step = STEPS[stepId];
  if (!step) {
    throw new Error(`bilinmeyen adim: ${stepId}`);
  }
  const result = step.run(input);
  return Array.isArray(result) ? { candidates: result, extras: {} } : result;
}
