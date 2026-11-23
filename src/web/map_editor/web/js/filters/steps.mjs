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

/** Adim kayitlari. */
export const STEPS = {
  f2: {
    id: 'f2',
    title: 'F2 · Küçük iz silme',
    help: 'Boş alandaki izole gürültüyü siler. Kümelenen noktalar (masa ayağı) seçili gelmez. K: koruma fırçası.',
    defaults: SPECKLE_DEFAULTS,
    params: [
      { key: 'max_speckle_area_m2', label: 'En büyük iz alanı', unit: 'm²', step: 0.005, min: 0.0025, hint: 'Bundan büyük koyu bileşen iz sayılmaz (duvar, kolon).' },
      { key: 'min_wall_distance_m', label: 'Duvara en az mesafe', unit: 'm', step: 0.05, min: 0.05, hint: 'Duvara bu mesafeden yakın izler aday olmaz.' },
      { key: 'cluster_radius_m', label: 'Küme yarıçapı', unit: 'm', step: 0.1, min: 0.1, hint: 'Bu yarıçap içindeki izler aynı küme sayılır (masa ayağı / insan izi ayrımı).' },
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
    help: 'Duvardaki dar boşlukları kapatır (robotun geçemeyeceği darlıkta); kapılara dokunmaz. Elle: S sanal duvar.',
    defaults: GAP_DEFAULTS,
    params: [
      { key: 'max_gap_m', label: 'En büyük boşluk', unit: 'm', step: 0.05, min: 0.05, hint: 'Kapatılacak en büyük boşluk; ayrıca robot genişliğinden dar olmalı.' },
      { key: 'min_wall_length_m', label: 'En kısa duvar', unit: 'm', step: 0.05, min: 0.1, hint: 'Bundan kısa parçalar duvar sayılmaz.' },
      { key: 'tail_length_m', label: 'Uç yönü uzunluğu', unit: 'm', step: 0.05, min: 0.1, hint: 'Duvar ucunun yönü bu uzunluktan hesaplanır.' },
      { key: 'max_angle_deg', label: 'Hizalanma toleransı', unit: '°', step: 1, min: 1, hint: 'İki duvar ucunun aynı doğrultuda sayılma toleransı.' },
    ],
    categories: { gap: 'Duvar boşluğu' },
    bulk: true,
    needsProfile: true,
    run: findGaps,
  },
  f4: {
    id: 'f4',
    title: 'F4 · Dış sızıntı temizliği',
    help: 'İç alana bağlı olmayan boş bölgeleri unknown yapar. T: iç alan tohumu, D: dış nokta (sızıntı yolu).',
    defaults: LEAK_DEFAULTS,
    params: [
      { key: 'max_open_edge_m', label: 'Açık kenar uyarı sınırı', unit: 'm', step: 0.05, min: 0.05, hint: 'İç alanın unknown\'a açık kenarı bundan uzunsa sarı uyarı verilir.' },
      { key: 'clear_outer_occupied', label: 'Dış dolu yapıları da aday yap', unit: '', type: 'boolean', hint: 'İç alana bitişik olmayan dolu yapıları da aday yapar (varsayılan: korunur).' },
    ],
    categories: { leak: 'Dış boş bölge', outer_occ: 'Dış dolu yapı (varsayılan korunur)' },
    bulk: true,
    run: findLeaks,
  },
  f5: {
    id: 'f5',
    title: 'F5 · İç unknown cep doldurma',
    help: 'Oda içindeki küçük taranmamış lekeleri boş yapar.',
    defaults: POCKET_DEFAULTS,
    params: [
      { key: 'max_pocket_area_m2', label: 'En büyük cep alanı', unit: 'm²', step: 0.05, min: 0.0025, hint: 'Bundan büyük unknown alan cep sayılmaz.' },
      { key: 'min_free_border_ratio', label: 'Sınırda en az boş oranı', unit: '', step: 0.05, min: 0.1, hint: 'Cebin çevresinin en az bu oranı boş olmalı (duvar içi boşluklar elenir).' },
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
