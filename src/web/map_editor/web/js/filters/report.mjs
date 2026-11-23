// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F6 + F7 birlesik rapor: worker ve testler ayni giris noktasini kullanir.
 * Orijinal (baseline) analizi ayri hesaplanip onbellege alinabilir (computeBaseline).
 */

import { analyzeReachability, REACH_DEFAULTS } from './reachability.mjs';
import { labelsFromPixels } from './labels.mjs';
import { buildReport, compareLabels, markAccessLoss, wallMetrics } from './safety.mjs';

/** Profil F6 icin yeterli degilse hangi alanlarin eksik oldugunu soyleyen bir hata atar. */
function requireProfile(profile) {
  if (!profile || !profile.can_reach) {
    throw new Error(`robot profili eksik: ${profile ? profile.missing.join(', ') : 'profil yok'}`);
  }
}

/** Orijinal harita icin etiketleri ve F6 sonucunu hesaplar. */
export function computeBaseline({ pixels, meta, width, height, profile, params }) {
  requireProfile(profile);
  const labels = labelsFromPixels(pixels, meta);
  const reach = analyzeReachability({
    labels, width, height, resolution: meta.resolution, profile, params,
  });
  return { labels, reach };
}

/**
 * Duzenlenmis harita icin tam raporu uretir. baseline computeBaseline ciktisidir.
 * Donus: report, overlay (OV kodlari, erisim kaybi dahil), diff (DIFF kodlari), cost.
 */
export function computeReport({ pixels, meta, width, height, profile, params, baseline, seeds }) {
  requireProfile(profile);
  const labels = labelsFromPixels(pixels, meta);
  const reach = analyzeReachability({
    labels, width, height, resolution: meta.resolution, profile, params, seeds,
  });
  const { diff, counts } = compareLabels(baseline.labels, labels);
  const lostCells = markAccessLoss(baseline.labels, baseline.reach.main, reach.main, reach.overlay);
  const wall = wallMetrics(baseline.labels, labels, diff, width, height, meta.resolution);
  const minRegion = { ...REACH_DEFAULTS, ...params }.min_region_area_m2;
  const report = buildReport({
    stats: reach.stats,
    baseStats: baseline.reach.stats,
    counts,
    wall,
    accessLossM2: lostCells * meta.resolution * meta.resolution,
    resolution: meta.resolution,
    minRegionM2: minRegion,
  });
  return { report, overlay: reach.overlay, diff, cost: reach.cost };
}
