// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F1: robot / Nav2 profili. Sunucu param dosyasindan ham alanlari cikarir; bu modul
 * footprint'ten turetilen degerleri hesaplar. Hicbir varsayilan deger uydurulmaz: eksik
 * alan null kalir ve bagli ozellikler kapanir (missing listesi neyin eksik oldugunu soyler).
 */

/** Ham profildeki alan adlari (Nav2 parametre adlariyla ayni). */
export const RAW_FIELDS = [
  'footprint', 'robot_radius', 'inflation_radius', 'cost_scaling_factor',
  'track_unknown_space', 'unknown_cost_value', 'lethal_cost_threshold', 'allow_unknown',
];

/** Bos ham profil. */
export function emptyRawProfile() {
  return Object.fromEntries(RAW_FIELDS.map((name) => [name, null]));
}

/** Noktanin (0, 0) uzakligi bir dogru parcasina [m]. */
function originToSegment([ax, ay], [bx, by]) {
  const dx = bx - ax;
  const dy = by - ay;
  const lengthSquared = dx * dx + dy * dy;
  const t = lengthSquared === 0 ? 0 : Math.max(0, Math.min(1, -(ax * dx + ay * dy) / lengthSquared));
  return Math.hypot(ax + t * dx, ay + t * dy);
}

/** Footprint'in gecerli (en az 3 sonlu koseli) olup olmadigini soyler. */
function isValidFootprint(footprint) {
  return Array.isArray(footprint) && footprint.length >= 3
    && footprint.every((p) => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite));
}

/** Ham profilden turetilmis degerleri ve eksik alan listesini hesaplar. */
export function deriveProfile(raw) {
  const missing = [];
  let inscribed = null;
  let circumscribed = null;
  let length = null;
  if (isValidFootprint(raw.footprint)) {
    const points = raw.footprint;
    inscribed = Math.min(...points.map((p, i) => originToSegment(p, points[(i + 1) % points.length])));
    circumscribed = Math.max(...points.map(([x, y]) => Math.hypot(x, y)));
    const xs = points.map((p) => p[0]);
    length = Math.max(...xs) - Math.min(...xs);
  } else if (Number.isFinite(raw.robot_radius) && raw.robot_radius > 0) {
    inscribed = raw.robot_radius;
    circumscribed = raw.robot_radius;
    length = 2 * raw.robot_radius;
  } else {
    missing.push('footprint veya robot_radius');
  }
  const hasTracking = typeof raw.track_unknown_space === 'boolean';
  const hasAllow = typeof raw.allow_unknown === 'boolean';
  if (!hasTracking) {
    missing.push('track_unknown_space');
  }
  if (!hasAllow) {
    missing.push('allow_unknown');
  }
  const unknownIsObstacle = hasTracking && hasAllow
    ? raw.track_unknown_space && !raw.allow_unknown : null;
  const hasInflation = Number.isFinite(raw.inflation_radius) && Number.isFinite(raw.cost_scaling_factor);
  if (!hasInflation) {
    missing.push('inflation_radius ve cost_scaling_factor (costmap onizlemesi icin)');
  }
  return {
    raw,
    inscribed_radius_m: inscribed,
    circumscribed_radius_m: circumscribed,
    robot_min_width_m: inscribed === null ? null : 2 * inscribed,
    robot_length_m: length,
    unknown_is_obstacle: unknownIsObstacle,
    can_reach: inscribed !== null && unknownIsObstacle !== null,
    can_costmap: inscribed !== null && hasInflation,
    missing,
  };
}
