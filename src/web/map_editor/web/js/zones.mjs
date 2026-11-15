// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Bolge katmanlari modeli (DOM'suz). Bolgeler map cercevesinde metre cinsinden
 * cokgenlerdir; sunucudaki map_editor/core/zones.py ile ayni belge bicimi:
 *   {version, frame: 'map', layers: [{id, name, color, mask_value, visible, properties,
 *     zones: [{id, name, polygon: [[x, y], ...], properties}]}]}
 * Katmanlarin anlami sabit degildir; sablonlar yalnizca baslangic onerisidir.
 */

/** Yeni katman sablonlari: ad, renk, maske degeri (0-100) ve ozellikler. */
export const LAYER_PRESETS = [
  { key: 'keepout', name: 'Girilmez bölge', color: '#ef4444', maskValue: 100,
    properties: { purpose: 'keepout' } },
  { key: 'safe', name: 'Güvenli bölge', color: '#22c55e', maskValue: 100,
    properties: { purpose: 'safe' } },
  { key: 'slow', name: 'Yavaş bölge', color: '#f59e0b', maskValue: 50,
    properties: { purpose: 'speed_limit', speed_percent: 50 } },
  { key: 'custom', name: 'Özel bölge', color: '#3b82f6', maskValue: 100, properties: {} },
];

/** Katman kimligi en fazla bu uzunlukta olur (sunucu kurali). */
const MAX_LAYER_ID_LENGTH = 48;

/** Turkce harflerin ASCII karsiliklari (katman kimligi dosya adi olur). */
const ASCII_MAP = { ç: 'c', ğ: 'g', ı: 'i', ö: 'o', ş: 's', ü: 'u', â: 'a', î: 'i', û: 'u' };

/** Bos bolge belgesi verir. */
export function emptyZones() {
  return { version: 1, frame: 'map', layers: [] };
}

/** Belgenin derin kopyasini verir (gecmis anlik goruntuleri icin). */
export function cloneZones(zones) {
  return JSON.parse(JSON.stringify(zones));
}

/** Addan benzersiz, dosya adina uygun katman kimligi uretir. */
export function makeLayerId(name, existingIds) {
  const lowered = name.toLocaleLowerCase('tr-TR');
  const ascii = [...lowered].map((char) => ASCII_MAP[char] ?? char).join('');
  let base = ascii.replace(/[^a-z0-9]+/g, '_').replace(/^_+|_+$/g, '');
  if (!/^[a-z0-9]/.test(base)) {
    base = `katman_${base}`.replace(/_+$/, '');
  }
  base = base.slice(0, MAX_LAYER_ID_LENGTH - 4) || 'katman';
  let candidate = base;
  for (let k = 2; existingIds.includes(candidate); k++) {
    candidate = `${base}_${k}`;
  }
  return candidate;
}

/** Katman icinde benzersiz bolge kimligi uretir. */
export function makeZoneId(layer) {
  const used = new Set(layer.zones.map((zone) => zone.id));
  let k = layer.zones.length + 1;
  while (used.has(`z${k}`)) {
    k++;
  }
  return `z${k}`;
}

/** Ozellik metnini degere cevirir: sayi, true/false veya metin. */
export function parsePropertyValue(text) {
  const trimmed = String(text).trim();
  if (trimmed === 'true' || trimmed === 'false') {
    return trimmed === 'true';
  }
  if (trimmed !== '' && Number.isFinite(Number(trimmed))) {
    return Number(trimmed);
  }
  return trimmed;
}

/** Noktanin cokgen icinde olup olmadigini cift-tek kuraliyla soyler. */
export function pointInPolygon(point, polygon) {
  // Isin atma: noktadan saga giden yatay isinin kac kenari kestigi sayilir; tek ise iceride.
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
    const [xi, yi] = polygon[i];
    const [xj, yj] = polygon[j];
    if ((yi > point[1]) !== (yj > point[1])
        && point[0] < ((xj - xi) * (point[1] - yi)) / (yj - yi) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

/** Noktaya en yakin cokgen kenarinin indeksini ve uzakligini verir (kenar k: k -> k+1). */
export function nearestEdge(point, polygon) {
  // Nokta-dogru parcasi uzakligi: nokta kenar dogrultusuna izdusurulur, parametre
  // [0, 1] araligina kirpilir ve o noktaya uzaklik alinir.
  let best = { index: -1, distance: Infinity, t: 0 };
  for (let k = 0; k < polygon.length; k++) {
    const [ax, ay] = polygon[k];
    const [bx, by] = polygon[(k + 1) % polygon.length];
    const dx = bx - ax;
    const dy = by - ay;
    const lengthSquared = dx * dx + dy * dy;
    const t = lengthSquared === 0 ? 0
      : Math.max(0, Math.min(1, ((point[0] - ax) * dx + (point[1] - ay) * dy) / lengthSquared));
    const distance = Math.hypot(point[0] - (ax + t * dx), point[1] - (ay + t * dy));
    if (distance < best.distance) {
      best = { index: k, distance, t };
    }
  }
  return best;
}

/** Ustten alta (cizim sirasinin tersi) gorunur katmanlarda noktayi iceren bolgeyi bulur. */
export function hitTestZone(zones, point) {
  for (let l = zones.layers.length - 1; l >= 0; l--) {
    const layer = zones.layers[l];
    if (layer.visible === false) {
      continue;
    }
    for (let z = layer.zones.length - 1; z >= 0; z--) {
      if (pointInPolygon(point, layer.zones[z].polygon)) {
        return { layerId: layer.id, zoneId: layer.zones[z].id };
      }
    }
  }
  return null;
}

/** Katmani kimligiyle bulur. */
export function findLayer(zones, layerId) {
  return zones.layers.find((layer) => layer.id === layerId) ?? null;
}

/** Bolgeyi katman ve bolge kimligiyle bulur. */
export function findZone(zones, ref) {
  if (!ref) {
    return null;
  }
  const layer = findLayer(zones, ref.layerId);
  return layer ? layer.zones.find((zone) => zone.id === ref.zoneId) ?? null : null;
}

/** Cokgenin alanini (m^2) verir; isaret yonu onemsizdir. */
export function polygonArea(polygon) {
  // Ayakkabi bagi (shoelace) formulu.
  let sum = 0;
  for (let k = 0; k < polygon.length; k++) {
    const [ax, ay] = polygon[k];
    const [bx, by] = polygon[(k + 1) % polygon.length];
    sum += ax * by - bx * ay;
  }
  return Math.abs(sum) / 2;
}
