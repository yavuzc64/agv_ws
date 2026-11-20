// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Bir haritayi rijit donusumle (W: eski cerceve -> yeni cerceve, metre/radyan) tasinmis haliyle
 * yeni revizyon olarak kaydeder. Hem kat hizalamasini kalici uygulama (Coklu harita paneli)
 * hem tek haritanin origin/yon ayari (Origin araci) bunu kullanir.
 */

import * as api from '../api.mjs';
import { realignGrid, realignWaypoints, realignZones } from '../realign.mjs';

/** Donusumu kisa metin olarak verir (revizyon notu ve mesajlar icin). */
export function describeTransform(world) {
  return `Δx ${world.tx.toFixed(3)} m, Δy ${world.ty.toFixed(3)} m, ${((world.theta * 180) / Math.PI).toFixed(2)}°`;
}

/**
 * Belgeyi W ile tasinmis yeni revizyon olarak kaydeder ve revizyon kaydini dondurur.
 * latticeMeta/latticeHeight: aci varsa yeni piksellerin oturacagi hucre agi (yeni cercevede).
 */
export async function saveRealignedRevision(doc, world, { note, latticeMeta, latticeHeight }) {
  const result = realignGrid(doc.grid, doc.meta, world, latticeMeta, latticeHeight);
  return api.saveRevision(doc.mapId, {
    parent: doc.revision,
    note,
    width: result.width,
    height: result.height,
    pixels_b64: api.bytesToBase64(result.data),
    operations: [],
    zones: realignZones(doc.zones, world),
    waypoints: realignWaypoints(doc.waypoints, world),
    realign: { origin: result.origin, transform: [world.tx, world.ty, world.theta] },
  });
}
