// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Kat hizalamasini referans haritaya kalici uygulama (DOM'suz). Hizalama W: referans
 * cercevesi -> etkin cerceve (metre, radyan). Uygulaninca referansin yeni haritasi etkin
 * haritanin cercevesinde durur; hucreleri, bolgeleri ve noktalari W ile tasinir.
 *   - aci ~ 0: pikseller aynen kalir, yalniz origin (tx, ty) kadar kayar (kayipsiz).
 *   - aci != 0: Nav2 origin yaw'i yok saydigi icin pikseller etkin hucre cercevesine
 *     yeniden ornekleme ile dondurulur (duvarlar korunur, en fazla 1 hucre kalinlasir).
 */

import { UNKNOWN } from './grid.mjs';
import { extractPatch, transformedCells } from './selection.mjs';
import {
  applyTransform, cellToWorldPoint, cellTransformFromWorld, composeTransforms,
} from './transform2d.mjs';
import { cloneWaypoints, normalizeAngle, setWaypointPose, waypointPose } from './waypoints.mjs';

/** Bu aciyi [rad] asmayan hizalama saf oteleme sayilir. */
export const PURE_TRANSLATION_RAD = 1e-9;
/** Yeniden ornekleme sonrasi en buyuk harita [hucre] (sunucu siniri ile ayni). */
export const MAX_REALIGNED_CELLS = 4000 * 4000;
/** Sinir kutusunda kayan nokta hatasinin fazladan hucre eklemesini onleyen pay [hucre]. */
const BOUNDS_EPSILON = 1e-6;
/** Kose koordinatlari bu basamakla saklanir [m] (sunucu ile ayni). */
const COORDINATE_DECIMALS = 4;

/** Hizalama saf otelemeyse true. */
export function isPureTranslation(world) {
  return Math.abs(world.theta) < PURE_TRANSLATION_RAD;
}

/**
 * Referans izgarasini etkin cercevede yeniden yazar.
 * grid/meta: referans; world: referans -> etkin; activeMeta/activeHeight: etkin harita.
 * Donus: {width, height, data, origin: [x, y], rotated}.
 */
export function realignGrid(grid, meta, world, activeMeta, activeHeight) {
  if (isPureTranslation(world)) {
    return {
      width: grid.width, height: grid.height, data: grid.data.slice(), rotated: false,
      origin: [meta.origin[0] + world.tx, meta.origin[1] + world.ty],
    };
  }
  const pose = cellTransformFromWorld(world, activeMeta, activeHeight, meta, grid.height);
  if (!pose) {
    throw new Error('Döndürerek uygulamak için iki haritanın çözünürlüğü aynı olmalı.');
  }
  const corners = [[0, 0], [grid.width, 0], [grid.width, grid.height], [0, grid.height]]
    .map(([x, y]) => applyTransform(pose, x, y));
  const minX = Math.floor(Math.min(...corners.map((p) => p.x)) + BOUNDS_EPSILON);
  const maxX = Math.ceil(Math.max(...corners.map((p) => p.x)) - BOUNDS_EPSILON);
  const minY = Math.floor(Math.min(...corners.map((p) => p.y)) + BOUNDS_EPSILON);
  const maxY = Math.ceil(Math.max(...corners.map((p) => p.y)) - BOUNDS_EPSILON);
  const width = maxX - minX;
  const height = maxY - minY;
  if (width * height > MAX_REALIGNED_CELLS) {
    throw new Error('Döndürülmüş harita 4000 × 4000 hücreyi aşıyor.');
  }
  const patch = extractPatch(grid, new Uint8Array(grid.width * grid.height).fill(1));
  const shifted = composeTransforms({ tx: -minX, ty: -minY, theta: 0 }, pose);
  const cells = transformedCells(patch, shifted, width, height, { preserveWalls: true });
  const data = new Uint8Array(width * height).fill(UNKNOWN);
  for (let k = 0; k < cells.indices.length; k++) {
    data[cells.indices[k]] = cells.values[k];
  }
  // Yeni izgaranin sol-alt kosesi etkin hucre cercevesinde (minX, maxY) hucre koselerindedir.
  const corner = cellToWorldPoint(activeMeta, activeHeight, minX, maxY);
  return { width, height, data, rotated: true, origin: [corner.x, corner.y] };
}

/** Bolge belgesinin her kosesini W ile tasir (yeni belge). */
export function realignZones(zones, world) {
  const moved = JSON.parse(JSON.stringify(zones));
  for (const layer of moved.layers) {
    for (const zone of layer.zones) {
      zone.polygon = zone.polygon.map(([x, y]) => {
        const point = applyTransform(world, x, y);
        return [Number(point.x.toFixed(COORDINATE_DECIMALS)), Number(point.y.toFixed(COORDINATE_DECIMALS))];
      });
    }
  }
  return moved;
}

/** Nokta belgesindeki konumlari W ile tasir, yonlere W'nin acisini ekler (yeni belge). */
export function realignWaypoints(document, world) {
  const moved = cloneWaypoints(document);
  for (const waypoint of moved.waypoints) {
    const pose = waypointPose(waypoint);
    const point = applyTransform(world, pose.x, pose.y);
    setWaypointPose(waypoint, { x: point.x, y: point.y, yaw: normalizeAngle(pose.yaw + world.theta) });
  }
  return moved;
}
