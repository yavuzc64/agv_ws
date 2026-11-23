// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * 2B rijit donusum (oteleme + donme, olceksiz) ve hucre <-> dunya donusumleri (DOM'suz).
 *
 * Donusum {tx, ty, theta}: nokta once theta [rad] kadar donulur, sonra (tx, ty) eklenir:
 *   x' = cos(theta) * x - sin(theta) * y + tx
 *   y' = sin(theta) * x + cos(theta) * y + ty
 * Hucre cercevesinde y asagi, dunya (map) cercevesinde y yukari bakar; ikisi arasindaki
 * donusumleri cellTransformFromWorld cevirir (aci isareti yansima yuzunden tersine doner).
 */

/** Ozdes donusum. */
export const IDENTITY = Object.freeze({ tx: 0, ty: 0, theta: 0 });

/** Bu degerden kucuk mutlak acilar (rad) ve oteleme farklari sifir sayilir. */
const EPSILON = 1e-12;

/** Donusumu noktaya uygular. */
export function applyTransform(transform, x, y) {
  const c = Math.cos(transform.theta);
  const s = Math.sin(transform.theta);
  return { x: c * x - s * y + transform.tx, y: s * x + c * y + transform.ty };
}

/** Donusumlerin bilesimi: once second, sonra first uygulanir (first ∘ second). */
export function composeTransforms(first, second) {
  const moved = applyTransform(first, second.tx, second.ty);
  return { tx: moved.x, ty: moved.y, theta: first.theta + second.theta };
}

/** Donusumun tersini verir. */
export function invertTransform(transform) {
  const c = Math.cos(transform.theta);
  const s = Math.sin(transform.theta);
  return {
    tx: -(c * transform.tx + s * transform.ty),
    ty: -(-s * transform.tx + c * transform.ty),
    theta: -transform.theta,
  };
}

/** Donusum ozdese (yaklasik) yakinsa true. */
export function isIdentity(transform, tolerance = EPSILON) {
  return Math.abs(transform.tx) <= tolerance && Math.abs(transform.ty) <= tolerance
    && Math.abs(transform.theta) <= tolerance;
}

/**
 * Eslesen nokta ciftlerinden (kaynak -> hedef) en kucuk kareler rijit donusum bulur.
 * En az iki cift gerekir; olcek aranmaz. Donus: {transform, rms} (rms hedef biriminde).
 */
export function fromPointPairs(sources, targets) {
  if (sources.length !== targets.length || sources.length < 2) {
    throw new Error('en az iki eslesen nokta cifti gerekli');
  }
  const count = sources.length;
  const centroid = (points) => ({
    x: points.reduce((sum, p) => sum + p.x, 0) / count,
    y: points.reduce((sum, p) => sum + p.y, 0) / count,
  });
  const sourceCenter = centroid(sources);
  const targetCenter = centroid(targets);
  // Procrustes: merkezlenmis ciftlerin nokta ve capraz carpimlari toplami aciyi verir.
  let dot = 0;
  let cross = 0;
  for (let k = 0; k < count; k++) {
    const sx = sources[k].x - sourceCenter.x;
    const sy = sources[k].y - sourceCenter.y;
    const tx = targets[k].x - targetCenter.x;
    const ty = targets[k].y - targetCenter.y;
    dot += sx * tx + sy * ty;
    cross += sx * ty - sy * tx;
  }
  if (Math.hypot(dot, cross) < EPSILON) {
    throw new Error('noktalar donusumu belirlemiyor (cok yakin veya cakisik)');
  }
  const theta = Math.atan2(cross, dot);
  const rotated = applyTransform({ tx: 0, ty: 0, theta }, sourceCenter.x, sourceCenter.y);
  const transform = { tx: targetCenter.x - rotated.x, ty: targetCenter.y - rotated.y, theta };
  let squared = 0;
  for (let k = 0; k < count; k++) {
    const mapped = applyTransform(transform, sources[k].x, sources[k].y);
    squared += (mapped.x - targets[k].x) ** 2 + (mapped.y - targets[k].y) ** 2;
  }
  return { transform, rms: Math.sqrt(squared / count) };
}

/** CSS matrix(a, b, c, d, e, f) dizisi [a, b, c, d, e, f]: x' = a x + c y + e, y' = b x + d y + f. */
export function toCssMatrix(transform, scale = 1) {
  const c = Math.cos(transform.theta) * scale;
  const s = Math.sin(transform.theta) * scale;
  return [c, s, -s, c, transform.tx, transform.ty];
}

/** CSS matrislerinin carpimi: once second, sonra first uygulanir. */
export function multiplyCssMatrices(first, second) {
  const [a1, b1, c1, d1, e1, f1] = first;
  const [a2, b2, c2, d2, e2, f2] = second;
  return [
    a1 * a2 + c1 * b2, b1 * a2 + d1 * b2,
    a1 * c2 + c1 * d2, b1 * c2 + d1 * d2,
    a1 * e2 + c1 * f2 + e1, b1 * e2 + d1 * f2 + f1,
  ];
}

/** Surekli hucre koordinatini map cercevesinde metreye cevirir (origin yaw 0 varsayilir). */
export function cellToWorldPoint(meta, gridHeight, cellX, cellY) {
  const [originX, originY] = meta.origin;
  return {
    x: originX + cellX * meta.resolution,
    y: originY + (gridHeight - cellY) * meta.resolution,
  };
}

/** map cercevesindeki metre noktasini surekli hucre koordinatina cevirir. */
export function worldToCellPoint(meta, gridHeight, worldX, worldY) {
  const [originX, originY] = meta.origin;
  return {
    x: (worldX - originX) / meta.resolution,
    y: gridHeight - (worldY - originY) / meta.resolution,
  };
}

/**
 * Dunya cercevesindeki rijit donusumu (kaynak harita b -> hedef harita a) iki haritanin
 * hucre cercevesindeki donusume cevirir: b hucresi -> a hucresi. Cozunurlukler farkliysa
 * donusum rijit olmaz; bu durumda null doner.
 */
export function cellTransformFromWorld(worldTransform, metaA, heightA, metaB, heightB) {
  if (Math.abs(metaA.resolution - metaB.resolution) > 1e-9) {
    return null;
  }
  const mapPoint = (x, y) => {
    const world = cellToWorldPoint(metaB, heightB, x, y);
    const moved = applyTransform(worldTransform, world.x, world.y);
    return worldToCellPoint(metaA, heightA, moved.x, moved.y);
  };
  const origin = mapPoint(0, 0);
  const unitX = mapPoint(1, 0);
  return { tx: origin.x, ty: origin.y, theta: Math.atan2(unitX.y - origin.y, unitX.x - origin.x) };
}

/**
 * cellTransformFromWorld'un tersi: iki haritanin hucre cercevesindeki donusumden (b hucresi
 * -> a hucresi) dunya donusumunu (b cercevesi -> a cercevesi, metre) hesaplar. Cozunurlukler
 * farkliysa null.
 */
export function worldTransformFromCell(cellTransform, metaA, heightA, metaB, heightB) {
  if (Math.abs(metaA.resolution - metaB.resolution) > 1e-9) {
    return null;
  }
  const mapPoint = (worldX, worldY) => {
    const cellB = worldToCellPoint(metaB, heightB, worldX, worldY);
    const cellA = applyTransform(cellTransform, cellB.x, cellB.y);
    return cellToWorldPoint(metaA, heightA, cellA.x, cellA.y);
  };
  const origin = mapPoint(0, 0);
  const unitX = mapPoint(1, 0);
  return { tx: origin.x, ty: origin.y, theta: Math.atan2(unitX.y - origin.y, unitX.x - origin.x) };
}
