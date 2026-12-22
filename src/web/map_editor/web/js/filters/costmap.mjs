// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * F7.1: Nav2 inflation mantigina yakin costmap onizlemesi.
 * Sabitler yerel Jazzy basliklarindan dogrulandi: nav2_costmap_2d/cost_values.hpp
 * (LETHAL 254, INSCRIBED 253, NO_INFORMATION 255) ve inflation_layer.hpp
 * (252 * exp(-k * (d - inscribed))). Onizleme yaklasiktir; robottaki gercek costmap'in yerine gecmez.
 */

import { L_OCC, L_UNK } from './labels.mjs';

/** Olumcul engel maliyeti. */
export const COST_LETHAL = 254;
/** Footprint icine giren (inscribed) maliyet. */
export const COST_INSCRIBED = 253;
/** Bilgi yok maliyeti. */
export const COST_NO_INFORMATION = 255;

/** Engele uzakliktan [m] maliyet hesaplar (inflation katmani formulu). */
export function costFromDistance(distanceM, profile) {
  if (distanceM <= 0) {
    return COST_LETHAL;
  }
  if (distanceM <= profile.inscribed_radius_m) {
    return COST_INSCRIBED;
  }
  if (distanceM <= profile.raw.inflation_radius) {
    const factor = Math.exp(-profile.raw.cost_scaling_factor * (distanceM - profile.inscribed_radius_m));
    return Math.floor((COST_INSCRIBED - 1) * factor);
  }
  return 0;
}

/**
 * Tum harita icin maliyet dizisi uretir. distanceM, engel kumesine uzakliktir (hucre
 * basina metre). Bilinmeyen hucre engel sayiliyorsa unknown_cost_value, yoksa 255 olur.
 */
export function buildCostmap(distanceM, labels, profile) {
  const cost = new Uint8Array(distanceM.length);
  const unknownCost = Number.isFinite(profile.raw.unknown_cost_value)
    ? profile.raw.unknown_cost_value : COST_NO_INFORMATION;
  for (let i = 0; i < cost.length; i++) {
    if (labels[i] === L_UNK && profile.unknown_is_obstacle) {
      cost[i] = unknownCost;
    } else if (labels[i] === L_OCC) {
      cost[i] = COST_LETHAL;
    } else {
      cost[i] = costFromDistance(distanceM[i], profile);
    }
  }
  return cost;
}
