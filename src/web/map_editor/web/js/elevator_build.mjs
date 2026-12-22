// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Asansor kurucusu (DOM'suz): kabin ortasi ve kapi yonunden asansorun butun noktalarini uretir.
 * Kullanici yalniz kabin ortasini (ve A kapisindan iceri bakan yonu) verir; kapi onu noktalari
 * ayni eksende ve dogru uzakliklarda kendiliginden olusur, eksen sapmasi olamaz.
 *
 * Yon kurali (navigasyon paketi ile ayni): kabin ve A onu A kapisindan iceri bakar; B onu
 * karsi kapidadir ve kabine ters yonden (iceri) bakar.
 */

import { createWaypoint, normalizeAngle } from './waypoints.mjs';

/** Asansor turleri: etiket ve B kapisi var mi. */
export const ELEVATOR_KINDS = {
  single: { label: 'Tek kapı', doubleDoor: false },
  double: { label: 'Çift kapı (karşılıklı)', doubleDoor: true },
};

/** Kabin derinligi icin varsayilan [m]; TAHMIN, kullanici gercek degeri girer. */
export const DEFAULT_DEPTH_M = 2.0;
/** Kabin esiginden asansor onu noktasina varsayilan uzaklik [m] (belgedeki 1,0 m). */
export const DEFAULT_FRONT_DISTANCE_M = 1.0;

/** Asansor kimligi: asansor1, asansor2, ... */
export function elevatorId(number) {
  return `asansor${number}`;
}

/** Kabin ortasindan eksen boyunca s metre (A kapisina dogru negatif) ilerideki nokta. */
function alongAxis(cabin, distance) {
  return { x: cabin.x + distance * Math.cos(cabin.yaw), y: cabin.y + distance * Math.sin(cabin.yaw) };
}

/**
 * Asansorun noktalarini uretir.
 *
 * @param {object} params
 * @param {number} params.number Asansor numarasi (1, 2, ...).
 * @param {{x: number, y: number, yaw: number}} params.cabin Kabin ortasi; yaw A kapisindan iceri.
 * @param {string} params.kind 'single' ya da 'double'.
 * @param {number} params.depth Kabin derinligi [m] (A ile B kapisi arasi).
 * @param {number} params.frontDistance Esikten on noktaya uzaklik [m].
 * @returns {object[]} Nokta nesneleri (cabin, front A, istege bagli front B); hepsi 'via' ve
 *   "Asansör N" grubunda.
 */
export function buildElevatorPoints({ number, cabin, kind, depth, frontDistance }) {
  const id = elevatorId(number);
  const reach = depth / 2 + frontDistance;
  const group = `Asansör ${number}`;
  const make = (suffix, name, pose, role, door) => {
    const waypoint = createWaypoint({ id: `${id}_${suffix}`, name, type: 'via', ...pose });
    waypoint.properties = { elevator: id, role, group };
    if (door === 'b') {
      waypoint.properties.door = 'b';
    }
    return waypoint;
  };
  const points = [
    make('kabin', `Asansör ${number} kabin`, cabin, 'cabin', 'a'),
    make('on_a', `Asansör ${number} ön (A)`,
      { ...alongAxis(cabin, -reach), yaw: cabin.yaw }, 'front', 'a'),
  ];
  if (ELEVATOR_KINDS[kind]?.doubleDoor) {
    points.push(make('on_b', `Asansör ${number} ön (B)`,
      { ...alongAxis(cabin, reach), yaw: normalizeAngle(cabin.yaw + Math.PI) }, 'front', 'b'));
  }
  return points;
}

/**
 * Verilen asansor numarasinin kurucu noktalarini (kabin, on) belgeden ayiklar; oda noktalari
 * (door_out, door_in, route) elle girildigi icin kalir.
 */
export function isBuiltElevatorPoint(waypoint, number) {
  const properties = waypoint.properties ?? {};
  return properties.elevator === elevatorId(number)
    && (properties.role === 'cabin' || properties.role === 'front');
}
