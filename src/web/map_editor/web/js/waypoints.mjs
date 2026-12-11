// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Isimli hedef / ara nokta modeli (DOM'suz). Sunucudaki map_editor/core/waypoints.py ile ayni
 * belge bicimi; pose alani geometry_msgs/PoseStamped'in pose duzenindedir:
 *   {version, frame_id: 'map', waypoints: [{id, name, type: 'goal' | 'via',
 *     pose: {position: {x, y, z}, orientation: {x, y, z, w}}, properties}]}
 * Duzlemsel robot icin yon yalniz z ekseni etrafindaki aci (yaw) olarak duzenlenir.
 */

/** Nokta turleri: etiket ve cizim rengi. */
export const WAYPOINT_TYPES = {
  goal: { label: 'Hedef', color: '#f43f5e', prefix: 'hedef' },
  via: { label: 'Ara', color: '#38bdf8', prefix: 'ara' },
};

/**
 * Asansor noktasi gorevleri, rota sirasi (door_out -> door_in -> route -> front -> cabin).
 * Navigasyon paketi (navigation/core/map_bundle.py ELEVATOR_ROLES) ayni adlari bekler.
 */
export const ELEVATOR_ROLES = {
  door_out: 'Oda kapısı dışı',
  door_in: 'Oda kapısı içi',
  route: 'Ara rota',
  front: 'Asansör önü',
  cabin: 'Kabin ortası',
};

/** Nokta kimligi kurali (sunucu ile ayni). */
const WAYPOINT_ID_PATTERN = /^[a-z0-9][a-z0-9_]{0,47}$/;

/** Bos nokta belgesi verir. */
export function emptyWaypoints() {
  return { version: 1, frame_id: 'map', waypoints: [] };
}

/** Belgenin derin kopyasini verir (gecmis anlik goruntuleri icin). */
export function cloneWaypoints(document) {
  return JSON.parse(JSON.stringify(document));
}

/** Acıyi (-pi, pi] araligina getirir. */
export function normalizeAngle(angle) {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

/** z ekseni etrafindaki yaw [rad] icin birim kuaterniyon verir. */
export function yawToQuaternion(yaw) {
  return { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
}

/** Duzlemsel kuaterniyondan yaw [rad] verir. */
export function quaternionToYaw(orientation) {
  return normalizeAngle(2 * Math.atan2(orientation.z, orientation.w));
}

/** Kimlik kuralina uyuyorsa true. */
export function isValidWaypointId(id) {
  return typeof id === 'string' && WAYPOINT_ID_PATTERN.test(id);
}

/** Turun onekiyle baslayan, kullanilmayan ilk numarali kimligi verir (hedef_1, ara_2...). */
export function makeWaypointId(document, type) {
  const taken = new Set(document.waypoints.map((waypoint) => waypoint.id));
  const prefix = WAYPOINT_TYPES[type].prefix;
  let number = 1;
  while (taken.has(`${prefix}_${number}`)) {
    number += 1;
  }
  return `${prefix}_${number}`;
}

/** Yeni nokta nesnesi kurar; x, y metre, yaw radyan. */
export function createWaypoint({ id, name = '', type = 'goal', x, y, yaw = 0 }) {
  return {
    id,
    name,
    type,
    pose: { position: { x, y, z: 0 }, orientation: yawToQuaternion(yaw) },
    properties: {},
  };
}

/** Kimlikten nokta bulur; yoksa null. */
export function findWaypoint(document, id) {
  return document.waypoints.find((waypoint) => waypoint.id === id) ?? null;
}

/** Noktanin {x, y, yaw} ozetini verir. */
export function waypointPose(waypoint) {
  const { position, orientation } = waypoint.pose;
  return { x: position.x, y: position.y, yaw: quaternionToYaw(orientation) };
}

/** Noktanin konumunu ve yonunu gunceller (yerinde). */
export function setWaypointPose(waypoint, { x, y, yaw }) {
  waypoint.pose.position.x = x;
  waypoint.pose.position.y = y;
  waypoint.pose.orientation = yawToQuaternion(yaw);
}

/**
 * Ekran noktasina en yakin noktayi verir (yaricap piksel); yoksa null.
 * project: nokta -> ekran {x, y}.
 */
export function hitTestWaypoint(document, project, screenX, screenY, radiusPx) {
  let best = null;
  let bestDistance = radiusPx;
  for (const waypoint of document.waypoints) {
    const screen = project(waypoint);
    const distance = Math.hypot(screen.x - screenX, screen.y - screenY);
    if (distance <= bestDistance) {
      best = waypoint;
      bestDistance = distance;
    }
  }
  return best;
}

/** Noktanin asansor bilgisi {elevator, role, order, door}; asansor noktasi degilse null. */
export function elevatorInfo(waypoint) {
  const properties = waypoint.properties ?? {};
  if (typeof properties.elevator !== 'string' || properties.elevator === '') {
    return null;
  }
  const order = Number(properties.order);
  return {
    elevator: properties.elevator,
    role: properties.role in ELEVATOR_ROLES ? properties.role : '',
    order: Number.isInteger(order) && order > 0 ? order : null,
    door: properties.door === 'b' && properties.role !== 'cabin' ? 'b' : 'a',
  };
}

/**
 * Noktanin asansor ozelliklerini yerinde yazar; baska ozelliklere dokunmaz. Asansor kimligi bos
 * ise asansor anahtarlari silinir; order yalniz route gorevinde, door yalniz B kapisinda ve kabin
 * disinda tutulur (yoksa A). Asansor noktasi 'via' turundedir (hedef olursa adres listesine
 * karisirdi).
 */
export function setElevatorInfo(waypoint, { elevator, role, order, door }) {
  const properties = { ...(waypoint.properties ?? {}) };
  delete properties.elevator;
  delete properties.role;
  delete properties.order;
  delete properties.door;
  const id = (elevator ?? '').trim();
  if (id) {
    properties.elevator = id;
    if (role) {
      properties.role = role;
    }
    if (role === 'route' && Number.isInteger(order) && order > 0) {
      properties.order = order;
    }
    if (door === 'b' && role !== 'cabin') {
      properties.door = 'b';
    }
    waypoint.type = 'via';
  }
  waypoint.properties = properties;
}

/**
 * Asansorlerin sirali noktalari, kapi basina bir zincir: {kimlik veya "kimlik:b": [nokta, ...]}.
 * Rota sirasiyla; kabin noktasi her kapinin zincirinin sonundadir.
 */
export function elevatorChains(document) {
  const rank = { door_out: 0, door_in: 1, route: 2, front: 3, cabin: 4 };
  const chains = {};
  const cabins = {};
  for (const waypoint of document.waypoints) {
    const info = elevatorInfo(waypoint);
    if (!info || !info.role) {
      continue;
    }
    if (info.role === 'cabin') {
      (cabins[info.elevator] ??= []).push({ waypoint, info });
    } else {
      const key = info.door === 'b' ? `${info.elevator}:b` : info.elevator;
      (chains[key] ??= []).push({ waypoint, info });
    }
  }
  for (const [elevator, items] of Object.entries(cabins)) {
    const keys = Object.keys(chains).filter((key) => key === elevator || key === `${elevator}:b`);
    for (const key of keys.length ? keys : [elevator]) {
      (chains[key] ??= []).push(...items);
    }
  }
  for (const [key, items] of Object.entries(chains)) {
    items.sort((a, b) => rank[a.info.role] - rank[b.info.role]
      || (a.info.order ?? 0) - (b.info.order ?? 0));
    chains[key] = items.map((item) => item.waypoint);
  }
  return chains;
}

/** Hedef noktasinin donus (terminal) isaretini yerinde yazar; hedef disinda ve kapaliysa siler. */
export function setTerminal(waypoint, terminal) {
  const properties = { ...(waypoint.properties ?? {}) };
  delete properties.terminal;
  if (terminal && waypoint.type === 'goal') {
    properties.terminal = true;
  }
  waypoint.properties = properties;
}

/** Nokta donus (terminal) noktasi mi. */
export function isTerminal(waypoint) {
  return ['true', '1', 'evet', 'yes'].includes(
    String((waypoint.properties ?? {}).terminal ?? '').toLowerCase());
}
