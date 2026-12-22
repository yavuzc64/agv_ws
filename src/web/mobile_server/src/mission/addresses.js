'use strict';

/**
 * Kat metnini siralama sayisina cevirir; sayi degilse en sona gider.
 * @param {string} floor Kat metni ("-1", "2").
 * @returns {number} Kat numarasi.
 */
function floorNumber(floor) {
  const value = Number(floor);
  return Number.isFinite(value) ? value : Number.POSITIVE_INFINITY;
}

/**
 * Iki kati artan kat sirasina gore karsilastirir.
 * @param {string} a Kat.
 * @param {string} b Kat.
 * @returns {number} Siralama isareti.
 */
function compareFloors(a, b) {
  const diff = floorNumber(a) - floorNumber(b);
  if (diff !== 0 && !Number.isNaN(diff)) return diff;
  return String(a).localeCompare(String(b), 'tr');
}

/**
 * Iki kat arasindaki mesafe; manager'daki floor_distance ile ayni (sayi olmayan kat 0 sayilir).
 * @param {string} a Kat.
 * @param {string} b Kat.
 * @returns {number} Kat farki.
 */
function floorDistance(a, b) {
  const number = (floor) => (Number.isFinite(Number(floor)) ? Number(floor) : 0);
  return Math.abs(number(a) - number(b));
}

/**
 * Adresi katina gore gruplar; kat sirasi bulunulan kata uzakliga gore, esitlikte artan kattir.
 * @param {{addresses:object[]}} table Adres tablosu.
 * @param {string} currentFloor Bulunulan kat.
 * @returns {Array<{floor:string,addresses:object[]}>} Yakin kattan uzaga katlar.
 */
function floorsNearestFirst(table, currentFloor) {
  const groups = new Map();
  table.addresses.forEach((address) => {
    if (!groups.has(address.floor)) groups.set(address.floor, []);
    groups.get(address.floor).push(address);
  });
  return [...groups.entries()]
    .map(([floor, addresses]) => ({ floor, addresses }))
    .sort((a, b) => floorDistance(a.floor, currentFloor) - floorDistance(b.floor, currentFloor) ||
      compareFloors(a.floor, b.floor));
}

/**
 * Adresi kimlik, genel kimlik (<map_id>/<kimlik>) ya da oda numarasiyla bulur; agv_manager'in
 * building.find_address kuraliyla ayni siradadir: once bulunulan kat, sonra yakin katlar.
 * @param {{floor:string,addresses:object[]}} table Butun katlarin adres tablosu.
 * @param {string} query Aranan metin.
 * @returns {object|undefined} Eslesen adres.
 */
function findAddress(table, query) {
  for (const { addresses } of floorsNearestFirst(table, table.floor)) {
    const found = addresses.find((a) => query === a.id || query === a.global_id) ||
      addresses.find((a) => a.room !== '' && a.room === query);
    if (found) return found;
  }
  return undefined;
}

/**
 * Adresi tabletin nokta kaydina cevirir; id katlar arasinda tekil olan genel kimliktir.
 * @param {object} address Adres.
 * @param {string} activeMap Etkin harita kimligi.
 * @returns {object} Kayit; gorunen ad gelistirici arayuzundeki ile aynidir.
 */
function toWaypoint(address, activeMap) {
  const { name, room, x, y, yaw, floor, map_id: mapId, terminal } = address;
  return {
    id: address.global_id, local_id: address.id, name: room ? `${name} (${room})` : name,
    type: 'goal', room, floor, map_id: mapId, terminal: Boolean(terminal),
    current: mapId === activeMap, x, y, yaw,
  };
}

/**
 * Adres tablosunu GET /waypoints govdesine cevirir; noktalar kat sirasiyla (artan), kat icinde
 * manager sirasiyla gelir.
 * @param {object|null} table Adres tablosu; henuz gelmediyse null.
 * @returns {{map:string|null,floor:string|null,waypoints:object[]}} Govde.
 */
function waypointList(table) {
  if (!table) return { map: null, floor: null, waypoints: [] };
  const waypoints = table.addresses.map((a) => toWaypoint(a, table.map_id));
  const order = new Map(waypoints.map((w, index) => [w, index]));
  waypoints.sort((a, b) => compareFloors(a.floor, b.floor) || order.get(a) - order.get(b));
  return { map: table.map_id || null, floor: table.floor ?? null, waypoints };
}

/**
 * Tablodaki katlari artan sirayla verir (GET /maps).
 * @param {object|null} table Adres tablosu.
 * @returns {Array<{floor:string,map_id:string,active:boolean}>} Katlar.
 */
function floorList(table) {
  if (!table) return [];
  const seen = new Map();
  table.addresses.forEach((a) => seen.set(a.map_id, a.floor));
  if (table.map_id && !seen.has(table.map_id)) seen.set(table.map_id, table.floor);
  return [...seen.entries()]
    .map(([mapId, floor]) => ({ floor, map_id: mapId, active: mapId === table.map_id }))
    .sort((a, b) => compareFloors(a.floor, b.floor));
}

module.exports = {
  findAddress, toWaypoint, waypointList, floorList, compareFloors, floorDistance,
};
