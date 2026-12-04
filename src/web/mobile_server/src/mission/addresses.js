'use strict';

/**
 * Adresi kimlik, genel kimlik (<map_id>/<kimlik>) ya da oda numarasiyla bulur; agv_manager'in
 * find_address kurali ile ayni siradadir.
 * @param {{addresses:object[]}} table Adres tablosu.
 * @param {string} query Aranan metin.
 * @returns {object|undefined} Eslesen adres.
 */
function findAddress(table, query) {
  return table.addresses.find((a) => query === a.id || query === `${a.map_id}/${a.id}`) ||
    table.addresses.find((a) => a.room !== '' && a.room === query);
}

/**
 * Adresi tabletin nokta kaydina cevirir; gorunen ad gelistirici arayuzundeki ile aynidir.
 * @param {object} address Adres.
 * @returns {{id:string,name:string,type:string,room:string,x:number,y:number,yaw:number}} Kayit.
 */
function toWaypoint(address) {
  const { id, name, room, x, y, yaw } = address;
  return { id, name: room ? `${name} (${room})` : name, type: 'goal', room, x, y, yaw };
}

/**
 * Adres tablosunu GET /waypoints govdesine cevirir.
 * @param {object|null} table Adres tablosu; henuz gelmediyse null.
 * @returns {{map:string|null,waypoints:object[]}} Govde.
 */
function waypointList(table) {
  if (!table) return { map: null, waypoints: [] };
  return { map: table.map_id || null, waypoints: table.addresses.map(toWaypoint) };
}

module.exports = { findAddress, toWaypoint, waypointList };
