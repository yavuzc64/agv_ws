'use strict';

/** ManagerState.mode sabitleri (agv_nav_msgs/msg/ManagerState). */
const MODE_NAMES = ['BOOT', 'IDLE', 'MANUAL', 'NAVIGATING', 'RECOVERING', 'HELP', 'FAULT',
  'ELEVATOR'];
const MODE_IDLE = 1;

/** ManagerState.task_state sabitleri. */
const TASK_NAMES = ['NONE', 'PLAN', 'FOLLOW', 'BLOCKED', 'RETRY', 'STUCK', 'RECOVER', 'SETTLE',
  'DONE', 'FAILED', 'SUSPENDED', 'RELOCALIZE', 'GATE', 'ELEVATOR', 'ELEVATOR_WAIT'];

/**
 * Sayisal degeri isim tablosundan okunur isme cevirir.
 * @param {string[]} names Isim tablosu.
 * @param {number} value Sabit degeri.
 * @returns {string} Isim; bilinmiyorsa UNKNOWN_<deger>.
 */
function nameOf(names, value) {
  return names[value] || `UNKNOWN_${value}`;
}

/**
 * Quaternion'dan yaw hesaplar.
 * @param {{x:number,y:number,z:number,w:number}} q Quaternion.
 * @returns {number} Yaw [rad].
 */
function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

/**
 * ManagerState mesajini tablete giden JSON'a cevirir.
 * @param {object} msg agv_nav_msgs/ManagerState nesnesi.
 * @returns {object} Okunur isimli durum kaydi.
 */
function managerStateToJson(msg) {
  const pos = msg.goal.pose.position;
  return {
    mode: nameOf(MODE_NAMES, msg.mode),
    mode_code: msg.mode,
    task_state: nameOf(TASK_NAMES, msg.task_state),
    task_state_code: msg.task_state,
    goal: { x: pos.x, y: pos.y, yaw: yawOf(msg.goal.pose.orientation) },
    retry_count: msg.retry_count,
    message: msg.message,
    map_id: msg.map_id,
    floor: msg.floor,
    elevator_id: msg.elevator_id,
    elevator_waiting_for: msg.elevator_waiting_for,
    // Asansorde basilacak kat; manager henuz yayinlamiyorsa bos (tablet o zaman kat satirini gizler).
    elevator_target_floor: msg.elevator_target_floor ?? '',
    // ElevatorRide.STAGE_*: 1 = kabine giris (durunca resume beklenir; tekrar dene/baska asansor gecerli).
    elevator_stage: msg.elevator_stage ?? 0,
    elevator_exit_door: msg.elevator_exit_door ?? '',
    elevator_alternatives: Array.from(msg.elevator_alternatives ?? []),
    mission: missionToJson(msg),
  };
}

/**
 * ManagerState'in teslimat alanlarini JSON'a cevirir; alanlar yoksa bos gorev doner.
 * @param {object} msg agv_nav_msgs/ManagerState nesnesi.
 * @returns {{stops:string[],index:number,waiting_confirm:boolean,phase:string,message:string}}
 *   Duraklar genel kimliktir (<map_id>/<adres>); phase idle, driving, waiting_confirm, returning.
 */
function missionToJson(msg) {
  return {
    stops: Array.from(msg.mission_stops ?? []),
    index: msg.mission_index ?? 0,
    waiting_confirm: Boolean(msg.mission_waiting_confirm),
    phase: msg.mission_phase || 'idle',
    message: msg.mission_message ?? '',
  };
}

/**
 * AMCL pozunu tablete giden JSON'a cevirir.
 * @param {object} msg PoseWithCovarianceStamped.
 * @returns {{x:number,y:number,yaw:number}} Harita cercevesinde poz.
 */
function poseToJson(msg) {
  const p = msg.pose.pose;
  return { x: p.position.x, y: p.position.y, yaw: yawOf(p.orientation) };
}

/**
 * BatteryState mesajini tablete giden JSON'a cevirir.
 * @param {object} msg sensor_msgs/BatteryState.
 * @returns {{percentage:number|null,voltage:number}} Yuzde 0-100 (bilinmiyorsa null) ve gerilim [V].
 */
function batteryToJson(msg) {
  const known = Number.isFinite(msg.percentage) && msg.percentage >= 0;
  return { percentage: known ? Math.round(msg.percentage * 1000) / 10 : null, voltage: msg.voltage };
}

/**
 * AddressList mesajini duz adres tablosuna cevirir.
 * @param {object} msg agv_nav_msgs/AddressList nesnesi.
 * @returns {{map_id:string,floor:string,addresses:object[]}} Butun katlarin adresleri; map_id ve
 *   floor etkin haritadir, global_id <map_id>/<kimlik>.
 */
function addressListToJson(msg) {
  return {
    map_id: msg.map_id,
    floor: msg.floor,
    addresses: Array.from(msg.addresses, (item) => ({
      id: item.id, name: item.name, room: item.room, map_id: item.map_id, floor: item.floor,
      terminal: Boolean(item.terminal), global_id: `${item.map_id}/${item.id}`,
      ...poseToJson(item),
    })),
  };
}

module.exports = {
  MODE_NAMES, MODE_IDLE, TASK_NAMES, nameOf, yawOf,
  managerStateToJson, missionToJson, poseToJson, batteryToJson, addressListToJson,
};
