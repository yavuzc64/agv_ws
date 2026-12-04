'use strict';

const { EventEmitter } = require('node:events');
const { MODE_IDLE } = require('../ros/convert');
const { findAddress } = require('./addresses');

/** Biten gorev durumlari -> tablete bildirilen sonuc. */
const TASK_RESULTS = Object.freeze({ DONE: 'SUCCEEDED', FAILED: 'ABORTED', NONE: 'CANCELED' });
/** Durumdaki hedefin gonderilen adres sayilmasi icin en buyuk sapma [m]; ayni kayit aynen doner. */
const GOAL_TOLERANCE_M = 0.01;

/**
 * Durumdaki hedef bu nokta mi.
 * @param {{goal:{x:number,y:number}}} state Manager durumu.
 * @param {{x:number,y:number}} point Nokta.
 * @returns {boolean} Ayni noktaysa true.
 */
function isGoalAt(state, point) {
  return Math.hypot(state.goal.x - point.x, state.goal.y - point.y) <= GOAL_TOLERANCE_M;
}

/** Hizmet hatasi; HTTP durum kodu ve makine okunur kod tasir. */
class MissionError extends Error {
  /**
   * @param {number} status HTTP durum kodu.
   * @param {string} code Makine okunur hata kodu.
   * @param {string} message Insan okunur aciklama.
   */
  constructor(status, code, message) {
    super(message);
    this.status = status;
    this.code = code;
  }
}

/**
 * Gorev baslat/durdur/onayla mantigi; ROS ve HTTP'den bagimsizdir, bu yuzden ROS'suz test edilir.
 * Serbest koordinat KABUL ETMEZ: yalniz etkin haritanin adreslerine gidilir. Gorevin sonucu
 * ManagerState task_state gecisinden okunur (go_to_address servisi sonuc bildirmez).
 * confirmPickup aciksa varistan sonra "kargo alindi" onayi gelene kadar yeni gorev kabul edilmez.
 * Olaylar: 'pickup' ({pending, waypoint_id?, name?}), 'result' ({status}).
 */
class MissionService extends EventEmitter {
  /**
   * @param {{ros:object, confirmPickup?:boolean}} deps ROS istemcisi ve teslim onayi istenip
   *   istenmedigi.
   */
  constructor({ ros, confirmPickup = false }) {
    super();
    this.requirePickup = confirmPickup;
    this.pickup = null;
    this.ros = ros;
    this.active = null;
    this.target = null;
    // Ilk dinleyici olmali: medya ve SSE durumu islemeden once gorev sonucu belli olsun.
    ros.on('state', (state) => this.track(state));
  }

  /**
   * Yeni durumu suren gorevle karsilastirir; gorev bittiyse sonucu kapatir.
   * Onceki gorevden kalan bitmis durum sayilmaz: ya gorevin surdugu gorulmus olmali ya da
   * hedef, gonderimden once baska bir noktayken bu noktaya donmus olmali.
   * @param {object} state Manager durumu.
   * @returns {void}
   */
  track(state) {
    const target = this.target;
    if (!target || target.finished) return;
    const status = TASK_RESULTS[state.task_state];
    if (!status) {
      this.target = { ...target, seenActive: true };
      return;
    }
    const isFresh = isGoalAt(state, target) && !isGoalAt(target.before, target);
    if (!target.accepted || !(target.seenActive || isFresh)) return;
    // Baska hedefle biten gorev (gelistirici arayuzunden yeni adres) bu hedefin varisi degildir.
    this.finish(status === 'SUCCEEDED' && !isGoalAt(state, target) ? 'CANCELED' : status);
  }

  /**
   * Suren gorevi kapatir, gerekiyorsa teslim onayi ister ve sonucu duyurur.
   * @param {string} status SUCCEEDED, CANCELED veya ABORTED.
   * @returns {void}
   */
  finish(status) {
    const { id, name } = this.target;
    const result = { status };
    this.target = { ...this.target, finished: true };
    if (this.active) this.active = { ...this.active, finished: true, result };
    if (status === 'SUCCEEDED' && this.requirePickup) this.setPickup({ waypoint_id: id, name });
    this.emit('result', result);
  }

  /**
   * Bekleyen teslim onayini degistirir ve duyurur.
   * @param {{waypoint_id:string,name:string}|null} pickup Bekleyen teslim; yoksa null.
   * @returns {void}
   */
  setPickup(pickup) {
    this.pickup = pickup;
    this.emit('pickup', this.pickupState());
  }

  /**
   * Tablete gidecek teslim durumu.
   * @returns {{pending:boolean,waypoint_id?:string,name?:string}} Durum.
   */
  pickupState() {
    return this.pickup ? { pending: true, ...this.pickup } : { pending: false };
  }

  /**
   * Teslim onayi bekleniyor mu.
   * @returns {boolean} Bekleniyorsa true.
   */
  awaitingPickup() {
    return this.pickup !== null;
  }

  /**
   * Kargonun alindigini onaylar; bekleyen teslim yoksa da zararsizdir.
   * @returns {{pending:boolean}} Yeni durum.
   */
  confirmPickup() {
    if (this.pickup) this.setPickup(null);
    return this.pickupState();
  }

  /**
   * Baslatma on kosullarini denetler ve hedef adresi bulur.
   * @param {string} waypointId Adres kimligi ya da oda numarasi.
   * @returns {{address:object,state:object}} Hedef adres ve simdiki durum.
   * @throws {MissionError} On kosul saglanmazsa.
   */
  checkStart(waypointId) {
    this.requireRos();
    const table = this.ros.lastAddresses;
    if (!table) throw new MissionError(503, 'no_addresses', 'adres listesi henuz gelmedi');
    const address = findAddress(table, waypointId);
    if (!address) throw new MissionError(404, 'waypoint_not_found', `nokta yok: ${waypointId}`);
    const state = this.ros.lastState;
    if (!state) throw new MissionError(503, 'no_state', 'agv_manager durumu henuz gelmedi');
    if (state.mode_code !== MODE_IDLE) {
      throw new MissionError(409, 'not_idle', `robot hazir degil: ${state.mode}`);
    }
    if (this.pickup) {
      throw new MissionError(409, 'pickup_pending', 'Önce kargonun alındığını onaylayın');
    }
    return { address, state };
  }

  /**
   * Secilen adrese gorev baslatir; gelistirici arayuzundeki "Adrese git" ile ayni servistir.
   * @param {string} waypointId Adres kimligi ya da oda numarasi.
   * @returns {Promise<{waypoint_id:string,accepted:boolean}>} Baslatma sonucu.
   * @throws {MissionError} On kosul saglanmazsa ya da manager reddederse.
   */
  async start(waypointId) {
    const { address, state } = this.checkStart(waypointId);
    const { id, name, x, y } = address;
    // Hedef, gonderimden once kaydedilir: durum NAVIGATING'e donunce targetId() dogru olmali.
    const previous = this.target;
    this.target = { id, name, x, y, before: state, finished: false, accepted: false,
      seenActive: false };
    let reply;
    try {
      reply = await this.ros.goToAddress(id);
    } catch (err) {
      this.target = previous;
      throw err;
    }
    if (!reply.accepted) {
      this.target = previous;
      throw new MissionError(409, 'goal_rejected', reply.message || 'agv_manager hedefi reddetti');
    }
    this.target = { ...this.target, accepted: true };
    this.active = { waypoint_id: id, name, finished: false };
    // Cevap beklenirken gelmis olabilecek bitis durumu simdi islenir.
    this.track(this.ros.lastState);
    return { waypoint_id: id, accepted: true };
  }

  /**
   * Gorevi durdurur; gorev yokken de zararsizdir.
   * @returns {Promise<{success:boolean,message:string}>} ROS cevabi.
   * @throws {MissionError} ROS bagli degilse.
   */
  async stop() {
    this.requireRos();
    const reply = await this.ros.cancel();
    if (reply.success && this.target?.accepted && !this.target.finished) this.finish('CANCELED');
    this.active = null;
    if (this.target) this.target = { ...this.target, finished: true };
    // Gelistirici sayfasindaki iptal, takili kalan teslim onayini da kaldirir.
    this.confirmPickup();
    return reply;
  }

  /**
   * Asansor gorevinin bekleyen onayini verir.
   * @param {string} [waitingFor] Kullanicinin onayladigi adim; verilirse hala bekleniyor olmali.
   * @returns {Promise<{success:boolean,message:string}>} ROS cevabi.
   * @throws {MissionError} ROS bagli degilse, adim degistiyse ya da manager reddederse.
   */
  async confirmElevator(waitingFor) {
    this.requireRos();
    const current = this.ros.lastState?.elevator_waiting_for;
    if (waitingFor !== undefined && waitingFor !== current) {
      throw new MissionError(409, 'elevator_changed', 'asansor adimi degisti');
    }
    const reply = await this.ros.elevatorConfirm();
    if (!reply.success) throw new MissionError(409, 'elevator_rejected', reply.message);
    return reply;
  }

  /**
   * Yardim cagrisini onaylar.
   * @returns {Promise<{success:boolean,message:string}>} ROS cevabi.
   * @throws {MissionError} ROS bagli degilse.
   */
  async acknowledge() {
    this.requireRos();
    return this.ros.acknowledge();
  }

  /**
   * ROS baglantisini sart kosar.
   * @returns {void}
   * @throws {MissionError} ROS bagli degilse.
   */
  requireRos() {
    if (!this.ros.isConnected()) throw new MissionError(503, 'ros_unavailable', 'ROS bagli degil');
  }

  /**
   * Bu sunucudan baslatilan son hedefin kimligi.
   * @param {{includeFinished?:boolean}} [opts] Bitmis/iptal edilmis hedef de sayilsin mi.
   * @returns {string|null} Nokta kimligi.
   */
  targetId({ includeFinished = false } = {}) {
    if (!this.target || (this.target.finished && !includeFinished)) return null;
    return this.target.id;
  }

  /**
   * Tablete gidecek anlik durum ozetini uretir.
   * @returns {object} state, pose, battery, mission, pickup.
   */
  snapshot() {
    return {
      ros_connected: this.ros.isConnected(),
      state: this.ros.lastState,
      pose: this.ros.lastPose,
      battery: this.ros.lastBattery,
      mission: this.active,
      pickup: this.pickupState(),
    };
  }
}

module.exports = { MissionService, MissionError };
