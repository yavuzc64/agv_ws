'use strict';

const { EventEmitter } = require('node:events');
const { MODE_IDLE } = require('../ros/convert');
const { findAddress } = require('./addresses');

/** Manager'in teslimat evreleri (ManagerState.mission_phase). */
const PHASE = Object.freeze({
  IDLE: 'idle', DRIVING: 'driving', WAITING: 'waiting_confirm', RETURNING: 'returning',
});
/** Harita degisirken manager'in ManagerState.message icine yazdigi metin. */
const MAP_SWITCH_TEXT = 'harita degisiyor';
/** Bir seferde gonderilebilecek en cok durak sayisi. */
const MAX_STOPS = 30;
const IDLE_MISSION = Object.freeze({
  stops: [], index: 0, waiting_confirm: false, phase: PHASE.IDLE, message: '',
});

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
 * Teslimat gorevi mantigi; ROS ve HTTP'den bagimsizdir, bu yuzden ROS'suz test edilir.
 * Gorevi agv_manager yurutur (/agv_manager/mission): durak sirasi, durakta teslim onayi ve
 * terminale donus onundadir. Bu sinif gorevi baslatir/onaylar ve sonuclari ManagerState
 * mission_* alanlarindaki evre gecislerinden okur; bu yuzden konsoldan baslatilan gorev de gorunur.
 * Serbest koordinat KABUL ETMEZ: yalniz yayinlanmis harita paketlerinin adreslerine gidilir.
 * Olaylar: 'mission' (gorev gorunumu), 'pickup' ({pending, waypoint_id?, name?}), 'result'
 * ({status, waypoint_id, name}); status SUCCEEDED (durak), ABORTED (durak basarisiz), CANCELED.
 */
class MissionService extends EventEmitter {
  /**
   * @param {{ros:object}} deps ROS istemcisi.
   */
  constructor({ ros }) {
    super();
    this.ros = ros;
    this.previous = null;
    this.pickup = null;
    this.confirmedKey = null;
    this.lastStop = null;
    this.viewJson = '';
    // Ilk dinleyici olmali: medya ve SSE durumu islemeden once gorev sonucu belli olsun.
    ros.on('state', (state) => this.track(state));
    if (ros.lastState) this.track(ros.lastState);
  }

  /**
   * Durumdaki gorev evresini bir oncekiyle karsilastirir; gecise gore sonuc ve onay duyurur.
   * @param {object} state Manager durumu (JSON).
   * @returns {void}
   */
  track(state) {
    const now = state.mission || IDLE_MISSION;
    const before = this.previous;
    this.previous = now;
    if (now.phase !== PHASE.IDLE && now.phase !== PHASE.RETURNING) {
      this.lastStop = this.describe(now.stops[now.index]);
    }
    this.syncPickup(now);
    this.syncView();
    if (!before) return;
    const stop = this.describe(before.stops[before.index]);
    if (before.phase === PHASE.DRIVING && now.phase === PHASE.WAITING) this.finish('SUCCEEDED', stop);
    else if (before.phase === PHASE.DRIVING && now.phase === PHASE.RETURNING) this.finish('ABORTED', stop);
    else if ([PHASE.DRIVING, PHASE.WAITING].includes(before.phase) && now.phase === PHASE.IDLE) {
      this.finish('CANCELED', stop);
    }
  }

  /**
   * Duraga ait sonucu duyurur.
   * @param {string} status SUCCEEDED, ABORTED veya CANCELED.
   * @param {{waypoint_id:string,name:string}|null} stop Sonuclanan durak.
   * @returns {void}
   */
  finish(status, stop) {
    this.emit('result', { status, waypoint_id: stop?.waypoint_id ?? null, name: stop?.name ?? '' });
  }

  /**
   * Genel kimligi tablet kaydina cevirir.
   * @param {string|undefined} globalId <map_id>/<adres>.
   * @returns {{waypoint_id:string,local_id:string,name:string,floor:string}|null} Durak ya da null.
   */
  describe(globalId) {
    if (!globalId) return null;
    const found = this.ros.lastAddresses?.addresses.find((a) => a.global_id === globalId);
    const local = globalId.slice(globalId.indexOf('/') + 1);
    return {
      waypoint_id: globalId, local_id: found?.id ?? local, name: found?.name ?? local,
      floor: found?.floor ?? '',
    };
  }

  /**
   * Teslim onayi durumunu manager evresinden turetir; degistiyse 'pickup' duyurur.
   * Onay verilen duraga stale durum ulasirsa onay tekrar istenmez.
   * @param {object} mission Manager gorev alanlari.
   * @returns {void}
   */
  syncPickup(mission) {
    if (mission.phase !== PHASE.WAITING) this.confirmedKey = null;
    const key = `${mission.index}:${mission.stops.join(',')}`;
    const pending = mission.phase === PHASE.WAITING && key !== this.confirmedKey;
    const stop = pending ? this.describe(mission.stops[mission.index]) : null;
    const next = stop ? { waypoint_id: stop.waypoint_id, name: stop.name } : null;
    if (JSON.stringify(next) === JSON.stringify(this.pickup)) return;
    this.pickup = next;
    this.emit('pickup', this.pickupState());
  }

  /**
   * Gorev gorunumu degistiyse 'mission' olayini yayar.
   * @returns {void}
   */
  syncView() {
    const view = this.missionView();
    const json = JSON.stringify(view);
    if (json === this.viewJson) return;
    this.viewJson = json;
    this.emit('mission', view);
  }

  /**
   * Tablete gidecek gorev gorunumu: duraklar ad ve katla birlikte, manager sirasiyla.
   * @returns {object} phase, active, index, total, waiting_confirm, message, stops[].
   */
  missionView() {
    const mission = this.previous || IDLE_MISSION;
    const stops = mission.stops.map((id) => {
      const { waypoint_id: waypointId, name, floor } = this.describe(id);
      return { id: waypointId, name, floor };
    });
    return {
      phase: mission.phase, active: mission.phase !== PHASE.IDLE, index: mission.index,
      total: stops.length, waiting_confirm: mission.phase === PHASE.WAITING,
      message: mission.message, stops,
    };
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
   * Medya sablonlari icin gidilen duragin yerel kimligi.
   * @param {{includeFinished?:boolean}} [opts] Biten (iptal edilmis) gorevin son duragi da sayilsin mi.
   * @returns {string|null} Yerel adres kimligi; terminale donerken ya da gorev yokken null.
   */
  targetId({ includeFinished = false } = {}) {
    const phase = this.previous?.phase ?? PHASE.IDLE;
    if (phase === PHASE.RETURNING) return null;
    if (phase === PHASE.IDLE && !includeFinished) return null;
    return this.lastStop?.local_id ?? null;
  }

  /**
   * Kullanici girdisini genel kimliklere cevirir ve ayni duragi tekrarlamaz.
   * @param {string[]} queries Adres kimligi, genel kimlik ya da oda numaralari.
   * @returns {string[]} Genel kimlikler, verilen sirayla.
   * @throws {MissionError} Liste bos/cok uzunsa ya da adres yoksa.
   */
  resolveStops(queries) {
    if (queries.length === 0) throw new MissionError(400, 'bad_request', 'en az bir hedef gerekli');
    if (queries.length > MAX_STOPS) {
      throw new MissionError(400, 'bad_request', `en cok ${MAX_STOPS} hedef secilebilir`);
    }
    const table = this.ros.lastAddresses;
    if (!table) throw new MissionError(503, 'no_addresses', 'adres listesi henuz gelmedi');
    const ids = queries.map((query) => {
      const address = findAddress(table, query);
      if (!address) throw new MissionError(404, 'waypoint_not_found', `nokta yok: ${query}`);
      return address.global_id;
    });
    return [...new Set(ids)];
  }

  /**
   * Baslatma on kosullarini denetler.
   * @returns {object} Manager durumu.
   * @throws {MissionError} Robot hazir degilse.
   */
  checkStartable() {
    const state = this.ros.lastState;
    if (!state) throw new MissionError(503, 'no_state', 'agv_manager durumu henuz gelmedi');
    if ((state.message || '').includes(MAP_SWITCH_TEXT)) {
      throw new MissionError(409, 'map_switching', 'harita degisiyor, biraz bekleyin');
    }
    if (state.mission?.phase && state.mission.phase !== PHASE.IDLE) {
      throw new MissionError(409, 'mission_active', 'bir teslimat gorevi zaten suruyor');
    }
    if (state.mode_code !== MODE_IDLE) {
      throw new MissionError(409, 'not_idle', `robot hazir degil: ${state.mode}`);
    }
    return state;
  }

  /**
   * Secilen adreslere teslimat gorevi baslatir; gelistirici arayuzundeki "Teslimat" ile ayni servistir.
   * Tek hedef tek duraklik gorevdir; son teslim onayindan sonra robot terminale doner.
   * @param {string[]} waypointIds Adres kimlikleri (tabletten genel kimlik gelir).
   * @returns {Promise<{waypoint_ids:string[],accepted:boolean,message:string}>} Baslatma sonucu.
   * @throws {MissionError} On kosul saglanmazsa ya da manager reddederse.
   */
  async start(waypointIds) {
    this.requireRos();
    const stops = this.resolveStops(waypointIds);
    this.checkStartable();
    const reply = await this.ros.missionCommand('start', stops);
    if (!reply.accepted) {
      throw new MissionError(409, 'goal_rejected', reply.message || 'agv_manager gorevi reddetti');
    }
    return { waypoint_ids: stops, accepted: true, message: reply.message };
  }

  /**
   * Gorevi birakir (asansor gorevi dahil); robot oldugu yerde kalir. Gorev yokken de zararsizdir.
   * @returns {Promise<{success:boolean,message:string}>} ROS cevabi.
   * @throws {MissionError} ROS bagli degilse.
   */
  async stop() {
    this.requireRos();
    return this.ros.cancel();
  }

  /**
   * Duraktaki teslimi onaylar; konsoldaki "Teslim edildi" ile ayni servistir.
   * Onay beklenmiyorsa zararsizdir (cift dokunma).
   * @returns {Promise<{pending:boolean}>} Yeni teslim durumu.
   * @throws {MissionError} ROS bagli degilse ya da manager reddederse.
   */
  async confirmPickup() {
    this.requireRos();
    if (!this.pickup) return this.pickupState();
    const key = `${this.previous.index}:${this.previous.stops.join(',')}`;
    const reply = await this.ros.missionCommand('confirm');
    if (!reply.accepted) throw new MissionError(409, 'pickup_rejected', reply.message);
    this.confirmedKey = key;
    this.syncPickup(this.previous);
    return this.pickupState();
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
   * Kapi beklemesini ayni asansorde bastan baslatir ("Tekrar dene") ve kapi onayini kendisi verir.
   * @returns {Promise<{success:boolean,message:string}>} ROS cevabi.
   * @throws {MissionError} Kapi onayi beklenmiyorsa ya da manager reddederse.
   */
  async retryElevator() {
    this.requireDoorWait();
    const reply = await this.ros.elevatorRetry();
    if (!reply.success) throw new MissionError(409, 'elevator_rejected', reply.message);
    // Kullanici kapi onayini zaten verdi (tekrar dene yalniz ondan sonra gorunur): kapi kontrolu
    // ikinci bir onay istemeden surer. Manager onay beklemiyorsa ret zararsizdir.
    await this.ros.elevatorConfirm().catch(() => undefined);
    return reply;
  }

  /**
   * Asansoru kullanilamaz isaretler; manager ayni hedef icin siradaki asansore gecer.
   * Baska yol yoksa manager reddeder ve bekleme surer.
   * @returns {Promise<{success:boolean,message:string}>} ROS cevabi.
   * @throws {MissionError} Kapi onayi beklenmiyorsa ya da gecilecek asansor yoksa.
   */
  async elevatorUnavailable() {
    this.requireDoorWait();
    const reply = await this.ros.elevatorSwitch();
    if (!reply.success) throw new MissionError(409, 'elevator_switch_rejected', reply.message);
    return reply;
  }

  /**
   * Manager kapi karari beklemiyorsa hata verir (retry ve switch yalniz kapi onayi ya da durmus
   * kabine giris beklenirken gecerlidir).
   * @returns {void}
   * @throws {MissionError} ROS bagli degilse ya da kapi onayi beklenmiyorsa.
   */
  requireDoorWait() {
    this.requireRos();
    const state = this.ros.lastState;
    const waiting = state?.elevator_waiting_for;
    // door_open ya da durmus kabine giris (resume, asama 1): manager'daki is_door_decision.
    if (waiting !== 'door_open' && !(waiting === 'resume' && state?.elevator_stage === 1)) {
      throw new MissionError(409, 'elevator_changed', 'asansor kapisi beklenmiyor');
    }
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
   * Tablete gidecek anlik durum ozetini uretir.
   * @returns {object} state, pose, battery, mission (gorunum), pickup.
   */
  snapshot() {
    return {
      ros_connected: this.ros.isConnected(),
      state: this.ros.lastState,
      pose: this.ros.lastPose,
      battery: this.ros.lastBattery,
      mission: this.missionView(),
      pickup: this.pickupState(),
    };
  }
}

module.exports = { MissionService, MissionError, PHASE };
