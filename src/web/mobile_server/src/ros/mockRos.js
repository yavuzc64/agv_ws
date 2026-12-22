'use strict';

const fs = require('node:fs');
const { EventEmitter } = require('node:events');
const YAML = require('yaml');
const { floorDistance } = require('../mission/addresses');

const SAMPLE_ADDRESSES = [
  { id: 'sarj_1', name: 'Sarj istasyonu', room: '', x: 1.2, y: -3.0, yaw: 0.8,
    map_id: 'zemin', floor: '-1', terminal: true },
  { id: 'oda_101', name: 'Oda 101', room: '101', x: 4.0, y: 0.5, yaw: 0.0,
    map_id: 'zemin', floor: '-1', terminal: false },
  { id: 'oda_205', name: 'Oda 205', room: '205', x: 4.0, y: 0.5, yaw: 0.0,
    map_id: 'kat2', floor: '2', terminal: false },
  { id: 'oda_206', name: 'Oda 206', room: '206', x: 6.0, y: 0.5, yaw: 0.0,
    map_id: 'kat2', floor: '2', terminal: false },
];

/**
 * Adres kaydina genel kimligi ve terminal alanini ekler.
 * @param {object} address addresses.yaml kaydi.
 * @returns {object} Tam adres kaydi.
 */
function completeAddress(address) {
  return { terminal: false, ...address, global_id: `${address.map_id}/${address.id}` };
}

/**
 * Yayinlanmis harita paketinin addresses.yaml bicimindeki dosyayi adres tablosu olarak okur;
 * ilk adresin haritasi etkin harita sayilir.
 * @param {string} file Dosya yolu.
 * @returns {{map_id:string,floor:string,addresses:object[]}} Tablo.
 */
function readAddressFile(file) {
  const { addresses } = YAML.parse(fs.readFileSync(file, 'utf8'));
  return {
    map_id: addresses[0]?.map_id || 'mock', floor: addresses[0]?.floor || '0',
    addresses: addresses.map(completeAddress),
  };
}

/**
 * ROS'suz gelistirme ve test icin RosClient arayuzunu taklit eden sahte istemci; agv_manager'in
 * teslimat gorevini taklit eder: duraga surus, durakta teslim onayi, son onaydan sonra terminale
 * donus. Baska kattaki durak icin asansor onaylari (kapi acik, kata gelindi) de oynatilir.
 * Hicbir donanima dokunmaz.
 */
class MockRos extends EventEmitter {
  /**
   * @param {{travelMs?:number, rideMs?:number, alternatives?:number, table?:object}} [opts]
   *   travelMs: duraga sahte gidis suresi [ms]; rideMs: asansor yolculugu [ms]; alternatives:
   *   "kullanilamiyor" ile gecilebilecek yedek asansor sayisi; table: adres tablosu.
   */
  constructor(opts = {}) {
    super();
    this.travelMs = opts.travelMs ?? 3000;
    this.rideMs = opts.rideMs ?? this.travelMs;
    // Asansore gidis suresi, onaydan sonraki kapi kontrol suresi [ms] ve kapisi acilmayan asansorler.
    this.approachMs = opts.approachMs ?? 0;
    this.doorCheckMs = opts.doorCheckMs ?? 0;
    this.badElevators = new Set(opts.badElevators ?? []);
    this.alternatives = opts.alternatives ?? 1;
    this.connected = false;
    this.timers = [];
    this.calls = [];
    this.pending = null;
    this.elevatorId = '';
    this.mission = { phase: 'idle', stops: [], index: 0, message: '' };
    this.lastAddresses = opts.table ?? {
      map_id: 'zemin', floor: '-1', addresses: SAMPLE_ADDRESSES.map(completeAddress),
    };
    this.lastState = this.makeState('IDLE', 1, 'NONE', 0, '');
    this.lastPose = { x: 0, y: 0, yaw: 0 };
    this.lastBattery = { percentage: 80.0, voltage: 48.0 };
  }

  /**
   * Durum kaydi uretir (gorev ve asansor alanlari dahil).
   * @param {string} mode Mod adi.
   * @param {number} modeCode Mod kodu.
   * @param {string} task Gorev durumu adi.
   * @param {number} taskCode Gorev durumu kodu.
   * @param {string} message Serbest metin.
   * @returns {object} ManagerState JSON'u ile ayni bicim.
   */
  makeState(mode, modeCode, task, taskCode, message) {
    const mission = {
      ...this.mission, stops: [...this.mission.stops],
      waiting_confirm: this.mission.phase === 'waiting_confirm',
    };
    return {
      mode, mode_code: modeCode, task_state: task, task_state_code: taskCode,
      goal: this.goal ?? { x: 0, y: 0, yaw: 0 }, retry_count: 0, message,
      map_id: this.lastAddresses.map_id, floor: this.lastAddresses.floor,
      elevator_id: this.elevatorId, elevator_waiting_for: this.pending?.step ?? '',
      elevator_target_floor: this.pending?.floor ?? '', elevator_exit_door: '',
      elevator_stage: this.pending?.stage ?? 0,
      elevator_alternatives: [], mission,
    };
  }

  /**
   * Sahte baglantiyi acar.
   * @returns {Promise<void>} Hemen cozulur.
   */
  async start() {
    this.connected = true;
  }

  /**
   * Bagli mi.
   * @returns {boolean} Her zaman start sonrasi true.
   */
  isConnected() {
    return this.connected;
  }

  /**
   * Durumu degistirir ve yayar.
   * @param {object} state Yeni durum.
   * @returns {void}
   */
  setState(state) {
    this.lastState = state;
    this.emit('state', state);
  }

  /**
   * Zamanlayici kurar; iptalde ve kapanista temizlenir.
   * @param {number} ms Bekleme [ms].
   * @param {function(): void} job Is.
   * @returns {void}
   */
  later(ms, job) {
    this.timers.push(setTimeout(job, ms));
  }

  /**
   * Bekleyen zamanlayicilari ve asansor onayini birakir.
   * @returns {void}
   */
  clear() {
    this.timers.forEach(clearTimeout);
    this.timers = [];
    this.pending = null;
    this.elevatorId = '';
  }

  /**
   * Gorev komutunu isler (start, confirm, go_terminal); agv_manager'in reddetme metinlerini taklit eder.
   * @param {string} command Komut.
   * @param {string[]} [stops] start icin genel kimlikler.
   * @returns {Promise<{accepted:boolean,message:string}>} Manager cevabi.
   */
  async missionCommand(command, stops = []) {
    this.calls.push(['mission', command, stops]);
    if (command === 'start') return this.startMission(stops);
    if (command === 'confirm') return this.confirmStop();
    return { accepted: false, message: `bilinmeyen komut: ${command}` };
  }

  /**
   * Duraklari kata gore (once bulunulan, sonra yakin katlar) dizip gorevi baslatir.
   * @param {string[]} stops Genel kimlikler.
   * @returns {{accepted:boolean,message:string}} Cevap.
   */
  startMission(stops) {
    if (this.mission.phase !== 'idle') {
      return { accepted: false, message: 'reddedildi: teslimat gorevi zaten suruyor' };
    }
    const missing = stops.find((id) => !this.addressOf(id));
    if (missing) return { accepted: false, message: `reddedildi: adres bulunamadi: ${missing}` };
    const floorOf = (id) => this.addressOf(id).floor;
    const ordered = stops.map((id, order) => ({ id, order }))
      .sort((a, b) => floorDistance(floorOf(a.id), this.lastAddresses.floor) -
        floorDistance(floorOf(b.id), this.lastAddresses.floor) || a.order - b.order)
      .map((item) => item.id);
    this.mission = { phase: 'driving', stops: ordered, index: 0, message: 'gorev basladi' };
    this.driveStop();
    return { accepted: true, message: `teslimat basladi: ${ordered.join(', ')}` };
  }

  /**
   * Durakta teslim onayini isler: sonraki durak ya da terminale donus.
   * @returns {{accepted:boolean,message:string}} Cevap.
   */
  confirmStop() {
    if (this.mission.phase !== 'waiting_confirm') {
      return { accepted: false, message: 'reddedildi: teslim onayi beklenmiyor' };
    }
    this.mission = { ...this.mission, index: this.mission.index + 1 };
    if (this.mission.index < this.mission.stops.length) this.driveStop();
    else this.returnToTerminal('duraklar tamam');
    return { accepted: true, message: 'teslim onaylandi' };
  }

  /**
   * Genel kimlikle adres bulur.
   * @param {string} globalId <map_id>/<adres>.
   * @returns {object|undefined} Adres.
   */
  addressOf(globalId) {
    return this.lastAddresses.addresses.find((a) => a.global_id === globalId);
  }

  /**
   * Siradaki duraga surer; durak baska kattaysa once asansor onaylari oynatilir.
   * @returns {void}
   */
  driveStop() {
    const address = this.addressOf(this.mission.stops[this.mission.index]);
    this.mission = { ...this.mission, phase: 'driving', message: `gidiliyor: ${address.global_id}` };
    this.goal = { x: address.x, y: address.y, yaw: address.yaw };
    this.setState(this.makeState('NAVIGATING', 3, 'FOLLOW', 2, 'sahte gidis'));
    const arrive = () => this.travel(address, () => {
      this.mission = { ...this.mission, phase: 'waiting_confirm',
        message: `teslim onayi bekleniyor: ${address.global_id}` };
      this.setState(this.makeState('IDLE', 1, 'DONE', 8, ''));
    });
    if (address.floor === this.lastAddresses.floor) arrive();
    else this.rideElevator(address, arrive);
  }

  /**
   * Son duraktan sonra (ya da elle) terminale surer.
   * @param {string} reason Gorev mesaji.
   * @returns {void}
   */
  returnToTerminal(reason) {
    const here = this.lastAddresses.floor;
    const terminals = this.lastAddresses.addresses.filter((a) => a.terminal);
    const terminal = terminals.find((a) => a.floor === here) || terminals[0];
    this.mission = { ...this.mission, phase: 'returning', message: `${reason}; terminale donuluyor` };
    this.setState(this.makeState('NAVIGATING', 3, 'FOLLOW', 2, 'terminale donus'));
    const done = () => {
      this.mission = { ...this.mission, phase: 'idle', message: 'terminale varildi' };
      this.setState(this.makeState('IDLE', 1, 'DONE', 8, ''));
    };
    if (!terminal) done();
    else if (terminal.floor === here) this.travel(terminal, done);
    else this.rideElevator(terminal, () => this.travel(terminal, done));
  }

  /**
   * Duraga sahte surusu oynatir; alt siniflar uzun senaryolar icin degistirir.
   * @param {object} address Hedef adres.
   * @param {function(): void} done Varista cagrilir.
   * @returns {void}
   */
  travel(address, done) {
    this.later(this.travelMs, done);
  }

  /**
   * Asansor onaylarini oynatir: kapi acik (binmek icin), yolculuk, kata gelindi (cikmak icin).
   * Ikincisinden sonra harita ve kat degisir ve cikis kendiliginden surer.
   * @param {object} target Varis adresi (baska katta).
   * @param {function(): void} done Cikistan sonra cagrilir.
   * @returns {void}
   */
  rideElevator(target, done) {
    this.elevatorId = 'asansor1';
    const arrived = () => {
      this.pending = null;
      this.elevatorId = '';
      this.lastAddresses = { ...this.lastAddresses, map_id: target.map_id, floor: target.floor };
      this.emit('addresses', this.lastAddresses);
      this.setState(this.makeState('NAVIGATING', 3, 'FOLLOW', 2, 'asansorden cikildi'));
      done();
    };
    const ride = () => {
      this.pending = null;
      this.setState(this.makeState('ELEVATOR', 7, 'ELEVATOR', 13, 'asansor yolculugu'));
      this.later(this.rideMs, () => this.waitFor('floor_ready', target.floor, arrived,
        'hedef kata gelindi, kapi onayi bekleniyor'));
    };
    // Kapi onayindan sonra kapi kontrolu: acilmayan asansorde sure dolunca yeniden onay beklenir.
    const checkDoor = () => {
      if (this.doorCheckMs <= 0 && !this.badElevators.has(this.elevatorId)) return ride();
      this.pending = null;
      this.setState(this.makeState('ELEVATOR', 7, 'ELEVATOR', 13, `${this.elevatorId}: kapi kontrol ediliyor`));
      return this.later(this.doorCheckMs, () => {
        if (!this.badElevators.has(this.elevatorId)) return ride();
        // Gercek manager gibi: kabine giris asamasi durur, devam onayi (resume) beklenir.
        return this.waitFor('resume', target.floor, checkDoor,
          `asama durdu (timeout); devam icin onay bekleniyor (${this.elevatorId})`, 1);
      });
    };
    const arriveAtElevator = () => this.waitFor('door_open', target.floor, checkDoor,
      'asansor kapisi onayi bekleniyor');
    if (this.approachMs <= 0) return arriveAtElevator();
    this.setState(this.makeState('NAVIGATING', 3, 'FOLLOW', 2, 'asansore gidiliyor'));
    return this.later(this.approachMs, arriveAtElevator);
  }

  /**
   * Asansor onayi bekleme durumunu yayar; onay gelince next calisir.
   * @param {string} step door_open ya da floor_ready.
   * @param {string} floor Hedef kat.
   * @param {function(): void} next Onaydan sonraki is.
   * @param {string} message Durum mesaji.
   * @returns {void}
   */
  waitFor(step, floor, next, message, stage = 0) {
    this.pending = { step, floor, next, stage };
    this.setState(this.makeState('ELEVATOR', 7, 'ELEVATOR_WAIT', 14, message));
  }

  /**
   * Sahte gorevi birakir.
   * @returns {Promise<{success:boolean,message:string}>} Gorev varsa basari.
   */
  async cancel() {
    this.calls.push(['cancel']);
    const active = this.mission.phase !== 'idle';
    this.clear();
    this.mission = { phase: 'idle', stops: [], index: 0, message: 'gorev iptal edildi' };
    this.setState(this.makeState('IDLE', 1, 'NONE', 0, ''));
    return { success: active, message: active ? 'gorev iptal edildi' : 'suren gorev yok' };
  }

  /**
   * Sahte yardim cagrisini kapatir.
   * @returns {Promise<{success:boolean,message:string}>} Basari cevabi.
   */
  async acknowledge() {
    this.calls.push(['acknowledge']);
    return { success: true, message: 'tamam' };
  }

  /**
   * Bekleyen sahte asansor onayini verir.
   * @returns {Promise<{success:boolean,message:string}>} Onay beklenmiyorsa basarisiz.
   */
  async elevatorConfirm() {
    this.calls.push(['elevatorConfirm']);
    if (!this.pending) return { success: false, message: 'reddedildi: onay beklenmiyor' };
    const { next } = this.pending;
    next();
    return { success: true, message: 'onay verildi' };
  }

  /**
   * Manager'daki is_door_decision: kapi onayi ya da durmus kabine giris beklenirken dogru.
   * @returns {boolean} Kapi karari bekleniyorsa true.
   */
  doorDecision() {
    const pending = this.pending;
    return pending?.step === 'door_open' || (pending?.step === 'resume' && pending.stage === 1);
  }

  /**
   * Kapi beklemesini yeniden baslatir (yalniz kapi onayi beklerken).
   * @returns {Promise<{success:boolean,message:string}>} Cevap.
   */
  async elevatorRetry() {
    this.calls.push(['elevatorRetry']);
    if (!this.doorDecision()) {
      return { success: false, message: 'reddedildi: kapi onayi beklenmiyor' };
    }
    // Tekrar denemede kapi bu sefer acilir; kapi kontrolu yeniden calisir (onay istenmez).
    this.badElevators.delete(this.elevatorId);
    this.pending.next();
    return { success: true, message: 'kapi beklemesi yeniden basladi' };
  }

  /**
   * Asansoru sorunlu isaretler; yedek varsa siradakine gecer, yoksa reddeder.
   * @returns {Promise<{success:boolean,message:string}>} Cevap.
   */
  async elevatorSwitch() {
    this.calls.push(['elevatorSwitch']);
    if (!this.doorDecision()) {
      return { success: false, message: 'reddedildi: kapi onayi beklenmiyor' };
    }
    if (this.alternatives <= 0) {
      return { success: false, message: `reddedildi: ${this.elevatorId} disinda asansor yok` };
    }
    this.alternatives -= 1;
    const bad = this.elevatorId;
    this.elevatorId = 'asansor2';
    this.setState(this.makeState('ELEVATOR', 7, 'ELEVATOR_WAIT', 14,
      `${bad} sorunlu isaretlendi; asansor2 ile devam`));
    return { success: true, message: `${bad} sorunlu isaretlendi` };
  }

  /**
   * Zamanlayicilari durdurur.
   * @returns {Promise<void>} Hemen cozulur.
   */
  async stop() {
    this.clear();
    this.connected = false;
  }
}

module.exports = { MockRos, readAddressFile, SAMPLE_ADDRESSES };
