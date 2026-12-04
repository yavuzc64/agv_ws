'use strict';

const fs = require('node:fs');
const { EventEmitter } = require('node:events');
const YAML = require('yaml');

const SAMPLE_ADDRESSES = [
  { id: 'sarj_1', name: 'Sarj istasyonu', room: '', x: 1.2, y: -3.0, yaw: 0.8 },
  { id: 'oda_205', name: 'Oda 205', room: '205', x: 4.0, y: 0.5, yaw: 0.0 },
];

/**
 * Yayinlanmis harita paketinin addresses.yaml bicimindeki dosyayi adres tablosu olarak okur.
 * @param {string} file Dosya yolu.
 * @returns {{map_id:string,floor:string,addresses:object[]}} Tablo.
 */
function readAddressFile(file) {
  const { addresses } = YAML.parse(fs.readFileSync(file, 'utf8'));
  return { map_id: addresses[0]?.map_id || 'mock', floor: addresses[0]?.floor || '0', addresses };
}

/**
 * ROS'suz gelistirme ve test icin RosClient arayuzunu taklit eden sahte istemci.
 * Adres istegi gelince NAVIGATING, sure dolunca IDLE/DONE yayinlar; hicbir donanima dokunmaz.
 */
class MockRos extends EventEmitter {
  /**
   * @param {{travelMs?:number, table?:object}} [opts] travelMs: sahte gidis suresi [ms];
   *   table: adres tablosu.
   */
  constructor(opts = {}) {
    super();
    this.travelMs = opts.travelMs ?? 3000;
    this.connected = false;
    this.timer = null;
    this.calls = [];
    this.lastState = this.makeState('IDLE', 1, 'NONE', 0, '');
    this.lastPose = { x: 0, y: 0, yaw: 0 };
    this.lastBattery = { percentage: 80.0, voltage: 48.0 };
    this.lastAddresses = opts.table ?? {
      map_id: 'mock', floor: '0',
      addresses: SAMPLE_ADDRESSES.map((a) => ({ ...a, map_id: 'mock', floor: '0' })),
    };
  }

  /**
   * Durum kaydi uretir.
   * @param {string} mode Mod adi.
   * @param {number} modeCode Mod kodu.
   * @param {string} task Gorev durumu adi.
   * @param {number} taskCode Gorev durumu kodu.
   * @param {string} message Serbest metin.
   * @returns {object} ManagerState JSON'u ile ayni bicim.
   */
  makeState(mode, modeCode, task, taskCode, message) {
    return {
      mode, mode_code: modeCode, task_state: task, task_state_code: taskCode,
      goal: this.goal ?? { x: 0, y: 0, yaw: 0 }, retry_count: 0, message,
      map_id: 'mock', floor: '0', elevator_id: '', elevator_waiting_for: '',
      elevator_target_floor: '',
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
   * Adres hedefini kabul eder ve sahte gidisi baslatir.
   * @param {string} address Adres kimligi.
   * @returns {Promise<{accepted:boolean,message:string}>} Bilinen adres icin kabul.
   */
  async goToAddress(address) {
    this.calls.push(['goToAddress', address]);
    const found = this.lastAddresses.addresses.find((a) => a.id === address);
    if (!found) return { accepted: false, message: `adres bulunamadi: ${address}` };
    clearTimeout(this.timer);
    this.goal = { x: found.x, y: found.y, yaw: found.yaw };
    this.setState(this.makeState('NAVIGATING', 3, 'FOLLOW', 2, 'sahte gidis'));
    this.timer = setTimeout(
      () => this.setState(this.makeState('IDLE', 1, 'DONE', 8, '')), this.travelMs);
    return { accepted: true, message: 'hedef baslatildi' };
  }

  /**
   * Sahte gorevi birakir.
   * @returns {Promise<{success:boolean,message:string}>} Basari cevabi.
   */
  async cancel() {
    this.calls.push(['cancel']);
    clearTimeout(this.timer);
    this.setState(this.makeState('IDLE', 1, 'NONE', 0, ''));
    return { success: true, message: 'iptal' };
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
    if (!this.lastState.elevator_waiting_for) {
      return { success: false, message: 'reddedildi: onay beklenmiyor' };
    }
    this.setState(this.makeState('IDLE', 1, 'NONE', 0, ''));
    return { success: true, message: 'onay verildi' };
  }

  /**
   * Zamanlayicilari durdurur.
   * @returns {Promise<void>} Hemen cozulur.
   */
  async stop() {
    clearTimeout(this.timer);
    this.connected = false;
  }
}

module.exports = { MockRos, readAddressFile };
