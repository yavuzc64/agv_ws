'use strict';

const { EventEmitter } = require('node:events');
const { managerStateToJson, poseToJson, batteryToJson, addressListToJson } = require('./convert');
const { MissionError } = require('../mission/missionService');

const REPLY_TIMEOUT_MS = 5000;

/**
 * Servisi cagirip cevabini Promise olarak dondurur.
 * @param {object} client rclnodejs servis istemcisi.
 * @param {object} request Istek govdesi.
 * @param {number} waitMs Sunucuyu bekleme suresi [ms].
 * @returns {Promise<object>} Servis cevabi.
 * @throws {MissionError} Sunucu yoksa ya da cevap gelmezse.
 */
async function callService(client, request, waitMs) {
  if (!await client.waitForService(waitMs)) {
    throw new MissionError(503, 'manager_unavailable', 'agv_manager servisi yok');
  }
  return new Promise((resolve, reject) => {
    const timer = setTimeout(
      () => reject(new MissionError(504, 'manager_timeout', 'agv_manager cevap vermedi')),
      REPLY_TIMEOUT_MS);
    client.sendRequest(request, (response) => {
      clearTimeout(timer);
      resolve(response);
    });
  });
}

/**
 * rclnodejs ile ROS 2 DDS'e katilan istemci; gelistirici arayuzunun (agv_console) kullanici
 * islemleriyle ayni agv_manager servislerini cagirir. Yeni mesaj tipi tanimlamaz.
 * Adresler butun katlarin tablosudur (/agv_manager/all_addresses).
 * Olaylar: 'state', 'pose', 'battery', 'addresses'.
 */
class RosClient extends EventEmitter {
  /**
   * @param {object} cfg ros ayarlari (config/mobile_server.yaml).
   */
  constructor(cfg) {
    super();
    this.cfg = cfg;
    this.connected = false;
    this.lastState = null;
    this.lastPose = null;
    this.lastBattery = null;
    this.lastAddresses = null;
  }

  /**
   * ROS dugumunu, abonelikleri ve servis istemcilerini kurar.
   * @returns {Promise<void>} Kurulum bitince cozulur.
   */
  async start() {
    // Kabuktaki ROS_DOMAIN_ID onceliklidir: test kimligiyle acilan sunucu gercek robota baglanmasin.
    if (!process.env.ROS_DOMAIN_ID) process.env.ROS_DOMAIN_ID = String(this.cfg.domain_id);
    this.rclnodejs = require('rclnodejs');
    await this.rclnodejs.init();
    this.node = this.rclnodejs.createNode('mobile_server');
    this.subscribe();
    this.createClients();
    this.rclnodejs.spin(this.node);
    this.connected = true;
  }

  /**
   * agv_manager servis istemcilerini kurar.
   * @returns {void}
   */
  createClients() {
    const client = (type, name) => this.node.createClient(type, name);
    this.clients = {
      cancel: client('std_srvs/srv/Trigger', this.cfg.cancel_service),
      acknowledge: client('std_srvs/srv/Trigger', this.cfg.acknowledge_service),
      elevator: client('agv_nav_msgs/srv/ElevatorCommand', this.cfg.elevator_service),
      mission: client('agv_nav_msgs/srv/SetMission', this.cfg.mission_service),
    };
  }

  /**
   * Durum, adres, poz ve batarya konularina abone olur.
   * @returns {void}
   */
  subscribe() {
    const { QoS } = this.rclnodejs;
    // Durum ve adresler transient_local; gec baglanan istemci son degeri alsin.
    const latched = new QoS();
    latched.durability = QoS.DurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    latched.reliability = QoS.ReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    latched.depth = 1;
    this.node.createSubscription('agv_nav_msgs/msg/ManagerState', this.cfg.state_topic,
      { qos: latched }, (msg) => this.publish('state', managerStateToJson(msg)));
    this.node.createSubscription('agv_nav_msgs/msg/AddressList', this.cfg.all_addresses_topic,
      { qos: latched }, (msg) => this.publish('addresses', addressListToJson(msg)));
    this.node.createSubscription('geometry_msgs/msg/PoseWithCovarianceStamped',
      this.cfg.pose_topic, (msg) => this.publish('pose', poseToJson(msg)));
    this.node.createSubscription('sensor_msgs/msg/BatteryState', this.cfg.battery_topic,
      (msg) => this.publish('battery', batteryToJson(msg)));
  }

  /**
   * Son degeri saklar ve olayi yayar.
   * @param {string} kind Olay adi: state, addresses, pose veya battery.
   * @param {object} value JSON deger.
   * @returns {void}
   */
  publish(kind, value) {
    const slot = {
      state: 'lastState', addresses: 'lastAddresses', pose: 'lastPose', battery: 'lastBattery',
    }[kind];
    this[slot] = value;
    this.emit(kind, value);
  }

  /**
   * Bagli olup olmadigini soyler.
   * @returns {boolean} ROS dugumu kurulduysa true.
   */
  isConnected() {
    return this.connected;
  }

  /**
   * Adsiz bir manager servisini cagirir.
   * @param {string} name createClients anahtari.
   * @param {object} request Istek govdesi.
   * @returns {Promise<object>} Servis cevabi.
   */
  call(name, request) {
    return callService(this.clients[name], request, this.cfg.server_wait_s * 1000);
  }

  /**
   * Teslimat gorevi komutu yollar (/agv_manager/mission).
   * @param {string} command start, confirm, cancel ya da go_terminal.
   * @param {string[]} [stops] start icin duraklar (<map_id>/<adres>).
   * @returns {Promise<{accepted:boolean,message:string}>} Manager cevabi.
   */
  async missionCommand(command, stops = []) {
    const { accepted, message } = await this.call('mission', { command, stops });
    return { accepted, message };
  }

  /**
   * Suren ya da askidaki gorevi birakir.
   * @returns {Promise<{success:boolean,message:string}>} Servis cevabi.
   */
  async cancel() {
    const { success, message } = await this.call('cancel', {});
    return { success, message };
  }

  /**
   * Yardim cagrisini kapatir ve basarisiz gruplari yeniden dener.
   * @returns {Promise<{success:boolean,message:string}>} Servis cevabi.
   */
  async acknowledge() {
    const { success, message } = await this.call('acknowledge', {});
    return { success, message };
  }

  /**
   * Asansor gorevinin bekleyen onayini verir (kapi acik, kata gelindi, devam).
   * @returns {Promise<{success:boolean,message:string}>} Servis cevabi.
   */
  async elevatorConfirm() {
    return this.elevatorCommand('confirm');
  }

  /**
   * Kapi beklemesini ayni asansorde yeniden baslatir.
   * @returns {Promise<{success:boolean,message:string}>} Servis cevabi.
   */
  async elevatorRetry() {
    return this.elevatorCommand('retry');
  }

  /**
   * Asansoru kullanilamaz isaretler; manager siradaki asansore gecer.
   * @returns {Promise<{success:boolean,message:string}>} Servis cevabi.
   */
  async elevatorSwitch() {
    return this.elevatorCommand('switch');
  }

  /**
   * Asansor komutu yollar (/agv_manager/elevator); asansoru manager secer, kimlik bos gider.
   * @param {string} command confirm, retry ya da switch.
   * @returns {Promise<{success:boolean,message:string}>} Servis cevabi.
   */
  async elevatorCommand(command) {
    const { accepted, message } = await this.call(
      'elevator', { command, elevator_id: '', target_floor: '' });
    return { success: accepted, message };
  }

  /**
   * ROS dugumunu kapatir.
   * @returns {Promise<void>} Kapanis bitince cozulur.
   */
  async stop() {
    this.connected = false;
    if (this.rclnodejs) await this.rclnodejs.shutdown();
  }
}

module.exports = { RosClient };
