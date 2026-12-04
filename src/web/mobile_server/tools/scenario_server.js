'use strict';
// ROS'suz deneme sunucusu: oda_102 hedefinde uzun, cok durumlu bir yolculuk, oda_301 hedefinde
// asansor yardimi (iki onay: kapi acik, kata gelindi) oynatir; digerleri 15 sn.
// Kullanim (paket kokunden): npm run start:scenario   Ses secimi: MOBILE_SERVER_VOICE=kadin
const path = require('node:path');
process.env.MOBILE_SERVER_CONFIG ||= path.join(__dirname, '..', 'config', 'mobile_server.dev.yaml');
const P = path.join(__dirname, '..', 'src');
const { loadConfig } = require(`${P}/config`);
const { MissionService } = require(`${P}/mission/missionService`);
const { MediaService } = require(`${P}/media/mediaService`);
const { createServer } = require(`${P}/api/server`);
const { MockRos, readAddressFile } = require(`${P}/ros/mockRos`);

const log = (m) => console.log(`${new Date().toTimeString().slice(0, 8)} ${m}`);
const S = { follow: ['NAVIGATING', 3, 'FOLLOW', 2], blocked: ['NAVIGATING', 3, 'BLOCKED', 3],
  recover: ['RECOVERING', 4, 'RECOVER', 6], help: ['HELP', 5, 'STUCK', 5] };

class ScenarioRos extends MockRos {
  constructor(table) { super({ table }); this.timers = []; this.resume = null; }
  clear() { this.timers.forEach(clearTimeout); this.timers = []; clearInterval(this.feed); this.resume = null; }
  at(sec, job) { this.timers.push(setTimeout(job, sec * 1000)); }
  go(name, message = '') {
    const state = this.makeState(...S[name], message);
    log(`durum: ${state.mode}/${state.task_state}`);
    this.setState(state);
  }
  drive(from, seconds) {
    let left = from;
    clearInterval(this.feed);
    this.feed = setInterval(() => {
      left = Math.max(0.3, left - from / seconds);
      if (this.lastState.task_state === 'FOLLOW') this.emit('goal_feedback', { distance_remaining: Math.round(left * 10) / 10 });
    }, 1000);
  }
  elevator(message, waitingFor = '') {
    const state = this.makeState('ELEVATOR', 7, waitingFor ? 'ELEVATOR_WAIT' : 'ELEVATOR',
      waitingFor ? 14 : 13, message);
    log(`durum: ${state.mode}/${state.task_state} ${waitingFor}`);
    this.setState({ ...state, elevator_id: 'a1', elevator_waiting_for: waitingFor,
      elevator_target_floor: '3' });
  }
  waitFor(waitingFor, message, next) {
    this.clear();
    this.resume = next;
    this.elevator(message, waitingFor);
  }
  ride(message, seconds, next) {
    this.clear();
    this.elevator(message);
    this.at(seconds, next);
  }
  elevatorTrip() {
    // Iki onay: binmek icin kapi acik, cikmak icin hedef katta kapi acik. Ikincisinden sonra cikis
    // ve yeni haritada ilerleme kendiliginden surer.
    const leave = () => this.ride('kabinden ve odadan cikiliyor', 10, () => this.finalLeg());
    const cabin = () => this.waitFor('floor_ready', 'hedef kata gelindi, kapi onayi bekleniyor', leave);
    const enter = () => this.ride('kabine giriliyor', 8, cabin);
    this.at(8, () => this.waitFor('door_open', 'asansor kapisi onayi bekleniyor', enter));
  }
  async elevatorConfirm() {
    const next = this.resume;
    if (!this.lastState.elevator_waiting_for || !next) {
      return { success: false, message: 'reddedildi: onay beklenmiyor' };
    }
    log('asansor onayi');
    this.resume = null;
    next();
    return { success: true, message: 'onay verildi' };
  }
  arrive() {
    this.clear();
    log('vardi');
    this.setState(this.makeState('IDLE', 1, 'DONE', 8, ''));
  }
  finalLeg() {
    this.clear();
    this.go('follow', 'son bölüm');
    this.drive(8, 20);
    this.at(20, () => this.arrive());
  }
  async goToAddress(address) {
    const found = this.lastAddresses.addresses.find((a) => a.id === address);
    if (!found) return { accepted: false, message: `adres bulunamadi: ${address}` };
    this.clear();
    this.goal = { x: found.x, y: found.y, yaw: found.yaw };
    const long = address === 'oda_102';
    const lift = address === 'oda_301';
    log(`hedef alindi (${long ? 'uzun senaryo' : lift ? 'asansor senaryosu' : 'kisa, 15 sn'})`);
    this.go('follow');
    if (lift) {
      this.elevatorTrip();
      return { accepted: true, message: 'tamam' };
    }
    if (!long) {
      this.drive(10, 15);
      this.at(15, () => this.arrive());
      return { accepted: true, message: 'tamam' };
    }
    this.drive(30, 80);
    this.at(25, () => this.go('blocked', 'önde engel var'));
    this.at(42, () => this.go('follow'));
    this.at(55, () => this.go('recover', 'kurtarma manevrası'));
    this.at(70, () => {
      this.go('help', 'yardım bekleniyor (onay vermezseniz 30 sn sonra devam eder)');
      this.resume = () => this.finalLeg();
      this.at(30, () => this.finalLeg());
    });
    return { accepted: true, message: 'tamam' };
  }
  async acknowledge() { log('yardim onayi'); if (this.resume && this.lastState.mode === 'HELP') this.resume(); return { success: true, message: 'tamam' }; }
  async cancel() {
    this.clear();
    log('iptal');
    this.setState(this.makeState('IDLE', 1, 'NONE', 0, ''));
    return { success: true, message: 'iptal' };
  }
  async stop() { this.clear(); this.connected = false; }
}

(async () => {
  const cfg = loadConfig();
  const ros = new ScenarioRos(readAddressFile(cfg.mock.addresses_file));
  await ros.start();
  const mission = new MissionService({ ros, confirmPickup: cfg.mission.confirm_pickup });
  mission.on('pickup', (p) => log(`teslim onayi ${p.pending ? 'bekleniyor' : 'alindi'}`));
  const media = new MediaService({ cfg: cfg.media, ros, mission });
  media.start();
  media.on('event', (name, d) => {
    if (name === 'cue' || name === 'scene') log(`${name}: ${d.id || '(yok)'}`);
  });
  const server = createServer({ ros, mission, media, ui: cfg.ui, pushHz: cfg.server.status_push_hz });
  server.on('request', (req) => { if (req.url.includes('/media/files/')) log(`dosya istegi ${media.catalog.bySha.get(req.url.split('/').pop())?.path.split('/files/')[1]}`); });
  server.on('error', (e) => { console.error(e.message); process.exit(1); });
  server.listen(cfg.server.port, '0.0.0.0', () => log(`test sunucusu ${cfg.server.port}`));
})();
