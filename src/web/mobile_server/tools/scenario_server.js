'use strict';
// ROS'suz deneme sunucusu: oda_102 durakta uzun, cok durumlu yolculuk; baska kattaki durakta
// asansor akisi (asansore gidis 10 sn, kapi onayi, 6 sn kapi kontrolu; asansor1 kapisi hic acilmaz,
// asansor2 acilir); digerleri 15 sn. Teslim onayi manager gibi mock'tan gelir.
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
  constructor(table) { super({ table, travelMs: 15000, rideMs: 8000, approachMs: 10000, doorCheckMs: 6000,
      badElevators: ['asansor1'] }); }
  /** oda_102 durak: uzun, cok durumlu yolculuk; digerleri 15 sn. */
  travel(address, done) {
    if (address.id !== 'oda_102') {
      log(`durak ${address.global_id}: kisa, 15 sn`);
      return super.travel(address, done);
    }
    log('durak oda_102: uzun senaryo');
    const set = (name, message = '') => this.setState(this.makeState(...S[name], message));
    this.later(25000, () => set('blocked', 'önde engel var'));
    this.later(42000, () => set('follow'));
    this.later(55000, () => set('recover', 'kurtarma manevrası'));
    this.later(70000, () => set('help', 'yardım bekleniyor (onay vermezseniz 30 sn sonra devam eder)'));
    this.later(100000, () => { set('follow', 'son bölüm'); this.later(8000, done); });
    return undefined;
  }
  async acknowledge() {
    log('yardim onayi');
    return super.acknowledge();
  }
}

(async () => {
  const cfg = loadConfig();
  const ros = new ScenarioRos(readAddressFile(cfg.mock.addresses_file));
  await ros.start();
  const mission = new MissionService({ ros });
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
