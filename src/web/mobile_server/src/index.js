'use strict';

const { loadConfig } = require('./config');
const { MissionService } = require('./mission/missionService');
const { createServer } = require('./api/server');
const { MediaService } = require('./media/mediaService');

/**
 * Sahte ROS istemcisini kurar.
 * @param {{addresses_file:string}} cfg mock ayarlari; dosya bossa ornek adresler kullanilir.
 * @returns {object} MockRos.
 */
function createMock(cfg) {
  const { MockRos, readAddressFile } = require('./ros/mockRos');
  return new MockRos(cfg.addresses_file ? { table: readAddressFile(cfg.addresses_file) } : {});
}

/**
 * Sunucuyu kurar ve dinlemeye baslar.
 * @returns {Promise<void>} Dinleme basladiginda cozulur.
 */
async function main() {
  const cfg = loadConfig();
  const useMock = process.env.MOBILE_SERVER_MOCK === '1';
  const ros = useMock ? createMock(cfg.mock) : new (require('./ros/rosClient').RosClient)(cfg.ros);
  await ros.start();
  const mission = new MissionService({ ros, confirmPickup: cfg.mission.confirm_pickup });
  const media = new MediaService({ cfg: cfg.media, ros, mission });
  media.start();
  const server = createServer({
    ros, mission, media, ui: cfg.ui, pushHz: cfg.server.status_push_hz,
  });
  server.listen(cfg.server.port, cfg.server.bind_address, () => {
    console.log(`mobile_server dinliyor: ${cfg.server.bind_address}:${cfg.server.port}` +
      `${useMock ? ' (MOCK)' : ''}`);
    console.log(`medya ${media.enabled ? 'ACIK' : 'KAPALI'}: ${cfg.media.dir}`);
  });
  const shutdown = async () => {
    media.stop();
    server.close();
    await ros.stop();
    process.exit(0);
  };
  process.on('SIGINT', shutdown);
  process.on('SIGTERM', shutdown);
}

main().catch((err) => {
  console.error('baslatilamadi:', err);
  process.exit(1);
});
