'use strict';

const fs = require('node:fs');
const http = require('node:http');
const { pipeline } = require('node:stream');
const { MissionError } = require('../mission/missionService');
const { waypointList, floorList } = require('../mission/addresses');

const MAX_BODY_BYTES = 4096;
const API_PREFIX = '/api/v1';
const HEARTBEAT_MS = 10000;
const FILE_ROUTE = /^\/media\/files\/([0-9a-f]{64})$/;

/**
 * Istek govdesini okuyup JSON'a cevirir.
 * @param {http.IncomingMessage} req HTTP istegi.
 * @returns {Promise<object>} Cozulmus govde; govde yoksa bos nesne.
 * @throws {MissionError} Cok buyuk ya da gecersiz JSON ise.
 */
function readJson(req) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let size = 0;
    req.on('data', (chunk) => {
      size += chunk.length;
      if (size > MAX_BODY_BYTES) reject(new MissionError(413, 'body_too_large', 'govde cok buyuk'));
      else chunks.push(chunk);
    });
    req.on('end', () => {
      if (size === 0) return resolve({});
      try {
        return resolve(JSON.parse(Buffer.concat(chunks).toString('utf8')));
      } catch (err) {
        return reject(new MissionError(400, 'bad_json', 'gecersiz JSON'));
      }
    });
    req.on('error', reject);
  });
}

/**
 * JSON cevap yazar.
 * @param {http.ServerResponse} res Cevap.
 * @param {number} status HTTP durum kodu.
 * @param {object} body Govde.
 * @returns {void}
 */
function sendJson(res, status, body) {
  const text = JSON.stringify(body);
  res.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8' });
  res.end(text);
}

/**
 * Tek aralikli "Range" basligini cozer (MediaPlayer akisla oynatirken kullanir).
 * @param {string|undefined} header Baslik.
 * @param {number} size Dosya boyutu.
 * @returns {{start:number,end:number}|null|false} Aralik; baslik yok/anlasilmaz ise null,
 *   karsilanamazsa false.
 */
function parseRange(header, size) {
  const match = /^bytes=(\d*)-(\d*)$/.exec(header || '');
  if (!match || (match[1] === '' && match[2] === '')) return null;
  if (match[1] === '') {
    const tail = Math.min(Number(match[2]), size);
    return tail > 0 ? { start: size - tail, end: size - 1 } : false;
  }
  const start = Number(match[1]);
  const end = match[2] === '' ? size - 1 : Math.min(Number(match[2]), size - 1);
  return start <= end ? { start, end } : false;
}

/**
 * Katalogdaki bir medya dosyasini akitir.
 * @param {object} media MediaService.
 * @param {string} sha256 Dosya ozeti.
 * @param {http.IncomingMessage} req Istek.
 * @param {http.ServerResponse} res Cevap.
 * @returns {void}
 * @throws {MissionError} Dosya yoksa ya da medya kapaliysa.
 */
function sendFile(media, sha256, req, res) {
  const file = media.file(sha256);
  const stat = file && fs.statSync(file.path, { throwIfNoEntry: false });
  // Boyut tutmuyorsa dosya degismistir; katalog yenilenince yeni ozetle sunulur.
  if (!stat || stat.size !== file.size) throw new MissionError(404, 'not_found', 'dosya yok');
  const headers = {
    'Content-Type': file.mime, 'Accept-Ranges': 'bytes', ETag: `"${sha256}"`,
    'Cache-Control': 'public, max-age=31536000, immutable',
  };
  if (req.headers['if-none-match'] === headers.ETag) {
    res.writeHead(304, headers);
    res.end();
    return;
  }
  const range = parseRange(req.headers.range, file.size);
  if (range === false) {
    res.writeHead(416, { 'Content-Range': `bytes */${file.size}` });
    res.end();
    return;
  }
  const { start, end } = range || { start: 0, end: file.size - 1 };
  if (range) headers['Content-Range'] = `bytes ${start}-${end}/${file.size}`;
  res.writeHead(range ? 206 : 200, { ...headers, 'Content-Length': end - start + 1 });
  // Istemci yarida keserse pipeline akisi kapatir; yapilacak baska is yok.
  pipeline(fs.createReadStream(file.path, { start, end }), res, () => undefined);
}

/**
 * /media/* JSON uclarini isler.
 * @param {object} media MediaService.
 * @param {string} method HTTP yontemi.
 * @param {string} route API_PREFIX sonrasi yol.
 * @param {object} body JSON govde.
 * @returns {{status:number,body:object}|null} Cevap; yol medyaya ait degilse null.
 * @throws {MissionError} Govde hataliysa.
 */
function dispatchMedia(media, method, route, body) {
  if (method === 'GET' && route === '/media/config') return { status: 200, body: media.config() };
  if (method === 'POST' && route === '/media/enabled') {
    if (typeof body.enabled !== 'boolean') {
      throw new MissionError(400, 'bad_request', 'enabled (true/false) gerekli');
    }
    return { status: 200, body: media.setEnabled(body.enabled, { purge: body.purge_cache === true }) };
  }
  if (method === 'POST' && route === '/media/preview') {
    if (typeof body.rule_id !== 'string') {
      throw new MissionError(400, 'bad_request', 'rule_id gerekli');
    }
    return { status: 200, body: media.preview(body.rule_id, body.waypoint_id, body.floor_key) };
  }
  return null;
}

/**
 * Baslat isteginin hedef listesini okur: waypoint_ids (liste) ya da eski tek waypoint_id.
 * @param {object} body JSON govde.
 * @returns {string[]} Adres kimlikleri.
 * @throws {MissionError} Hedef yoksa ya da metin degilse.
 */
function startTargets(body) {
  const list = Array.isArray(body.waypoint_ids) ? body.waypoint_ids : [body.waypoint_id];
  if (list.length === 0 || !list.every((item) => typeof item === 'string' && item !== '')) {
    throw new MissionError(400, 'bad_request', 'waypoint_ids (metin listesi) gerekli');
  }
  return list;
}

/**
 * Yol ve yonteme gore istegi isler; hata firlatirsa cagiran yakalar.
 * @param {object} ctx {mission, ros, media?}.
 * @param {string} method HTTP yontemi.
 * @param {string} route API_PREFIX sonrasi yol.
 * @param {object} body JSON govde.
 * @returns {Promise<{status:number,body:object}>} Cevap.
 */
async function dispatch(ctx, method, route, body) {
  const { mission, ros } = ctx;
  if (method === 'GET' && route === '/health') {
    return { status: 200, body: { ok: true, ros_connected: ros.isConnected() } };
  }
  if (method === 'GET' && route === '/status') return { status: 200, body: mission.snapshot() };
  if (method === 'GET' && route === '/ui/texts') {
    return { status: 200, body: { texts: ctx.ui?.texts ?? {} } };
  }
  if (method === 'GET' && route === '/maps') {
    const { map } = waypointList(ros.lastAddresses);
    const floors = floorList(ros.lastAddresses);
    return { status: 200, body: { active: map, maps: floors.map((f) => f.map_id), floors } };
  }
  if (method === 'GET' && route === '/waypoints') {
    return { status: 200, body: waypointList(ros.lastAddresses) };
  }
  if (method === 'POST' && route === '/mission/start') {
    return { status: 202, body: await mission.start(startTargets(body)) };
  }
  if (method === 'POST' && route === '/mission/stop') return { status: 200, body: await mission.stop() };
  if (method === 'POST' && route === '/mission/pickup') {
    return { status: 200, body: await mission.confirmPickup() };
  }
  if (method === 'POST' && route === '/mission/elevator_retry') {
    return { status: 200, body: await mission.retryElevator() };
  }
  if (method === 'POST' && route === '/mission/elevator_unavailable') {
    return { status: 200, body: await mission.elevatorUnavailable() };
  }
  if (method === 'POST' && route === '/mission/acknowledge') {
    return { status: 200, body: await mission.acknowledge() };
  }
  if (method === 'POST' && route === '/mission/elevator_confirm') {
    return { status: 200, body: await mission.confirmElevator(body.waiting_for) };
  }
  const media = ctx.media && dispatchMedia(ctx.media, method, route, body);
  if (media) return media;
  throw new MissionError(404, 'not_found', 'yol yok');
}

/**
 * HTTP istek isleyicisini uretir: kimlik denetimi, yonlendirme, hata cevirimi.
 * @param {object} ctx {mission, ros, media?}.
 * @returns {function(http.IncomingMessage, http.ServerResponse): Promise<void>} Isleyici.
 */
function createHandler(ctx) {
  return async (req, res) => {
    try {
      const pathname = new URL(req.url, 'http://x').pathname;
      if (!pathname.startsWith(API_PREFIX)) throw new MissionError(404, 'not_found', 'yol yok');
      if (req.method === 'GET' && pathname === `${API_PREFIX}/events`) return ctx.events(req, res);
      const route = pathname.slice(API_PREFIX.length);
      const file = ctx.media && req.method === 'GET' && FILE_ROUTE.exec(route);
      if (file) return sendFile(ctx.media, file[1], req, res);
      const body = req.method === 'POST' ? await readJson(req) : {};
      const result = await dispatch(ctx, req.method, route, body);
      sendJson(res, result.status, result.body);
    } catch (err) {
      const known = err instanceof MissionError;
      if (!known) console.error('istek hatasi:', err);
      sendJson(res, known ? err.status : 500, {
        error: { code: known ? err.code : 'internal', message: known ? err.message : 'sunucu hatasi' },
      });
    }
  };
}

/**
 * Server-Sent Events yayinini kurar; ROS olaylarini baglanan tum istemcilere iletir.
 * @param {object} ctx {mission, ros, pushHz, media?}.
 * @returns {function(http.IncomingMessage, http.ServerResponse): void} /events isleyicisi.
 */
function createEventStream(ctx) {
  const clients = new Set();
  const write = (res, event, data) => res.write(`event: ${event}\ndata: ${JSON.stringify(data)}\n\n`);
  const broadcast = (event, data) => clients.forEach((res) => write(res, event, data));
  attachRosEvents(ctx, broadcast);
  if (ctx.media) ctx.media.on('event', broadcast);
  ctx.mission.on('pickup', (data) => broadcast('pickup', data));
  ctx.mission.on('mission', (data) => broadcast('mission', data));
  // Wi-Fi kopmasinda istemci kopmayi fark edebilsin diye periyodik yorum satiri yollanir.
  setInterval(() => clients.forEach((res) => res.write(': ping\n\n')), HEARTBEAT_MS).unref();
  return (req, res) => {
    res.writeHead(200, {
      'Content-Type': 'text/event-stream', 'Cache-Control': 'no-cache', Connection: 'keep-alive',
    });
    write(res, 'snapshot', ctx.mission.snapshot());
    if (ctx.media) ctx.media.initialEvents().forEach(([event, data]) => write(res, event, data));
    clients.add(res);
    req.on('close', () => clients.delete(res));
  };
}

/**
 * ROS olaylarini olay yayinina baglar; poz ve bataryayi seyreltir.
 * @param {object} ctx {mission, ros, pushHz}.
 * @param {function(string, object): void} broadcast Yayin fonksiyonu.
 * @returns {void}
 */
function attachRosEvents(ctx, broadcast) {
  const minGapMs = 1000 / ctx.pushHz;
  const throttled = (event) => {
    let last = 0;
    ctx.ros.on(event, (data) => {
      const now = Date.now();
      if (now - last >= minGapMs) {
        last = now;
        broadcast(event, data);
      }
    });
  };
  ctx.ros.on('state', (data) => broadcast('state', data));
  ctx.ros.on('addresses', (table) => broadcast('waypoints', waypointList(table)));
  ctx.mission.on('result', (data) => broadcast('mission_result', data));
  ctx.ros.on('goal_feedback', (data) => broadcast('mission_feedback', data));
  throttled('pose');
  throttled('battery');
}

/**
 * HTTP sunucusunu olusturur (dinlemeye baslatmaz); canli durum GET /api/v1/events ile akar.
 * @param {object} ctx {mission, ros, pushHz, media?}.
 * @returns {http.Server} Sunucu.
 */
function createServer(ctx) {
  const events = createEventStream({ pushHz: 2, ...ctx });
  return http.createServer(createHandler({ ...ctx, events }));
}

module.exports = { createServer, createHandler, parseRange, API_PREFIX };
