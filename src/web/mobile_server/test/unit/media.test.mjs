import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { parseRules } = require('../../src/media/rules');
const { RuleEngine } = require('../../src/media/ruleEngine');
const { MediaCatalog, floorFileKey } = require('../../src/media/catalog');
const { MediaService } = require('../../src/media/mediaService');
const { mp4Info } = require('../../src/media/probe');
const { loadConfig, DEFAULTS } = require('../../src/config');
const { MockRos, readAddressFile } = require('../../src/ros/mockRos');
const { MissionService } = require('../../src/mission/missionService');
const { createServer, parseRange } = require('../../src/api/server');

const here = path.dirname(fileURLToPath(import.meta.url));
const rooms = path.join(here, '..', 'fixtures', 'addresses.yaml');
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const quiet = () => {
  const lines = [];
  return { lines, warn: (m) => lines.push(m) };
};

const RULES = `
rules:
  - { id: cikis, when: { mode: NAVIGATING }, sound: bip }
  - { id: engel, kind: scene, when: { task_state: BLOCKED }, visual: resim }
  - { id: vardi, when: { result: SUCCEEDED }, speech: ["varis/{waypoint_id}", varis/genel] }
  - { id: yardim, when: { mode: HELP }, speech: yardim }
  - { id: ariza, when: { mode: FAULT }, speech: ariza }
local:
  disconnected: { sound: koptu }
`;

/** Gecici bir media klasoru kurar; dosya icerikleri adlarindan turer (ozetler farkli olsun). */
function makeDir(files = {}, rules = RULES) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'media-'));
  const all = {
    'bip.wav': 100, 'resim.png': 200, 'varis/oda_205.ogg': 300, 'varis/genel.ogg': 310,
    'yardim.ogg': 320, 'ariza.ogg': 330, 'koptu.wav': 110, ...files,
  };
  for (const [rel, size] of Object.entries(all)) {
    const target = path.join(dir, 'files', rel);
    fs.mkdirSync(path.dirname(target), { recursive: true });
    fs.writeFileSync(target, Buffer.alloc(size, rel));
  }
  fs.writeFileSync(path.join(dir, 'rules.yaml'), rules);
  return dir;
}

const mediaCfg = (dir, over = {}) => ({ ...DEFAULTS.media, dir, ...over });

/** Mock ROS + gorev + medya servisi kurar; yayilan olaylari toplar. */
async function setup(over = {}, { rules } = {}) {
  const ros = new MockRos({ travelMs: 30, table: readAddressFile(rooms) });
  await ros.start();
  const mission = new MissionService({ ros });
  const media = new MediaService({ cfg: mediaCfg(makeDir({}, rules), over), ros, mission, log: quiet() });
  const events = [];
  media.on('event', (name, data) => events.push({ name, data }));
  media.start();
  const stop = async () => {
    media.stop();
    await ros.stop();
  };
  return { ros, mission, media, events, stop };
}

test('kurallar varsayilanlarla okunur, hatali kural digerlerini bozmaz', () => {
  const warnings = [];
  const parsed = parseRules({ rules: [
    { id: 'iyi', when: { mode: 'IDLE' }, visual: 'x' },
    { id: 'yanlis', when: { mode: 'UCUYOR' } },
    { id: 'bos', when: {} },
    { id: 'karisik', when: { result: 'SUCCEEDED', mode: 'IDLE' } },
    { id: 'iyi', when: { mode: 'HELP' } },
    { id: 'tuhaf', when: { mode: 'HELP' }, visual: 'x', display: { layout: 'hologram' } },
  ] }, (m) => warnings.push(m));
  assert.deepEqual(parsed.rules.map((r) => r.id), ['iyi', 'tuhaf']);
  assert.equal(parsed.rules[0].kind, 'cue');
  assert.equal(parsed.rules[0].display.layout, 'corner');
  assert.equal(parsed.rules[0].max_late_ms, 2000);
  assert.equal(warnings.length, 5);
});

test('cue yalniz gecişte calar ve bekleme suresine uyar', () => {
  let clock = 0;
  const engine = new RuleEngine({ now: () => clock });
  const fired = [];
  engine.on('cue', (rule) => fired.push(rule.id));
  engine.setRules(parseRules({ rules: [
    { id: 'git', when: { mode: 'NAVIGATING' }, cooldown_s: 10, sound: 'x' },
  ] }, assert.fail).rules);
  engine.update({ mode: 'NAVIGATING' });
  engine.update({ mode: 'NAVIGATING' });
  assert.equal(fired.length, 1);
  engine.update({ mode: 'IDLE' });
  clock = 5000;
  engine.update({ mode: 'NAVIGATING' });
  assert.equal(fired.length, 1);
  engine.update({ mode: 'IDLE' });
  clock = 11000;
  engine.update({ mode: 'NAVIGATING' });
  assert.equal(fired.length, 2);
});

test('for_s dolmadan kosul biterse calmaz, dolarsa calar; sahne onceligi ve temizlenmesi', async () => {
  const engine = new RuleEngine();
  const fired = [];
  const scenes = [];
  engine.on('cue', (rule) => fired.push(rule.id));
  engine.on('scene', (rule) => scenes.push(rule && rule.id));
  engine.setRules(parseRules({ rules: [
    { id: 'uzun', when: { task_state: 'BLOCKED', for_s: 0.03 }, sound: 'x' },
    { id: 'yolda', kind: 'scene', when: { mode: 'NAVIGATING' }, visual: 'x' },
    { id: 'engel', kind: 'scene', priority: 5, when: { task_state: 'BLOCKED' }, visual: 'x' },
  ] }, assert.fail).rules);
  engine.update({ mode: 'NAVIGATING', task_state: 'BLOCKED' });
  engine.update({ task_state: 'FOLLOW' });
  await sleep(60);
  assert.deepEqual(fired, []);
  engine.update({ task_state: 'BLOCKED' });
  await sleep(60);
  assert.deepEqual(fired, ['uzun']);
  engine.update({ mode: 'IDLE', task_state: 'NONE' });
  assert.deepEqual(scenes, [null, 'engel', 'yolda', 'engel', null]);
});

test('mesafe ve batarya esikleri; kurallar yeniden yuklenince cue tekrarlanmaz', () => {
  const engine = new RuleEngine();
  const fired = [];
  engine.on('cue', (rule) => fired.push(rule.id));
  const { rules } = parseRules({ rules: [
    { id: 'yakin', when: { distance_below: 2 }, sound: 'x' },
    { id: 'pil', when: { battery_below: 20 }, sound: 'x' },
  ] }, assert.fail);
  engine.setRules(rules);
  engine.update({ mode: 'NAVIGATING', distance: 0 });
  assert.deepEqual(fired, []);
  engine.update({ distance: 1.5, battery: 15 });
  assert.deepEqual(fired.sort(), ['pil', 'yakin']);
  engine.setRules(rules);
  assert.equal(fired.length, 2);
});

test('katalog: kimlik, akis secimi, degisiklik, bozuk YAML, pinned uyarisi', () => {
  const dir = makeDir({ 'video/uzun.mp4': 5000, 'video/kisa.mp4': 500, 'not.txt': 5 });
  const log = quiet();
  const catalog = new MediaCatalog(
    mediaCfg(dir, { stream_over_mb: 0.002, pinned_limit_kb: 0.05 }), log);
  assert.equal(catalog.refresh(), true);
  assert.equal(catalog.assets.get('video/uzun').delivery, 'stream');
  assert.equal(catalog.assets.get('video/kisa').delivery, 'cache');
  assert.equal(catalog.assets.has('not'), false);
  assert.equal(catalog.pinned[0].role, 'sound');
  assert.ok(log.lines.some((m) => m.includes('pinned')));
  assert.equal(catalog.refresh(), false);
  const before = catalog.version;
  fs.writeFileSync(path.join(dir, 'files', 'bip.wav'), Buffer.alloc(150, 'yeni'));
  assert.equal(catalog.refresh(), true);
  assert.notEqual(catalog.version, before);
  fs.writeFileSync(path.join(dir, 'rules.yaml'), 'rules: [ bozuk');
  assert.equal(catalog.refresh(), true);
  assert.equal(catalog.parsed.rules.length, 5);
});

test('prefetch simdiki ve komsu durumlari, hedefe ozel konusmayi icerir', async () => {
  const { mission, media, events, stop } = await setup();
  const idle = media.prefetchList();
  assert.deepEqual(idle.map((i) => [i.id, i.priority]), [['bip', 1]]);
  await mission.start(['oda_205']);
  const last = events.filter((e) => e.name === 'prefetch').at(-1).data.items;
  const ids = Object.fromEntries(last.map((i) => [i.id, i.priority]));
  assert.deepEqual(ids, { bip: 0, resim: 1, 'varis/oda_205': 1, yardim: 1 });
  await stop();
});

test('prefetch onbellek butcesini asmaz', async () => {
  const { media, mission, stop } = await setup({ cache_limit_mb: 550 / (1024 * 1024) });
  await mission.start(['oda_205']);
  const used = [...media.catalog.pinned, ...media.prefetchList()].reduce((s, a) => s + a.size, 0);
  assert.ok(used <= 550);
  assert.ok(media.prefetchList().some((i) => i.id === 'bip'));
  await stop();
});

test('gorev akisinda cue sirasi; varis konusmasi hedefe ozel', async () => {
  const { mission, events, stop } = await setup();
  await mission.start(['oda_205']);
  await sleep(80);
  const cues = events.filter((e) => e.name === 'cue').map((e) => e.data);
  assert.deepEqual(cues.map((c) => c.id), ['cikis', 'vardi']);
  assert.equal(cues[1].speech.id, 'varis/oda_205');
  assert.ok(events.findIndex((e) => e.name === 'prefetch') <
    events.findIndex((e) => e.name === 'cue' && e.data.id === 'vardi'));
  await stop();
});

test('iptal edilen hedef sonraki durum konusmalarinda kullanilmaz', async () => {
  const { mission, stop } = await setup();
  await mission.start(['oda_205']);
  assert.equal(mission.targetId(), 'oda_205');
  await mission.stop();
  assert.equal(mission.targetId(), null);
  assert.equal(mission.targetId({ includeFinished: true }), 'oda_205');
  await stop();
});

test('teslim onaylanmadan bos durum icerigi calmaz ve yeni gorev kabul edilmez', async () => {
  const rules = `
rules:
  - { id: selam, when: { mode: IDLE, for_s: 0.03 }, sound: bip }
  - { id: hatirlat, when: { mode: PICKUP, for_s: 0.03 }, speech: ["varis/{waypoint_id}"] }
  - { id: vardi, when: { result: SUCCEEDED }, speech: varis/genel }
`;
  const { ros, mission, events, media, stop } = await setup({}, { rules });
  const server = createServer({ ros, mission, media });
  await new Promise((r) => server.listen(0, '127.0.0.1', r));
  const base = `http://127.0.0.1:${server.address().port}/api/v1`;
  const post = (route, body) => fetch(base + route, { method: 'POST', body: JSON.stringify(body) });
  const cues = () => events.filter((e) => e.name === 'cue').map((e) => e.data);

  await mission.start(['oda_205']);
  await sleep(150);
  assert.deepEqual(cues().map((c) => c.id), ['vardi', 'hatirlat']);
  assert.equal(cues()[1].speech.id, 'varis/oda_205');
  assert.equal(mission.snapshot().pickup.pending, true);
  assert.equal(mission.snapshot().pickup.name, 'Oda 205');
  const blocked = await post('/mission/start', { waypoint_ids: ['oda_101'] });
  assert.equal(blocked.status, 409);
  assert.equal((await blocked.json()).error.code, 'mission_active');

  assert.deepEqual(await (await post('/mission/pickup')).json(), { pending: false });
  // Son onaydan sonra robot terminale doner; IDLE icerigi varista calar.
  await sleep(200);
  assert.equal(cues().at(-1).id, 'selam');
  assert.equal((await post('/mission/start', { waypoint_ids: ['oda_101'] })).status, 202);
  server.closeAllConnections();
  server.close();
  await stop();
});

test('iptalde teslim onayi istenmez, durdurma bekleyen onayi kaldirir', async () => {
  const { mission, stop } = await setup();
  await mission.start(['oda_205']);
  await mission.stop();
  assert.equal(mission.pickupState().pending, false);
  await mission.start(['oda_205']);
  await sleep(60);
  assert.equal(mission.pickupState().pending, true);
  await mission.stop();
  assert.equal(mission.pickupState().pending, false);
  await stop();
});

test('medya kapaliyken icerik yollanmaz, acilip kapatilabilir', async () => {
  const { mission, media, events, stop } = await setup({ enabled: false });
  assert.deepEqual(media.initialEvents(), [['media_config', { enabled: false, purge_cache: false }]]);
  await mission.start(['oda_205']);
  await sleep(60);
  assert.deepEqual(events, []);
  media.setEnabled(true);
  assert.deepEqual(events.map((e) => e.name), ['media_config', 'prefetch', 'scene']);
  media.setEnabled(false, { purge: true });
  assert.deepEqual(events.at(-1).data, { enabled: false, purge_cache: true });
  await stop();
});

test('medya isleyicisindeki hata gorevi bozmaz', async () => {
  const { mission, media, stop } = await setup();
  media.prefetchList = () => {
    throw new Error('kasitli');
  };
  assert.equal((await mission.start(['oda_205'])).accepted, true);
  assert.deepEqual(media.initialEvents().map(([name]) => name), ['media_config']);
  media.onCue = () => {
    throw new Error('kasitli');
  };
  media.engine.emit('cue', {}, 1);
  await stop();
});

test('MOBILE_SERVER_MEDIA ayar dosyasini ezer, bossa dosya gecerli', () => {
  const file = path.join(makeDir(), 'cfg.yaml');
  fs.writeFileSync(file, 'media:\n  enabled: false\n  auto_suspend: { command_ms: 900 }\n');
  assert.equal(loadConfig(file, {}).media.enabled, false);
  assert.equal(loadConfig(file, { MOBILE_SERVER_MEDIA: '' }).media.enabled, false);
  assert.equal(loadConfig(file, { MOBILE_SERVER_MEDIA: 'true' }).media.enabled, true);
  assert.equal(loadConfig(file, {}).media.auto_suspend.command_ms, 900);
  assert.equal(loadConfig(file, {}).media.auto_suspend.suspend_s, 120);
  assert.throws(() => loadConfig(file, { MOBILE_SERVER_MEDIA: 'belki' }), /true\/false/);
});

test('Range basligi', () => {
  assert.equal(parseRange(undefined, 10), null);
  assert.deepEqual(parseRange('bytes=2-', 10), { start: 2, end: 9 });
  assert.deepEqual(parseRange('bytes=2-100', 10), { start: 2, end: 9 });
  assert.deepEqual(parseRange('bytes=-3', 10), { start: 7, end: 9 });
  assert.equal(parseRange('bytes=10-', 10), false);
});

test('MP4 faststart ve boyut okunur', () => {
  const box = (type, body) => {
    const head = Buffer.alloc(8);
    head.writeUInt32BE(8 + body.length, 0);
    head.write(type, 4);
    return Buffer.concat([head, body]);
  };
  const tkhd = Buffer.alloc(84);
  tkhd.writeUInt32BE(1280 * 65536, 76);
  tkhd.writeUInt32BE(720 * 65536, 80);
  const moov = box('moov', box('trak', box('tkhd', tkhd)));
  const mdat = box('mdat', Buffer.alloc(16));
  assert.deepEqual(mp4Info(Buffer.concat([moov, mdat])), { width: 1280, height: 720, faststart: true });
  assert.equal(mp4Info(Buffer.concat([mdat, moov])).faststart, false);
  assert.equal(mp4Info(Buffer.from('bozuk dosya')), null);
});

test('HTTP: ayar, dosya, aralik, kapatma, onizleme ve SSE', async () => {
  const { ros, mission, media, stop } = await setup();
  const server = createServer({ ros, mission, media });
  await new Promise((r) => server.listen(0, '127.0.0.1', r));
  const base = `http://127.0.0.1:${server.address().port}/api/v1`;
  const post = (route, body) => fetch(base + route, { method: 'POST', body: JSON.stringify(body) });

  const config = await (await fetch(`${base}/media/config`)).json();
  assert.equal(config.enabled, true);
  const asset = config.pinned[0];
  const full = await fetch(base + asset.url);
  assert.equal(full.status, 200);
  assert.equal((await full.arrayBuffer()).byteLength, asset.size);
  const part = await fetch(base + asset.url, { headers: { Range: 'bytes=0-9' } });
  assert.equal(part.status, 206);
  assert.equal((await part.arrayBuffer()).byteLength, 10);
  const cached = await fetch(base + asset.url, { headers: { 'If-None-Match': `"${asset.sha256}"` } });
  assert.equal(cached.status, 304);
  assert.equal((await fetch(`${base}/media/files/${'0'.repeat(64)}`)).status, 404);
  assert.equal((await fetch(`${base}/media/files/..%2F..%2Frules.yaml`)).status, 404);

  const abort = new AbortController();
  const stream = await fetch(`${base}/events`, { signal: abort.signal });
  const reader = stream.body.getReader();
  let text = '';
  const until = async (needle) => {
    while (!text.includes(needle)) text += new TextDecoder().decode((await reader.read()).value);
  };
  await until('event: scene');
  assert.ok(text.indexOf('event: snapshot') < text.indexOf('event: media_config'));
  assert.equal((await post('/media/preview', { rule_id: 'vardi', waypoint_id: 'oda_205' })).status, 200);
  await until('event: cue');
  assert.equal((await post('/media/preview', { rule_id: 'yok' })).status, 404);

  assert.equal((await post('/media/enabled', { enabled: 'no' })).status, 400);
  assert.equal((await post('/media/enabled', { enabled: false })).status, 200);
  await until('{"enabled":false');
  assert.equal((await fetch(base + asset.url)).status, 404);
  assert.equal((await post('/media/preview', { rule_id: 'vardi' })).status, 409);
  assert.equal((await post('/mission/start', { waypoint_ids: ['oda_205'] })).status, 202);

  abort.abort();
  server.closeAllConnections();
  server.close();
  await stop();
});

test('secili ses {voice} yerine konur, sabit dosyalara da uygulanir', () => {
  const dir = makeDir({ 'ses/erkek/selam.ogg': 400, 'ses/kadin/selam.ogg': 410 },
    'local:\n  disconnected: { speech: "ses/{voice}/selam" }\n');
  for (const voice of ['erkek', 'kadin']) {
    const catalog = new MediaCatalog(mediaCfg(dir, { voice }), quiet());
    catalog.refresh();
    assert.equal(catalog.resolve(['ses/{voice}/selam'], 'speech', null).id, `ses/${voice}/selam`);
    assert.deepEqual(catalog.pinned.map((p) => p.id), [`ses/${voice}/selam`]);
  }
  const log = quiet();
  new MediaCatalog(mediaCfg(dir, { voice: 'robot' }), log).refresh();
  assert.ok(log.lines.some((m) => m.includes('secili ses')));
  assert.equal(DEFAULTS.media.voice, 'kadin');
});

test('muzik yalniz sahnede calar, onceden indirilir; onizleme sonunda gercek sahne doner', async () => {
  const rules = `
rules:
  - { id: yolda, kind: scene, when: { mode: NAVIGATING }, music: bip, music_volume: 3 }
  - { id: yanlis, when: { mode: HELP }, music: bip, speech: yardim }
local:
  disconnected: { sound: koptu, music: bip }
`;
  const warnings = [];
  const parsed = parseRules(require('yaml').parse(rules), (m) => warnings.push(m));
  assert.equal(parsed.rules[1].music, null);
  assert.equal(parsed.local.disconnected.music, null);
  assert.equal(warnings.length, 2);

  const { mission, media, events, stop } = await setup({}, { rules });
  assert.deepEqual(media.prefetchList().map((i) => [i.id, i.role]), [['bip', 'music']]);
  media.preview('yolda');
  const preview = events.at(-1);
  assert.equal(preview.name, 'scene');
  assert.equal(preview.data.music.id, 'bip');
  assert.equal(preview.data.music_volume, 1);
  media.preview('yolda');
  media.previewTimer.ref();
  await new Promise((r) => setTimeout(r, preview.data.display.duration_s * 1000 + 100));
  assert.deepEqual(events.at(-1), { name: 'scene', data: { key: null } });

  await mission.start(['oda_205']);
  const scene = events.filter((e) => e.name === 'scene').at(-1).data;
  assert.equal(scene.id, 'yolda');
  assert.equal(scene.music.id, 'bip');
  await sleep(60);
  assert.equal(events.filter((e) => e.name === 'scene').at(-1).data.key, null);
  await stop();
});

test('ornek icerik uyarisiz yuklenir', () => {
  const log = quiet();
  const catalog = new MediaCatalog(
    mediaCfg(path.join(here, '..', '..', 'media')), log);
  catalog.refresh();
  assert.deepEqual(log.lines, []);
  assert.equal(catalog.parsed.rules.length, 13);
});

/** Asansor kurallarini ve motoru kurar; yayilan cue kimliklerini toplar. */
function elevatorEngine(rules) {
  const engine = new RuleEngine();
  const fired = [];
  engine.on('cue', (rule) => fired.push(rule.id));
  engine.setRules(parseRules({ rules }, assert.fail).rules);
  return { engine, fired };
}

test('asansor kosullari: bekleme adi ve asama ayri kurallari secer', () => {
  const { engine, fired } = elevatorEngine([
    { id: 'cagir', when: { mode: 'ELEVATOR', elevator_waiting: 'door_open' }, speech: 'a' },
    { id: 'biniyor', when: { mode: 'ELEVATOR', elevator_stage: 'ENTER_CABIN', elevator_waiting: 'none' }, speech: 'b' },
    { id: 'kapali', when: { mode: 'ELEVATOR', elevator_waiting: 'resume', elevator_stage: 'ENTER_CABIN' }, speech: 'c' },
  ]);
  engine.update({ mode: 'ELEVATOR', elevator_waiting: 'door_open' });
  engine.update({ elevator_waiting: 'none', elevator_stage: 'ENTER_CABIN' });
  engine.update({ elevator_waiting: 'resume' });
  engine.update({ elevator_waiting: 'floor_ready', elevator_stage: 'NONE' });
  assert.deepEqual(fired, ['cagir', 'biniyor', 'kapali']);
  assert.equal(parseRules({ rules: [{ id: 'x', when: { elevator_waiting: 'bilinmeyen' } }] },
    () => undefined).rules.length, 0);
});

test('hatirlatma kosul surerken tekrarlar, en cok repeat_max kez, onayda hemen susar', async () => {
  const { engine, fired } = elevatorEngine([
    { id: 'kapi', when: { mode: 'ELEVATOR', elevator_waiting: 'door_open' }, speech: 'a',
      repeat_s: 0.02, repeat_max: 2, repeat_speech: 'b' },
  ]);
  engine.update({ mode: 'ELEVATOR', elevator_waiting: 'door_open' });
  await sleep(90);
  assert.deepEqual(fired, ['kapi', 'kapi_hatirlat', 'kapi_hatirlat']);
  fired.length = 0;
  engine.update({ elevator_waiting: 'none' });
  engine.update({ elevator_waiting: 'door_open' });
  engine.update({ elevator_waiting: 'floor_ready' });
  await sleep(60);
  assert.deepEqual(fired, ['kapi']);
  engine.clearTimers();
});

test('kat dosya anahtari ve {floor} sablonu; dosya yoksa genel cumleye duser', () => {
  assert.deepEqual(['-1', '0', '3', '101', '', null, 'B 2'].map(floorFileKey),
    ['m1', '0', '3', '101', null, null, null]);
  const dir = makeDir({ 'ses/kadin/kata/3.ogg': 400, 'ses/kadin/kata_genel.ogg': 410 });
  const catalog = new MediaCatalog(mediaCfg(dir), quiet());
  catalog.refresh();
  const refs = ['ses/{voice}/kata/{floor}', 'ses/{voice}/kata_genel'];
  assert.equal(catalog.resolve(refs, 'speech', null, '3').id, 'ses/kadin/kata/3');
  assert.equal(catalog.resolve(refs, 'speech', null, '4').id, 'ses/kadin/kata_genel');
  assert.equal(catalog.resolve(refs, 'speech', null, null).id, 'ses/kadin/kata_genel');
});

test('ManagerState asansor alanlari motor durumuna donusur', async () => {
  const { media, stop } = await setup();
  const base = { mode: 'ELEVATOR', task_state: 'ELEVATOR_WAIT' };
  const ctx = (extra) => media.stateContext({ ...base, ...extra });
  assert.deepEqual([ctx({ elevator_waiting_for: 'door_open' }).elevator_waiting,
    ctx({ elevator_waiting_for: 'yeni_adim' }).elevator_waiting, ctx({}).elevator_waiting],
  ['door_open', 'other', 'none']);
  assert.deepEqual([0, 1, 2, 3, 9].map((code) => ctx({ elevator_stage: code }).elevator_stage),
    ['NONE', 'ENTER_CABIN', 'EXIT_CABIN', 'TO_DOOR', 'NONE']);
  await stop();
});
