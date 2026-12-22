import test from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { MockRos } = require('../../src/ros/mockRos');
const { MissionService } = require('../../src/mission/missionService');
const { createServer } = require('../../src/api/server');

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/** Mock ROS ile sunucuyu bos portta acar ve istek yardimcisi dondurur. */
async function setup({ travelMs = 20, ui, ...rosOpts } = {}) {
  const ros = new MockRos({ travelMs, ...rosOpts });
  await ros.start();
  const mission = new MissionService({ ros });
  const results = [];
  const pickups = [];
  mission.on('result', (r) => results.push(`${r.status}:${r.waypoint_id}`));
  mission.on('pickup', (p) => pickups.push(p.pending));
  const server = createServer({ ros, mission, ui });
  await new Promise((r) => server.listen(0, '127.0.0.1', r));
  const base = `http://127.0.0.1:${server.address().port}/api/v1`;
  const call = async (method, route, body) => {
    const res = await fetch(base + route, {
      method, headers: { 'Content-Type': 'application/json' },
      body: body ? JSON.stringify(body) : undefined,
    });
    return { status: res.status, json: await res.json() };
  };
  const close = async () => {
    server.closeAllConnections();
    server.close();
    await ros.stop();
  };
  return { ros, mission, results, pickups, call, close };
}

test('noktalar butun katlari kat sirasiyla verir; id genel kimliktir', async () => {
  const { call, close } = await setup();
  const res = await call('GET', '/waypoints');
  assert.equal(res.status, 200);
  assert.deepEqual([res.json.map, res.json.floor], ['zemin', '-1']);
  assert.deepEqual(res.json.waypoints.map((w) => [w.id, w.name, w.floor, w.current]), [
    ['zemin/sarj_1', 'Sarj istasyonu', '-1', true], ['zemin/oda_101', 'Oda 101 (101)', '-1', true],
    ['kat2/oda_205', 'Oda 205 (205)', '2', false], ['kat2/oda_206', 'Oda 206 (206)', '2', false]]);
  assert.equal(res.json.waypoints[0].terminal, true);
  const maps = (await call('GET', '/maps')).json;
  assert.deepEqual(maps.maps, ['zemin', 'kat2']);
  assert.deepEqual(maps.floors.map((f) => [f.floor, f.map_id, f.active]),
    [['-1', 'zemin', true], ['2', 'kat2', false]]);
  await close();
});

test('start gecersiz girdiyi reddeder; oda numarasi ve genel kimlik cozulur', async () => {
  const { ros, call, close } = await setup();
  assert.equal((await call('POST', '/mission/start', { waypoint_ids: ['yok'] })).status, 404);
  assert.equal((await call('POST', '/mission/start', {})).status, 400);
  assert.equal((await call('POST', '/mission/start', { waypoint_ids: [] })).status, 400);
  assert.equal((await call('POST', '/mission/start', { waypoint_ids: [3] })).status, 400);
  const ok = await call('POST', '/mission/start', { waypoint_id: '101' });
  assert.equal(ok.status, 202);
  assert.deepEqual(ok.json.waypoint_ids, ['zemin/oda_101']);
  assert.deepEqual(ros.calls, [['mission', 'start', ['zemin/oda_101']]]);
  await close();
});

test('coklu hedef tek gorev olarak gider; tekrar eden durak bir kez gonderilir', async () => {
  const { ros, call, close } = await setup();
  const res = await call('POST', '/mission/start',
    { waypoint_ids: ['kat2/oda_206', 'zemin/oda_101', 'kat2/oda_206'] });
  assert.equal(res.status, 202);
  assert.deepEqual(ros.calls[0], ['mission', 'start', ['kat2/oda_206', 'zemin/oda_101']]);
  // Manager sirayi kata gore degistirir: once bulunulan kat.
  assert.deepEqual(ros.lastState.mission.stops, ['zemin/oda_101', 'kat2/oda_206']);
  await close();
});

test('adres listesi gelmeden start 503 verir', async () => {
  const { ros, call, close } = await setup();
  ros.lastAddresses = null;
  assert.deepEqual((await call('GET', '/waypoints')).json, { map: null, floor: null, waypoints: [] });
  const res = await call('POST', '/mission/start', { waypoint_ids: ['zemin/sarj_1'] });
  assert.equal(res.status, 503);
  assert.equal(res.json.error.code, 'no_addresses');
  await close();
});

test('manager reddederse start 409 ve manager mesaji doner', async () => {
  const { ros, call, close } = await setup();
  ros.missionCommand = async () => ({ accepted: false, message: 'reddedildi: mod HELP' });
  const res = await call('POST', '/mission/start', { waypoint_ids: ['zemin/sarj_1'] });
  assert.equal(res.status, 409);
  assert.deepEqual(res.json.error, { code: 'goal_rejected', message: 'reddedildi: mod HELP' });
  await close();
});

test('gorev sururken ya da harita degisirken ya da robot hazir degilken start 409 verir', async () => {
  const { ros, call, close } = await setup({ travelMs: 5000 });
  assert.equal((await call('POST', '/mission/start', { waypoint_ids: ['zemin/sarj_1'] })).status, 202);
  const busy = await call('POST', '/mission/start', { waypoint_ids: ['zemin/oda_101'] });
  assert.equal(busy.json.error.code, 'mission_active');
  await call('POST', '/mission/stop');
  ros.setState({ ...ros.lastState, message: 'harita degisiyor' });
  assert.equal((await call('POST', '/mission/start', { waypoint_ids: ['zemin/sarj_1'] }))
    .json.error.code, 'map_switching');
  ros.setState({ ...ros.makeState('HELP', 5, 'STUCK', 5, '') });
  assert.equal((await call('POST', '/mission/start', { waypoint_ids: ['zemin/sarj_1'] }))
    .json.error.code, 'not_idle');
  await close();
});

test('durak varisi SUCCEEDED, teslim onayi manager onayidir, son onaydan sonra terminale donulur', async () => {
  const { ros, mission, results, pickups, call, close } = await setup();
  await call('POST', '/mission/start', { waypoint_ids: ['zemin/oda_101'] });
  await sleep(60);
  assert.deepEqual(results, ['SUCCEEDED:zemin/oda_101']);
  assert.equal(mission.pickupState().pending, true);
  assert.equal((await call('GET', '/status')).json.pickup.name, 'Oda 101');
  assert.equal(mission.awaitingPickup(), true);
  const none = await call('POST', '/mission/start', { waypoint_ids: ['zemin/sarj_1'] });
  assert.equal(none.json.error.code, 'mission_active');
  assert.deepEqual((await call('POST', '/mission/pickup')).json, { pending: false });
  assert.deepEqual(ros.calls.at(-1), ['mission', 'confirm', []]);
  assert.equal(ros.lastState.mission.phase, 'returning');
  await sleep(60);
  assert.equal(ros.lastState.mission.phase, 'idle');
  assert.deepEqual(pickups, [true, false]);
  assert.equal(mission.awaitingPickup(), false);
  await close();
});

test('onay beklenmiyorsa pickup zararsizdir ve manager cagrilmaz', async () => {
  const { ros, call, close } = await setup();
  assert.deepEqual((await call('POST', '/mission/pickup')).json, { pending: false });
  assert.deepEqual(ros.calls, []);
  await close();
});

test('onay cevabi gelince eski (hala onay bekleyen) durum gelse bile onay tekrar istenmez', async () => {
  const { ros, mission, pickups, close } = await setup();
  await mission.start(['zemin/oda_101']);
  await sleep(60);
  const waiting = ros.lastState;
  ros.missionCommand = async () => ({ accepted: true, message: 'teslim onaylandi' });
  await mission.confirmPickup();
  ros.setState(waiting);
  assert.deepEqual(pickups, [true, false]);
  ros.setState({ ...waiting, mission: { ...waiting.mission, phase: 'returning', waiting_confirm: false } });
  assert.deepEqual(pickups, [true, false]);
  await close();
});

test('iki duraklik gorev: ilk onaydan sonra ikinci duraga gider', async () => {
  const { ros, mission, results, call, close } = await setup();
  await call('POST', '/mission/start', { waypoint_ids: ['zemin/oda_101', 'zemin/sarj_1'] });
  await sleep(60);
  await call('POST', '/mission/pickup');
  assert.equal(ros.lastState.mission.index, 1);
  assert.equal(ros.lastState.mission.phase, 'driving');
  await sleep(60);
  assert.deepEqual(results, ['SUCCEEDED:zemin/oda_101', 'SUCCEEDED:zemin/sarj_1']);
  assert.equal(mission.snapshot().mission.total, 2);
  assert.equal(mission.snapshot().mission.stops[1].name, 'Sarj istasyonu');
  await close();
});

test('stop gorevi birakir ve CANCELED bildirir; bekleyen onay da kalkar', async () => {
  const { results, pickups, call, close } = await setup({ travelMs: 5000 });
  await call('POST', '/mission/start', { waypoint_ids: ['zemin/sarj_1'] });
  assert.equal((await call('POST', '/mission/stop')).status, 200);
  assert.equal((await call('GET', '/status')).json.state.mode, 'IDLE');
  assert.deepEqual(results, ['CANCELED:zemin/sarj_1']);
  await close();
  const waiting = await setup();
  await waiting.call('POST', '/mission/start', { waypoint_ids: ['zemin/oda_101'] });
  await sleep(60);
  await waiting.call('POST', '/mission/stop');
  assert.equal(waiting.mission.pickupState().pending, false);
  assert.deepEqual(waiting.pickups, [true, false]);
  await waiting.close();
  assert.deepEqual(pickups, []);
});

test('durak basarisizsa ABORTED bildirilir; manager terminale doner, durak hedefi biter', async () => {
  const { ros, mission, results, call, close } = await setup({ travelMs: 5000 });
  await call('POST', '/mission/start', { waypoint_ids: ['zemin/oda_101'] });
  assert.equal(mission.targetId(), 'oda_101');
  ros.mission = { ...ros.mission, phase: 'returning', message: 'duraga ulasilamadi; terminale donuluyor' };
  ros.setState(ros.makeState('NAVIGATING', 3, 'FOLLOW', 2, ''));
  assert.deepEqual(results, ['ABORTED:zemin/oda_101']);
  assert.equal(mission.targetId(), null);
  assert.equal(mission.snapshot().mission.message, 'duraga ulasilamadi; terminale donuluyor');
  await close();
});

test('konsoldan baslatilan gorev de izlenir (sonuc evre gecisinden gelir)', async () => {
  const { ros, mission, results, close } = await setup({ travelMs: 5000 });
  ros.startMission(['zemin/oda_101']);
  ros.mission = { ...ros.mission, phase: 'returning' };
  ros.setState(ros.makeState('NAVIGATING', 3, 'FOLLOW', 2, ''));
  assert.deepEqual(results, ['ABORTED:zemin/oda_101']);
  await close();
});

test('baska kat durakta asansor: kapi acik ve kata gelindi onaylari, harita degisir', async () => {
  const { ros, call, close } = await setup({ travelMs: 20, rideMs: 20 });
  await call('POST', '/mission/start', { waypoint_ids: ['kat2/oda_205'] });
  assert.equal(ros.lastState.elevator_waiting_for, 'door_open');
  const none = await call('POST', '/mission/elevator_confirm', { waiting_for: 'floor_ready' });
  assert.equal(none.json.error.code, 'elevator_changed');
  assert.equal((await call('POST', '/mission/elevator_confirm', { waiting_for: 'door_open' })).status, 200);
  await sleep(60);
  assert.equal(ros.lastState.elevator_waiting_for, 'floor_ready');
  assert.equal(ros.lastState.elevator_target_floor, '2');
  assert.equal((await call('POST', '/mission/elevator_confirm')).status, 200);
  await sleep(60);
  assert.equal(ros.lastState.mission.phase, 'waiting_confirm');
  assert.deepEqual((await call('GET', '/maps')).json.floors.map((f) => f.active), [false, true]);
  assert.equal((await call('GET', '/waypoints')).json.waypoints.find((w) => w.id === 'kat2/oda_205').current, true);
  await close();
});

test('asansor onayi yalniz manager beklerken kabul edilir', async () => {
  const { ros, call, close } = await setup();
  const none = await call('POST', '/mission/elevator_confirm');
  assert.equal(none.status, 409);
  assert.equal(none.json.error.code, 'elevator_rejected');
  await call('POST', '/mission/start', { waypoint_ids: ['kat2/oda_205'] });
  assert.equal((await call('GET', '/status')).json.state.elevator_waiting_for, 'door_open');
  assert.equal((await call('POST', '/mission/elevator_confirm', { waiting_for: 'door_open' })).status, 200);
  assert.deepEqual(ros.calls.at(-1), ['elevatorConfirm']);
  await close();
});

test('tekrar dene ve kullanilamiyor yalniz kapi onayi beklenirken calisir', async () => {
  const { ros, call, close } = await setup({ alternatives: 1 });
  assert.equal((await call('POST', '/mission/elevator_retry')).json.error.code, 'elevator_changed');
  assert.equal((await call('POST', '/mission/elevator_unavailable')).status, 409);
  await call('POST', '/mission/start', { waypoint_ids: ['kat2/oda_205'] });
  const swapped = await call('POST', '/mission/elevator_unavailable');
  assert.equal(swapped.status, 200);
  assert.equal(ros.lastState.elevator_id, 'asansor2');
  const second = await call('POST', '/mission/elevator_unavailable');
  assert.equal(second.status, 409);
  assert.equal(second.json.error.code, 'elevator_switch_rejected');
  assert.match(second.json.error.message, /asansor yok/);
  assert.equal(ros.lastState.elevator_waiting_for, 'door_open');
  assert.equal((await call('POST', '/mission/elevator_retry')).status, 200);
  assert.ok(ros.calls.some((c) => c[0] === 'elevatorRetry'));
  assert.deepEqual(ros.calls.at(-1), ['elevatorConfirm']);
  await close();
});

test('asansore gidis, kapi kontrolu ve acilmayan kapida yeniden onay', async () => {
  const { ros, call, close } = await setup({
    approachMs: 80, doorCheckMs: 60, badElevators: ['asansor1'], alternatives: 1,
  });
  await call('POST', '/mission/start', { waypoint_ids: ['kat2/oda_205'] });
  assert.equal(ros.lastState.elevator_waiting_for, '');
  await sleep(120);
  assert.equal(ros.lastState.elevator_waiting_for, 'door_open');
  await call('POST', '/mission/elevator_confirm', { waiting_for: 'door_open' });
  assert.equal(ros.lastState.elevator_waiting_for, '');
  await sleep(120);
  // Kapi acilmadi: kabine giris asamasi durur, manager devam onayi (resume) bekler.
  assert.equal(ros.lastState.elevator_waiting_for, 'resume');
  assert.equal(ros.lastState.elevator_stage, 1);
  // Tekrar dene: kapi bu sefer acilir ve ikinci onay istenmeden girilir.
  assert.equal((await call('POST', '/mission/elevator_retry')).status, 200);
  assert.equal(ros.lastState.elevator_waiting_for, '');
  await sleep(120);
  assert.equal(ros.lastState.elevator_waiting_for, 'floor_ready');
  assert.equal(ros.lastState.elevator_id, 'asansor1');
  await close();
});

test('durmus kabine giriste baska asansor gecilir; kabin ici bekleyiste gecilmez', async () => {
  const { ros, call, close } = await setup({
    approachMs: 40, doorCheckMs: 40, badElevators: ['asansor1'], alternatives: 1,
  });
  await call('POST', '/mission/start', { waypoint_ids: ['kat2/oda_205'] });
  await sleep(80);
  await call('POST', '/mission/elevator_confirm', { waiting_for: 'door_open' });
  await sleep(80);
  assert.equal(ros.lastState.elevator_waiting_for, 'resume');
  assert.equal((await call('POST', '/mission/elevator_unavailable')).status, 200);
  assert.equal(ros.lastState.elevator_id, 'asansor2');
  await close();
});

test('SSE adres listesi degisince waypoints, gorev degisince mission olayi yollar', async () => {
  const ros = new MockRos({ travelMs: 5000 });
  await ros.start();
  const server = createServer({ ros, mission: new MissionService({ ros }) });
  await new Promise((r) => server.listen(0, '127.0.0.1', r));
  const abort = new AbortController();
  const stream = await fetch(`http://127.0.0.1:${server.address().port}/api/v1/events`,
    { signal: abort.signal });
  const reader = stream.body.getReader();
  let text = '';
  const until = async (needle) => {
    while (!text.includes(needle)) text += new TextDecoder().decode((await reader.read()).value);
  };
  await until('event: snapshot');
  ros.emit('addresses', { map_id: 'kat1', floor: '1', addresses: [] });
  await until('event: waypoints\ndata: {"map":"kat1","floor":"1","waypoints":[]}');
  ros.lastAddresses = { map_id: 'zemin', floor: '-1',
    addresses: [{ id: 'a', name: 'A', room: '', map_id: 'zemin', floor: '-1', global_id: 'zemin/a',
      terminal: false, x: 0, y: 0, yaw: 0 }] };
  await ros.missionCommand('start', ['zemin/a']);
  await until('event: mission\ndata: {"phase":"driving"');
  abort.abort();
  server.closeAllConnections();
  server.close();
  await ros.stop();
});

test('ekran metinleri sunucudan gelir; ayar yoksa bos', async () => {
  const plain = await setup();
  assert.deepEqual((await plain.call('GET', '/ui/texts')).json, { texts: {} });
  await plain.close();
  const custom = await setup({ ui: { texts: { 'elevator.floor': 'Asansorde {floor}. kata basin' } } });
  const { status, json } = await custom.call('GET', '/ui/texts');
  assert.equal(status, 200);
  assert.equal(json.texts['elevator.floor'], 'Asansorde {floor}. kata basin');
  await custom.close();
});
