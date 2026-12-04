import test from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { MockRos } = require('../../src/ros/mockRos');
const { MissionService } = require('../../src/mission/missionService');
const { createServer } = require('../../src/api/server');

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/** Mock ROS ile sunucuyu bos portta acar ve istek yardimcisi dondurur. */
async function setup({ travelMs = 20, confirmPickup = false, ui } = {}) {
  const ros = new MockRos({ travelMs });
  await ros.start();
  const mission = new MissionService({ ros, confirmPickup });
  const results = [];
  mission.on('result', (r) => results.push(r.status));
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
  return { ros, mission, results, call, close };
}

/** Manager durumunu test icin elle kurar. */
function state(ros, mode, modeCode, task, goal) {
  ros.goal = goal;
  ros.setState(ros.makeState(mode, modeCode, task, 0, ''));
}

test('noktalar manager adres listesinden gelir, oda numarasi adda gorunur', async () => {
  const { call, close } = await setup();
  const res = await call('GET', '/waypoints');
  assert.equal(res.status, 200);
  assert.equal(res.json.map, 'mock');
  assert.deepEqual(res.json.waypoints.map((w) => [w.id, w.name, w.type]),
    [['sarj_1', 'Sarj istasyonu', 'goal'], ['oda_205', 'Oda 205 (205)', 'goal']]);
  assert.deepEqual((await call('GET', '/maps')).json, { active: 'mock', maps: ['mock'] });
  await close();
});

test('start go_to_address cagirir; oda numarasi kimlige cevrilir', async () => {
  const { ros, call, close } = await setup();
  assert.equal((await call('POST', '/mission/start', { waypoint_id: 'yok' })).status, 404);
  assert.equal((await call('POST', '/mission/start', {})).status, 400);
  const ok = await call('POST', '/mission/start', { waypoint_id: '205' });
  assert.equal(ok.status, 202);
  assert.equal(ok.json.waypoint_id, 'oda_205');
  assert.deepEqual(ros.calls, [['goToAddress', 'oda_205']]);
  await close();
});

test('adres listesi gelmeden start 503 verir', async () => {
  const { ros, call, close } = await setup();
  ros.lastAddresses = null;
  assert.deepEqual((await call('GET', '/waypoints')).json, { map: null, waypoints: [] });
  const res = await call('POST', '/mission/start', { waypoint_id: 'sarj_1' });
  assert.equal(res.status, 503);
  assert.equal(res.json.error.code, 'no_addresses');
  await close();
});

test('manager reddederse start 409 ve manager mesaji doner', async () => {
  const { ros, mission, call, close } = await setup();
  ros.goToAddress = async () => ({ accepted: false, message: 'hedef reddedildi: mod IDLE' });
  const res = await call('POST', '/mission/start', { waypoint_id: 'sarj_1' });
  assert.equal(res.status, 409);
  assert.deepEqual(res.json.error, { code: 'goal_rejected', message: 'hedef reddedildi: mod IDLE' });
  assert.equal(mission.targetId(), null);
  await close();
});

test('robot IDLE degilse start 409 verir, stop gorevi birakir ve CANCELED bildirir', async () => {
  const { results, call, close } = await setup({ travelMs: 5000 });
  await call('POST', '/mission/start', { waypoint_id: 'sarj_1' });
  const busy = await call('POST', '/mission/start', { waypoint_id: 'sarj_1' });
  assert.equal(busy.status, 409);
  assert.equal(busy.json.error.code, 'not_idle');
  assert.equal((await call('POST', '/mission/stop')).status, 200);
  assert.equal((await call('GET', '/status')).json.state.mode, 'IDLE');
  assert.deepEqual(results, ['CANCELED']);
  await close();
});

test('task_state DONE varistir ve ayni adrese ikinci gorev de sonuclanir', async () => {
  const { results, call, close } = await setup();
  await call('POST', '/mission/start', { waypoint_id: 'sarj_1' });
  await sleep(50);
  await call('POST', '/mission/start', { waypoint_id: 'sarj_1' });
  await sleep(50);
  assert.deepEqual(results, ['SUCCEEDED', 'SUCCEEDED']);
  await close();
});

test('onceki gorevden kalan DONE varis sayilmaz; FAILED ABORTED olur', async () => {
  const { ros, mission, results, close } = await setup();
  const goal = { x: 1.2, y: -3.0, yaw: 0.8 };
  state(ros, 'IDLE', 1, 'DONE', goal);
  ros.goToAddress = async () => ({ accepted: true, message: '' });
  await mission.start('sarj_1');
  state(ros, 'IDLE', 1, 'DONE', goal);
  assert.deepEqual(results, []);
  state(ros, 'NAVIGATING', 3, 'FOLLOW', goal);
  state(ros, 'HELP', 5, 'FAILED', goal);
  assert.deepEqual(results, ['ABORTED']);
  await close();
});

test('cevaptan once biten gorev de sonuclanir', async () => {
  const { ros, mission, results, close } = await setup();
  ros.goToAddress = async () => {
    state(ros, 'IDLE', 1, 'DONE', { x: 1.2, y: -3.0, yaw: 0.8 });
    return { accepted: true, message: '' };
  };
  await mission.start('sarj_1');
  assert.deepEqual(results, ['SUCCEEDED']);
  await close();
});

test('baska hedefle biten gorev varis sayilmaz, teslim onayi istemez', async () => {
  const { ros, mission, results, close } = await setup({ travelMs: 5000, confirmPickup: true });
  await mission.start('sarj_1');
  state(ros, 'IDLE', 1, 'DONE', { x: 9, y: 9, yaw: 0 });
  assert.deepEqual(results, ['CANCELED']);
  assert.equal(mission.pickupState().pending, false);
  await close();
});

test('asansor onayi yalniz manager beklerken kabul edilir', async () => {
  const { ros, call, close } = await setup();
  const none = await call('POST', '/mission/elevator_confirm');
  assert.equal(none.status, 409);
  assert.equal(none.json.error.code, 'elevator_rejected');
  ros.lastState = { ...ros.lastState, elevator_waiting_for: 'door_open' };
  assert.equal((await call('GET', '/status')).json.state.elevator_waiting_for, 'door_open');
  const stale = await call('POST', '/mission/elevator_confirm', { waiting_for: 'floor_ready' });
  assert.equal(stale.json.error.code, 'elevator_changed');
  assert.equal((await call('POST', '/mission/elevator_confirm', { waiting_for: 'door_open' })).status,
    200);
  assert.deepEqual(ros.calls.at(-1), ['elevatorConfirm']);
  await close();
});

test('SSE adres listesi degisince waypoints olayi yollar', async () => {
  const ros = new MockRos();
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
  await until('event: waypoints\ndata: {"map":"kat1","waypoints":[]}');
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
