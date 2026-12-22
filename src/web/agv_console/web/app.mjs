// AGV Konsolu: harita, komutlar ve durum panelleri. Tasarim: docs/AGV Konsolu - Yeni Arayuz Tasarimi.html
// Sunucu: agv_console dugumu (/api/state, /api/static, /api/map/*, /api/events, /api/command/*).
const $ = (id) => document.getElementById(id);
const canvas = $('map');
const ctx = canvas.getContext('2d');
const COLORS = { keepout: '#FF7B72', speed: '#F2B84B', fast: '#4FD1A5', gate: '#B79CFF', address: '#E8EDF4',
  path: '#4CC2FF', robot: '#4CC2FF', pose: '#F2B84B', goal: '#4FD1A5', fail: '#FF7B72' };
const state = {
  view: { cx: 0, cy: 0, scale: 40 }, info: null, layers: {}, snap: null, tool: 'pan', drag: null, mapId: null,
  maps: [], loading: false, awaitingPose: null,
  show: { keepout: true, speed: true, fast: true, gates: true, addresses: true, path: true },
  dirty: true, logOpen: true, logHeight: 132, fittedFor: null, mouse: null,
};

// ---- Gosterim sozlukleri -------------------------------------------------------------------
const TASK_VIEW = {
  NONE: ['Görev yok', 'neutral'], PLAN: ['Planlanıyor', 'neutral'], FOLLOW: ['Yol izleniyor', 'ok'],
  BLOCKED: ['Engel var, bekleniyor', 'warn'], RETRY: ['Yeniden deneniyor', 'warn'], STUCK: ['Takıldı', 'err'],
  RECOVER: ['Kurtarma sürüyor', 'warn'], SETTLE: ['Konum oturuyor', 'neutral'], DONE: ['Tamamlandı', 'ok'],
  FAILED: ['Başarısız', 'err'], SUSPENDED: ['Askıda', 'warn'], RELOCALIZE: ['Yeniden konumlanıyor', 'warn'],
  GATE: ['Geçitten geçiliyor', 'ok'],
};
const MODE_LEVEL = { IDLE: 'neutral', NAVIGATING: 'ok', MANUAL: 'warn', RECOVERING: 'warn', BOOT: 'neutral', HELP: 'err', FAULT: 'err' };
const GROUP_LEVEL = { RUNNING: 'ok', STARTING: 'warn', RESTARTING: 'warn', SLEEPING: 'warn', UNHEALTHY: 'err', FAILED: 'err', STOPPED: 'neutral' };
const GROUP_TEXT = { RUNNING: 'çalışıyor', STARTING: 'başlıyor', RESTARTING: 'yeniden başlıyor', SLEEPING: 'uyutuldu', UNHEALTHY: 'sağlıksız', FAILED: 'başarısız', STOPPED: 'durdu' };
const RESULT_VIEW = { DONE: ['Tamamlandı', 'ok'], FAILED: ['Başarısız', 'err'], CANCELLED: ['İptal', 'neutral'] };

// Kurtarma eylemleri: ad, aciklama, robotu surer mi (surerse onay istenir).
const RECOVERY = [
  ['turn_around', 'Yerinde dön (kurtarma)', true, 'Sekizgen gövdeyle yerinde döner; engelden sonra 100°, en fazla 180°. Sonra önde yer olduğu kadar, en fazla 30 cm düz gider (0,4 m/s).'],
  ['relocalize_turn', 'Konumlan: 90° dönüş', true, 'Lidar yeni duvarlar görsün diye yavaş 90° döner.'],
  ['nomotion_update', 'AMCL hareketsiz güncelleme', false, 'Robot durarak AMCL’den yeni poz ister; zaman aşımı içinde poz gelmezse biter.'],
  ['clear_costmaps', 'Costmap’leri temizle', false, 'Global ve local costmap’teki eski engel izlerini siler.'],
  ['gate_exit', 'Geçitten çık (eksen boyunca)', true, 'Robot bir geçit bölgesindeyse yakın uca pivotsuz, düşük hızda ileri ya da geri çıkar.'],
  ['r2_backtrack', 'R2 · İz üzerinden geri gel', true, 'Son sürülen yolu 0,25 m/s ile en fazla 0,5 m geri izler; haritada arkada 0,6 m boşluk ister, 3 s buzzer çalar (iz yoksa hemen biter).'],
  ['r4_rock', 'R4 · Sallama', true, '0,5 s geri, 1,5 s ileri, 0,5 s bekle, 3 s ileri (0,4 m/s); serbest zeminde 1,6 m ilerleyebilir: önde 2 m, arkada 0,6 m ister. Başlamadan 3 s buzzer çalar.'],
  ['r6_wheel_test', 'R6 · Tek teker çekiş testi', true, 'Sol ve sağ tekere sırayla darbe verir (0,3 m/s), çekişli tekerle yay çizer; yaklaşık 0,4 m ilerler.'],
  ['r7_help', 'R7 · Yardım çağır (HELP)', false, 'Manager’ı HELP moduna alır: ışık, siren ve operatör onayı.'],
];

// ---- PGM okuma ve katman goruntuleri -------------------------------------------------------
export function parsePgm(buffer) {
  const bytes = new Uint8Array(buffer);
  let pos = 0;
  const tokens = [];
  while (tokens.length < 4) {
    while (bytes[pos] === 35) { while (bytes[pos] !== 10) pos++; }
    while (bytes[pos] <= 32) pos++;
    let token = '';
    while (bytes[pos] > 32) token += String.fromCharCode(bytes[pos++]);
    tokens.push(token);
  }
  pos++;
  return { width: +tokens[1], height: +tokens[2], pixels: bytes.subarray(pos) };
}

function pgmCanvas(pgm, pixelToRgba) {
  const image = document.createElement('canvas');
  image.width = pgm.width; image.height = pgm.height;
  const out = image.getContext('2d').createImageData(pgm.width, pgm.height);
  for (let i = 0; i < pgm.pixels.length; i++) out.data.set(pixelToRgba(pgm.pixels[i]), i * 4);
  image.getContext('2d').putImageData(out, 0, 0);
  return image;
}

// Koyu tema: dolu hucre acik mavi, bos hucre arduvaz, bilinmeyen sahne rengi (seffaf).
const mapColor = (p) => (p < 100 ? [140, 196, 240, 255] : p > 235 ? [30, 42, 61, 255] : [0, 0, 0, 0]);
const maskColor = (rgb) => (p) => (p >= 255 ? [0, 0, 0, 0] : [...rgb, Math.round(((255 - p) / 255) * 170)]);

async function loadLayer(name, pixelToRgba) {
  const response = await fetch(`/api/map/${name}`);
  return response.ok ? pgmCanvas(parsePgm(await response.arrayBuffer()), pixelToRgba) : null;
}

async function loadStatic() {
  if (state.loading) return;
  state.loading = true;
  try { await fetchStatic(); } finally { state.loading = false; }
}

async function fetchStatic() {
  const info = await (await fetch('/api/static')).json();
  if (info.error) { toast(info.error); return; }
  state.info = info;
  if (info.building && info.building.error) toast(`✖ ${info.building.error}`);
  state.layers = {
    map: await loadLayer('map', mapColor),
    keepout: info.layers.keepout ? await loadLayer('keepout', maskColor([255, 123, 114])) : null,
    speed: info.layers.speed ? await loadLayer('speed', maskColor([242, 184, 75])) : null,
  };
  state.mapId = info.map_id;
  fillAddresses();
  window.dispatchEvent(new Event('agv-map-loaded'));
  if (state.fittedFor !== info.map_id) { fitView(); state.fittedFor = info.map_id; }
  state.dirty = true;
}

// ---- Donusumler ----------------------------------------------------------------------------
const toScreen = (x, y) => [(x - state.view.cx) * state.view.scale + canvas.width / 2, canvas.height / 2 - (y - state.view.cy) * state.view.scale];
const toWorld = (sx, sy) => [(sx - canvas.width / 2) / state.view.scale + state.view.cx, (canvas.height / 2 - sy) / state.view.scale + state.view.cy];

function fitView() {
  const info = state.info;
  if (!info || !canvas.width) return;
  const width = info.width * info.resolution, height = info.height * info.resolution;
  state.view.cx = info.origin[0] + width / 2;
  state.view.cy = info.origin[1] + height / 2;
  state.view.scale = Math.min(canvas.width / width, canvas.height / height) * 0.95;
  state.dirty = true;
}

function resize() {
  const box = $('stage').getBoundingClientRect();
  const first = !canvas.width;
  canvas.width = Math.round(box.width); canvas.height = Math.round(box.height);
  if (first) fitView();
  state.dirty = true;
}

function zoomBy(factor) {
  state.view.scale *= factor; state.dirty = true;
}

// ---- Cizim ---------------------------------------------------------------------------------
function drawImageLayer(image) {
  const info = state.info;
  if (!image || !info) return;
  const [sx, sy] = toScreen(info.origin[0], info.origin[1] + info.height * info.resolution);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(image, sx, sy, info.width * info.resolution * state.view.scale, info.height * info.resolution * state.view.scale);
}

function polygonPath(points) {
  ctx.beginPath();
  points.forEach(([x, y], i) => { const [sx, sy] = toScreen(x, y); i ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
  ctx.closePath();
}

function drawZones(zones, fill, stroke) {
  for (const zone of zones) {
    polygonPath(zone.polygon);
    ctx.fillStyle = fill; ctx.fill(); ctx.strokeStyle = stroke; ctx.lineWidth = 1.5; ctx.stroke();
  }
}

function drawArrow(x, y, yaw, size, color, halo) {
  const [sx, sy] = toScreen(x, y);
  ctx.save(); ctx.translate(sx, sy);
  if (halo) {
    ctx.beginPath(); ctx.arc(0, 0, size * 2, 0, 7); ctx.fillStyle = color + '24'; ctx.fill();
    ctx.setLineDash([3, 3]); ctx.strokeStyle = color + 'B3'; ctx.lineWidth = 1; ctx.stroke(); ctx.setLineDash([]);
  }
  ctx.rotate(-yaw);
  ctx.fillStyle = color; ctx.strokeStyle = '#04121C'; ctx.lineWidth = 1.5; ctx.lineJoin = 'round';
  ctx.beginPath(); ctx.moveTo(size, 0); ctx.lineTo(-size * 0.7, size * 0.62); ctx.lineTo(-size * 0.35, 0); ctx.lineTo(-size * 0.7, -size * 0.62);
  ctx.closePath(); ctx.fill(); ctx.stroke(); ctx.restore();
}

function drawLabel(text, x, y, color) {
  const [sx, sy] = toScreen(x, y);
  ctx.font = '500 12px Inter, system-ui, sans-serif';
  const width = ctx.measureText(text).width + 12;
  ctx.fillStyle = 'rgba(11,16,23,.82)'; ctx.fillRect(sx + 8, sy - 22, width, 20);
  ctx.fillStyle = color; ctx.fillText(text, sx + 14, sy - 8);
}

function drawGoalMarker(snap) {
  const manager = snap && snap.manager;
  if (!manager || manager.task === 'NONE' || manager.task === 'DONE') return;
  const [x, y] = manager.goal;
  const failed = manager.task === 'FAILED';
  const color = failed ? COLORS.fail : COLORS.goal;
  const [sx, sy] = toScreen(x, y);
  ctx.beginPath(); ctx.arc(sx, sy, 13, 0, 7); ctx.fillStyle = color + '29'; ctx.fill();
  ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.stroke();
  ctx.beginPath();
  if (failed) { ctx.moveTo(sx - 5, sy - 5); ctx.lineTo(sx + 5, sy + 5); ctx.moveTo(sx + 5, sy - 5); ctx.lineTo(sx - 5, sy + 5); }
  else { ctx.arc(sx, sy, 3, 0, 7); }
  ctx.stroke();
  if (failed) drawLabel(`Hedefe ulaşılamadı ${x.toFixed(2)}, ${y.toFixed(2)}`, x, y, '#FF9A93');
}

function draw() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  drawImageLayer(state.layers.map);
  if (state.show.keepout) drawImageLayer(state.layers.keepout);
  if (state.show.speed) drawImageLayer(state.layers.speed);
  const info = state.info;
  if (info && state.show.fast) drawZones(info.fast_zones, 'rgba(79,209,165,.18)', COLORS.fast);
  if (info && state.show.gates) {
    drawZones(info.gates, 'rgba(183,156,255,.2)', COLORS.gate);
    for (const gate of info.gates) { drawArrow(gate.a[0], gate.a[1], gate.a[2], 7, COLORS.gate); drawArrow(gate.b[0], gate.b[1], gate.b[2], 7, '#D9C8FF'); }
  }
  if (info && state.show.addresses) {
    for (const item of info.addresses) {
      drawArrow(item.x, item.y, item.yaw, 7, COLORS.address);
      drawLabel(item.room ? `${item.name} (${item.room})` : item.name, item.x, item.y, '#E8EDF4');
    }
  }
  const snap = state.snap;
  if (snap && state.show.path && snap.path.length) {
    ctx.beginPath(); ctx.strokeStyle = COLORS.path; ctx.lineWidth = 3; ctx.lineJoin = 'round';
    snap.path.forEach(([x, y], i) => { const [sx, sy] = toScreen(x, y); i ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
    ctx.stroke();
  }
  drawGoalMarker(snap);
  if (snap && snap.pose) drawArrow(snap.pose.x, snap.pose.y, snap.pose.yaw, 12, COLORS.robot, true);
  if (state.drag && state.drag.tool !== 'pan') {
    drawArrow(state.drag.x, state.drag.y, state.drag.yaw, 12, state.drag.tool === 'goal' ? COLORS.goal : COLORS.pose, true);
  }
  state.dirty = false;
}
function loop() { if (state.dirty) draw(); requestAnimationFrame(loop); }

// ---- Fare, arac ve komutlar ----------------------------------------------------------------
async function send(name, payload = {}) {
  try {
    const response = await fetch(`/api/command/${name}`, { method: 'POST', body: JSON.stringify(payload) });
    const result = await response.json();
    toast(`${result.ok ? '✔' : '✖'} ${result.message}`);
    return result.ok;
  } catch (error) { toast(`✖ İstek başarısız: ${error}`); return false; }
}

function setTool(name) {
  state.tool = name; state.drag = null; state.dirty = true;
  document.querySelectorAll('.tool').forEach((button) => button.setAttribute('aria-pressed', String(button.dataset.tool === name)));
  canvas.classList.toggle('aim', name !== 'pan');
  $('hint').hidden = name === 'pan';
}

function pointerWorld(event) {
  const box = canvas.getBoundingClientRect();
  return toWorld((event.clientX - box.left) * (canvas.width / box.width), (event.clientY - box.top) * (canvas.height / box.height));
}

// Dokunmatik: tek parmak kaydirir (ya da secili aracla poz/hedef verir), iki parmak yakinlastirir.
// Ikinci parmak degince bekleyen poz/hedef isaretlemesi gonderilmeden birakilir.
const touches = new Map();
let pinch = null;
function canvasPoint(x, y) {
  const box = canvas.getBoundingClientRect();
  return [(x - box.left) * (canvas.width / box.width), (y - box.top) * (canvas.height / box.height)];
}
function pinchFrame() {
  const [a, b] = [...touches.values()];
  return { dist: Math.max(1, Math.hypot(a.x - b.x, a.y - b.y)), mid: canvasPoint((a.x + b.x) / 2, (a.y + b.y) / 2) };
}
function startPan(x, y) {
  state.drag = { tool: 'pan', x: 0, y: 0, yaw: 0, px: x, py: y, cx: state.view.cx, cy: state.view.cy };
}

canvas.addEventListener('pointerdown', (event) => {
  if (event.button !== 0) return;
  canvas.setPointerCapture(event.pointerId);
  if (event.pointerType === 'touch') {
    touches.set(event.pointerId, { x: event.clientX, y: event.clientY });
    if (touches.size >= 2) {
      const frame = pinchFrame();
      pinch = { dist: frame.dist, scale: state.view.scale, world: toWorld(...frame.mid) };
      state.drag = null; state.dirty = true;
      return;
    }
  }
  const [x, y] = pointerWorld(event);
  state.drag = { tool: state.tool, x, y, yaw: 0, px: event.clientX, py: event.clientY, cx: state.view.cx, cy: state.view.cy };
});
canvas.addEventListener('pointermove', (event) => {
  if (touches.has(event.pointerId)) touches.set(event.pointerId, { x: event.clientX, y: event.clientY });
  if (pinch && touches.size >= 2) {
    const frame = pinchFrame();
    const scale = Math.min(2000, Math.max(0.5, pinch.scale * frame.dist / pinch.dist));
    state.view.scale = scale;
    // Parmaklarin ortasindaki dunya noktasi parmaklarin altinda kalir (iki parmakla kaydirma da olur).
    state.view.cx = pinch.world[0] - (frame.mid[0] - canvas.width / 2) / scale;
    state.view.cy = pinch.world[1] - (canvas.height / 2 - frame.mid[1]) / scale;
    state.dirty = true;
    return;
  }
  const [mx, my] = pointerWorld(event);
  $('coords').textContent = `${mx.toFixed(2)}, ${my.toFixed(2)} m`;
  const drag = state.drag;
  if (!drag) return;
  if (drag.tool === 'pan') {
    state.view.cx = drag.cx - (event.clientX - drag.px) / state.view.scale;
    state.view.cy = drag.cy + (event.clientY - drag.py) / state.view.scale;
  } else if (Math.hypot(mx - drag.x, my - drag.y) > 3 / state.view.scale) {
    drag.yaw = Math.atan2(my - drag.y, mx - drag.x);
  }
  state.dirty = true;
});
function endTouch(event) {
  touches.delete(event.pointerId);
  if (!pinch) return false;
  if (touches.size < 2) {
    pinch = null;
    const [rest] = [...touches.values()];
    if (rest) startPan(rest.x, rest.y); else state.drag = null;
  }
  return true;
}
canvas.addEventListener('pointercancel', (event) => { endTouch(event); state.drag = null; state.dirty = true; });
canvas.addEventListener('pointerup', async (event) => {
  if (event.button !== 0) return;
  if (endTouch(event)) return;
  const drag = state.drag;
  state.drag = null; state.dirty = true;
  if (!drag || drag.tool === 'pan') return;
  // Bir kez poz ya da hedef verilince arac otomatik Kaydir'a doner.
  setTool('pan');
  await send(drag.tool === 'pose' ? 'initial_pose' : 'goal', { x: drag.x, y: drag.y, yaw: drag.yaw });
});
// Sag tik: bekleyen poz/hedef isaretlemesini iptal eder ve Kaydir'a doner.
canvas.addEventListener('contextmenu', (event) => { event.preventDefault(); if (state.tool !== 'pan' || state.drag) setTool('pan'); });
window.addEventListener('keydown', (event) => { if (event.key === 'Escape' && state.tool !== 'pan') setTool('pan'); });
canvas.addEventListener('wheel', (event) => {
  event.preventDefault();
  const [bx, by] = pointerWorld(event);
  state.view.scale *= event.deltaY < 0 ? 1.15 : 1 / 1.15;
  const [ax, ay] = pointerWorld(event);
  state.view.cx += bx - ax; state.view.cy += by - ay; state.dirty = true;
}, { passive: false });

document.querySelectorAll('.tool').forEach((button) => button.addEventListener('click', () => setTool(button.dataset.tool)));
document.querySelectorAll('[data-layer]').forEach((chip) => chip.addEventListener('click', () => {
  const next = chip.getAttribute('aria-pressed') !== 'true';
  chip.setAttribute('aria-pressed', String(next)); state.show[chip.dataset.layer] = next; state.dirty = true;
}));
$('zoom-in').addEventListener('click', () => zoomBy(1.3));
$('zoom-out').addEventListener('click', () => zoomBy(1 / 1.3));
$('zoom-fit').addEventListener('click', fitView);
$('go-address').addEventListener('click', () => { if ($('address').value) send('go_to_address', { address: $('address').value }); else toast('Önce bir adres seç'); });
$('cancel').addEventListener('click', () => send('cancel'));
$('ack').addEventListener('click', () => send('acknowledge'));
$('reload').addEventListener('click', async () => { await send('reload_map'); setTimeout(loadStatic, 1500); });
$('alert-action').addEventListener('click', () => { $('recovery-panel').scrollIntoView({ behavior: 'smooth', block: 'center' }); $('recovery-action').focus(); });

$('hold').addEventListener('click', () => {
  const held = Boolean(state.snap && state.snap.manager && state.snap.manager.held);
  if (held && !window.confirm('Görev sürdürülecek, robot kendi hareket edecek.\nÇevre boş mu? Devam edilsin mi?')) return;
  send('hold', { enable: !held });
});
$('test-mode').addEventListener('click', () => send('test_mode', { enable: $('test-mode').getAttribute('aria-pressed') !== 'true' }));

function fillRecovery() {
  const select = $('recovery-action');
  select.replaceChildren(...RECOVERY.map(([id, label]) => Object.assign(document.createElement('option'), { value: id, textContent: label })));
  select.addEventListener('change', showRecoveryNote);
  showRecoveryNote();
}
function showRecoveryNote() {
  const item = RECOVERY.find(([id]) => id === $('recovery-action').value);
  const note = $('recovery-note');
  note.textContent = item ? `${item[2] ? 'Robotu hareket ettirir. ' : ''}${item[3]}` : '';
  note.classList.toggle('warn', Boolean(item && item[2]));
}
$('run-recovery').addEventListener('click', () => {
  const item = RECOVERY.find(([id]) => id === $('recovery-action').value);
  if (item[2] && !window.confirm(`“${item[1]}” robotu hareket ettirir.\nE-stop elinde ve çevre boş mu? Devam edilsin mi?`)) return;
  send('recovery', { action: item[0], timeout_s: Number($('recovery-timeout').value) });
});

// ---- Harita / kat secimi -------------------------------------------------------------------
async function loadMaps() {
  try { state.maps = (await (await fetch('/api/maps')).json()).maps; } catch (error) { return; }
  const select = $('map-select'), chosen = select.value;
  select.replaceChildren(
    Object.assign(document.createElement('option'), { value: '', textContent: 'Harita seç…' }),
    ...state.maps.map((item) => Object.assign(document.createElement('option'), {
      value: item.id, disabled: Boolean(item.error), title: item.error,
      textContent: item.error ? `${item.id} (bozuk paket)` : `${item.id} · kat ${item.floor} · ${item.addresses} adres`,
    })));
  if (state.maps.some((item) => item.id === chosen)) select.value = chosen;
}

function renderMapPanel(snap) {
  const manager = snap.manager, select = $('map-select');
  const current = manager ? manager.map_id : '';
  $('map-current').textContent = current ? `${current} · kat ${manager.floor}` : '-';
  const busy = !manager || !['NONE', 'DONE', 'FAILED'].includes(manager.task) || Boolean(manager.elevator.id);
  $('map-load').disabled = busy || !select.value || select.value === current;
  if (state.awaitingPose === current && snap.pose) state.awaitingPose = null;
  const note = $('map-note');
  if (busy) note.textContent = manager ? 'Görev sürerken harita değiştirilemez.' : 'Manager yok.';
  else if (state.awaitingPose) note.textContent = 'Harita yüklendi. “2D Pose Estimate” ile robotun yerini ver; poz gelene kadar mod BOOT kalır.';
  else note.textContent = '';
  note.classList.toggle('warn', Boolean(state.awaitingPose));
}

$('map-select').addEventListener('focus', loadMaps);
$('map-select').addEventListener('change', () => { if (state.snap) renderMapPanel(state.snap); });
$('map-load').addEventListener('click', async () => {
  const id = $('map-select').value;
  if (!window.confirm(`Harita “${id}” yüklenecek. Navigasyon yeniden açılır ve ilk pozu yeniden vermen gerekir.\nRobot bu haritanın katında mı?`)) return;
  if (await send('set_map', { map_id: id })) state.awaitingPose = id;
});

// ---- Karar gunlugu paneli ------------------------------------------------------------------
const maxLogHeight = () => Math.max(48, $('stage').clientHeight - 24 - 20 - 50);
function applyLog() {
  $('log-body').hidden = !state.logOpen;
  $('log-body').style.height = `${state.logHeight}px`;
  $('log-toggle').setAttribute('aria-expanded', String(state.logOpen));
  $('log-chevron').setAttribute('d', state.logOpen ? 'm6 9 6 6 6-6' : 'm18 15-6-6-6 6');
  $('log-last').hidden = state.logOpen; $('log-spacer').hidden = !state.logOpen;
}
$('log-toggle').addEventListener('click', () => { state.logOpen = !state.logOpen; applyLog(); });
const grab = $('log-grab');
let logDrag = null;
grab.addEventListener('pointerdown', (event) => { logDrag = { y: event.clientY, h: state.logHeight }; grab.setPointerCapture(event.pointerId); if (!state.logOpen) { state.logOpen = true; applyLog(); } });
grab.addEventListener('pointermove', (event) => { if (!logDrag) return; state.logHeight = Math.max(48, Math.min(maxLogHeight(), logDrag.h + (logDrag.y - event.clientY))); applyLog(); });
grab.addEventListener('pointerup', () => { logDrag = null; });
grab.addEventListener('pointercancel', () => { logDrag = null; });
grab.addEventListener('keydown', (event) => {
  const step = { ArrowUp: state.logHeight + 24, ArrowDown: state.logHeight - 24, End: maxLogHeight(), Home: 48 }[event.key];
  if (step === undefined) return;
  event.preventDefault(); state.logOpen = true; state.logHeight = Math.max(48, Math.min(maxLogHeight(), step)); applyLog();
});

// ---- Paneller ------------------------------------------------------------------------------
let toastTimer = null;
function toast(text) {
  const box = $('toast');
  box.textContent = text; box.classList.add('show');
  clearTimeout(toastTimer); toastTimer = setTimeout(() => box.classList.remove('show'), 3800);
}

function fillAddresses() {
  const select = $('address');
  const placeholder = Object.assign(document.createElement('option'), { value: '', textContent: 'Adres seç…' });
  const option = (item, prefix) => Object.assign(document.createElement('option'), {
    value: prefix + item.id,
    textContent: `${item.name}${item.room ? ` (${item.room})` : ''}${item.terminal ? ' · terminal' : ''}`,
  });
  // Baska kattaki adres de secilebilir; manager asansorle gider (start_trip).
  const floors = (state.info.building && state.info.building.floors) || [];
  const here = floors.find((entry) => entry.map_id === state.info.map_id);
  const groups = floors.length ? floors : [{ floor: state.info.floor, map_id: state.info.map_id, addresses: state.info.addresses }];
  const shown = here || !floors.length ? groups : [{ floor: state.info.floor, map_id: state.info.map_id, addresses: state.info.addresses }, ...groups];
  select.replaceChildren(placeholder, ...shown.map((entry) => {
    const current = entry.map_id === state.info.map_id;
    const group = document.createElement('optgroup');
    group.label = `Kat ${entry.floor}${current ? ' (buradasınız)' : ''}`;
    group.append(...entry.addresses.map((item) => option(item, current ? '' : `${entry.map_id}/`)));
    return group;
  }));
}

function el(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text !== undefined) node.textContent = text;
  return node;
}
const clock = (seconds) => new Date(seconds * 1000).toLocaleTimeString('tr-TR');
const num = (value, digits = 2) => (value === null || value === undefined ? '-' : value.toFixed(digits));
const setDot = (id, level) => { $(id).className = `dot ${level}`; };

function renderTiles(snap) {
  const field = snap.field_mode, pose = snap.pose;
  setDot('t-motor-dot', snap.motor_power ? 'ok' : 'err');
  $('t-motor').textContent = snap.motor_power ? 'Açık' : 'Kesik';
  $('t-motor-s').textContent = snap.motor_power ? 'Motor gücü açık' : 'Motor gücü kesik (e-stop?)';
  setDot('t-plc-dot', snap.plc.ok ? 'ok' : 'err');
  $('t-plc').textContent = snap.plc.ok ? 'Bağlı' : 'Sorun';
  $('t-plc-s').textContent = snap.plc.ok ? `Durum ${snap.plc.state}` : snap.plc.state;
  const names = { NORMAL: 'Normal', WIDE: 'Geniş', PIVOT: 'Pivot (kapalı)', FAULT: 'Doğrulanamıyor' };
  const levels = { NORMAL: 'ok', WIDE: 'ok', PIVOT: 'warn', FAULT: 'err' };
  setDot('t-field-dot', field ? levels[field.confirmed] || 'neutral' : 'neutral');
  $('t-field').textContent = field ? names[field.confirmed] || field.confirmed : '-';
  const pending = field && field.requested !== field.confirmed ? `istenen ${names[field.requested] || field.requested} · ` : '';
  $('t-field-s').textContent = field ? `${pending}${field.reason}` : 'mod bilgisi yok';
  $('t-speed').textContent = `${snap.speed.linear.toFixed(2)} m/s`;
  $('t-speed-s').textContent = `${snap.speed.angular.toFixed(2)} rad/s · tavan ${field ? field.cap.toFixed(2) : '-'}`;
  $('t-pose').textContent = pose ? `${num(pose.x)}, ${num(pose.y)}` : '-';
  $('t-pose-s').textContent = pose ? `yön ${Math.round(((pose.yaw * 180 / Math.PI) + 360) % 360)}°` : 'poz yok';
  $('t-unc').textContent = pose ? `${num(pose.xy_std)} m` : '-';
  $('t-unc-s').textContent = pose ? `açısal ${(pose.yaw_std * 180 / Math.PI).toFixed(1)}°` : '-';
  const { cpu_percent: cpu, memory_percent: ram } = snap.system;
  $('bar-cpu').style.width = `${cpu ?? 0}%`; $('val-cpu').textContent = cpu === null ? '-' : `%${cpu}`;
  $('bar-ram').style.width = `${ram ?? 0}%`; $('val-ram').textContent = ram === null ? '-' : `%${ram}`;
}

function renderHeader(snap) {
  const manager = snap.manager, field = snap.field_mode;
  $('b-map').textContent = manager && manager.map_id ? `${manager.map_id} · kat ${manager.floor}` : '-';
  $('b-mode').textContent = manager ? manager.mode : '-';
  setDot('b-mode-dot', manager ? MODE_LEVEL[manager.mode] || 'neutral' : 'neutral');
  $('b-field').textContent = field ? `${field.confirmed} · ${field.cap.toFixed(2)} m/s` : '-';
}

function renderGroups(snap) {
  const groups = snap.manager ? snap.manager.groups : [];
  const running = groups.filter((g) => g.state === 'RUNNING').length;
  const box = $('groups');
  box.replaceChildren(el('span', 'tl', `Süreç grupları · ${running}/${groups.length} çalışıyor`));
  for (const group of groups) {
    const item = el('span', 'proc');
    item.title = `${GROUP_TEXT[group.state] || group.state}${group.restarts ? ` · ${group.restarts} yeniden başlatma` : ''}`;
    item.append(el('span', `dot ${GROUP_LEVEL[group.state] || 'neutral'}`), el('span', 'mono', group.name));
    if (group.state !== 'RUNNING') item.append(el('span', 'muted', GROUP_TEXT[group.state] || group.state));
    box.append(item);
  }
}

function renderTask(snap) {
  const manager = snap.manager, field = snap.field_mode;
  let [title, level] = manager ? TASK_VIEW[manager.task] || [manager.task, 'neutral'] : ['Manager yok', 'err'];
  if (manager && manager.held) [title, level] = ['Bekletiliyor', 'warn'];
  renderHold(manager);
  $('task-banner').className = `banner ${level}`;
  $('task-title').textContent = title;
  $('task-code').textContent = manager ? manager.task : '-';
  $('task-retry').textContent = manager && manager.retries ? `deneme ${manager.retries}` : '';
  const active = manager && manager.task !== 'NONE';
  const rows = [
    ['Neden', manager ? manager.reason || manager.message || '-' : '-', true],
    ['Hedef', active ? `${num(manager.goal[0])}, ${num(manager.goal[1])}` : '-', true],
    ['Profil', manager ? manager.controller || '-' : '-', true],
  ];
  const kv = $('task-kv');
  kv.replaceChildren(...rows.map(([name, value, mono]) => {
    const row = el('div', 'kv'); row.append(el('dt', '', name), el('dd', mono ? 'mono' : '', value)); return row;
  }));
  const modes = el('div', 'kv'), reason = el('div', 'kv'), dd = el('dd');
  dd.append('istenen ', el('span', 'mono', field ? field.requested : '-'), ' · onaylı ', el('span', 'mono', field ? field.confirmed : '-'));
  modes.append(el('dt', '', 'Hokuyo modu'), dd);
  reason.append(el('dt', '', 'Mod nedeni'), el('dd', '', field ? field.reason : '-'));
  kv.append(modes, reason);
  appendHealth(kv, snap.health);
}

function healthName(bits) {
  const names = [[1, 'takılma'], [2, 'tek teker patinajı'], [4, 'iki teker patinajı'], [8, 'eğim']];
  return names.filter(([bit]) => bits & bit).map(([, name]) => name).join(' + ') || 'normal';
}

function appendHealth(kv, health) {
  const rows = health ? [
    ['Hareket', `${health.class} · ${healthName(health.class)}`],
    ['Artıklar', `takılma ${num(health.r_stall)} · patinaj ${num(health.r_slip)} m/s · dönüş ${num(health.r_yaw)} rad/s`],
    ['Tarama ölçümü', health.ref_valid ? 'geçerli' : 'geçersiz (patinaj ölçülemiyor)'],
    ['Son alarm', health.alarm ? `${healthName(health.alarm.class)} · ${new Date(health.alarm.t * 1000).toLocaleTimeString('tr-TR')}` : '-'],
  ] : [['Hareket', 'veri yok']];
  for (const [name, value] of rows) {
    const row = el('div', 'kv'); row.append(el('dt', '', name), el('dd', 'mono', value)); kv.append(row);
  }
}

function renderHold(manager) {
  const hold = $('hold'), test = $('test-mode');
  const held = Boolean(manager && manager.held);
  const active = Boolean(manager) && !['NONE', 'DONE', 'FAILED'].includes(manager.task);
  hold.textContent = held ? 'Devam et' : 'Görevi beklet';
  hold.classList.toggle('primary', held);
  hold.disabled = !(held || active);
  const on = Boolean(manager && manager.test_mode);
  test.textContent = `Takılınca beklet: ${on ? 'açık' : 'kapalı'}`;
  test.setAttribute('aria-pressed', String(on));
  test.classList.toggle('primary', on);
  test.disabled = !manager;
}

function renderAlert(snap) {
  const manager = snap.manager;
  const box = $('alert');
  const failed = manager && manager.task === 'FAILED';
  const system = manager && (manager.mode === 'HELP' || manager.mode === 'FAULT');
  box.hidden = !(failed || system);
  if (box.hidden) return;
  $('alert-title').textContent = failed ? 'Görev başarısız' : `Sistem ${manager.mode} modunda`;
  $('alert-sub').textContent = manager.reason || manager.message || '';
}

function renderTasks(snap) {
  const box = $('tasks');
  if (!snap.tasks.length) { box.replaceChildren(el('div', 'empty', 'Henüz bitmiş görev yok (arayüz açıkken birikir).')); return; }
  box.replaceChildren(...snap.tasks.slice(0, 5).map((task) => {
    const [text, level] = RESULT_VIEW[task.result] || [task.result, 'neutral'];
    const row = el('div', 'hrow');
    row.append(el('span', `pill ${level}`, text), el('span', 'mono', `${num(task.goal[0])}, ${num(task.goal[1])}`), el('span', 'mono muted', `${task.duration_s} s`));
    return row;
  }));
}

function renderRecoveries(snap) {
  $('recoveries').replaceChildren(...snap.recoveries.map((item) => {
    const row = el('li'), top = el('div', 'l1');
    top.append(el('span', 'mono t', clock(item.t)), el('span', 'tag mono', item.reason));
    row.append(top, el('div', 'l2 mono', `${item.source === 'operator' ? 'operatör' : 'görev'} · ${item.map_id || '-'} · kat ${item.floor || '-'} · ${num(item.x)}, ${num(item.y)}`));
    return row;
  }));
  if (!snap.recoveries.length) $('recoveries').replaceChildren(el('li', 'muted', 'Henüz kurtarma yok'));
}

const isError = (entry) => /FAILED|FAULT|HELP|STUCK|zaman a|takilma:|kurtulamadi|basarisiz/.test(entry.text);
function renderLog(snap) {
  const entries = snap.decisions.slice().reverse();
  $('log-body').replaceChildren(...entries.map((entry) => {
    const row = el('div', `logrow mono${isError(entry) ? ' err' : ''}`);
    row.append(el('span', 't', clock(entry.t)), el('span', 'tag', entry.category), el('span', 'txt', entry.text));
    return row;
  }));
  const last = entries[0];
  const line = $('log-last');
  line.textContent = last ? `${clock(last.t)} · ${last.text}` : 'henüz karar yok';
  line.classList.toggle('err', Boolean(last && isError(last)));
}

function render(snap) {
  renderHeader(snap); renderTiles(snap); renderGroups(snap); renderTask(snap); renderAlert(snap);
  renderTasks(snap); renderRecoveries(snap); renderLog(snap); renderMapPanel(snap);
}

function setLink(ok) {
  const badge = $('b-link');
  badge.className = `badge link ${ok ? 'ok' : 'bad'}`;
  badge.lastElementChild.textContent = ok ? 'Bağlı' : 'Bağlantı yok';
}

function connect() {
  const source = new EventSource('/api/events');
  source.onmessage = (event) => {
    state.snap = JSON.parse(event.data);
    setLink(true); render(state.snap);
    const mapId = state.snap.manager && state.snap.manager.map_id;
    if (mapId && mapId !== state.mapId) loadStatic();
    state.dirty = true;
  };
  source.onerror = () => setLink(false);
}

new ResizeObserver(resize).observe($('stage'));
fillRecovery(); applyLog(); setTool('pan');
resize();
loadMaps();
loadStatic().then(connect);
requestAnimationFrame(loop);
