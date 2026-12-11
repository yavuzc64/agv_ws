// AGV Konsolu: gecici "Asansor" paneli. Kapatilabilir, kucultulebilir, surukleyilebilir.
// Asansor gorevini baslatir, operator onaylarini (kapi acik, kata gelindi, devam) verir ve iptal eder.
// Komutlar manager'in /agv_manager/elevator servisine gider; kosullari manager de denetler.
// Panel yalniz acikken durum akisina (/api/events) baglanir.
const STORE_KEY = 'agv-elevator';
const STEPS = [
  ['NAV_DOOR_OUT', 'Kapı önüne (Nav2)'], ['TO_FRONT', 'Odadan asansör önüne'], ['WAIT_DOOR_OPEN', 'Kapı açık onayı'],
  ['ENTER_CABIN', 'Kabine giriş'], ['WAIT_FLOOR_READY', 'Kat onayı'], ['EXIT_CABIN', 'Kabinde dönüş ve çıkış'],
  ['TO_DOOR', 'Odadan çıkış'],
];
const NO_ROOM = { NAV_DOOR_OUT: 'NAV_FRONT' };
const CONFIRM_TEXT = { door_open: 'Kapı açık, gir', floor_ready: 'Kata gelindi, çık', resume: 'Devam et' };

const panel = document.createElement('section');
panel.id = 'elev';
panel.hidden = true;
panel.setAttribute('aria-label', 'Asansör');
panel.innerHTML = `
  <div class="elev-head" id="elev-head">
    <span class="elev-title">Asansör</span>
    <span id="elev-mode" class="elev-mode mono">-</span>
    <span class="grow"></span>
    <button type="button" id="elev-min" class="ib flat" aria-expanded="true" aria-label="Asansör panelini küçült veya aç">–</button>
    <button type="button" id="elev-close" class="ib flat" aria-label="Asansör panelini kapat">×</button>
  </div>
  <div class="elev-body" id="elev-body">
    <label class="tl" for="elev-select">Asansör</label>
    <select id="elev-select" class="sel"></select>
    <button type="button" id="elev-start" class="btn primary">Asansöre git</button>
    <ol id="elev-steps" class="elev-steps"></ol>
    <div id="elev-detail" class="mono note"></div>
    <button type="button" id="elev-confirm" class="btn primary" disabled>Onay bekleniyor değil</button>
    <div id="elev-msg" class="note"></div>
    <button type="button" id="elev-cancel" class="btn danger">İptal</button>
    <button type="button" id="elev-exit" class="btn" disabled>Asansör bölgesinden çık</button>
    <div class="hr"></div>
    <label class="tl" for="elev-floor">Elle kat geçişi (robot kabindeyken)</label>
    <select id="elev-floor" class="sel"></select>
    <button type="button" id="elev-arrive" class="btn" disabled>Kata vardık: haritayı değiştir</button>
    <p class="note">Asansör görevi sürerken pasiftir: kabine "Asansöre git" ile girdiyseniz önce İptal deyin. Kesilen görevden sonra robot kabinde ya da kapıdaysa “Asansör bölgesinden çık” onu dışarı çıkarır (önce İptal, mod IDLE).</p>
    <ul id="elev-catalog" class="mono note elev-catalog"></ul>
    <div class="hr"></div>
    <label class="tl" for="mis-stops">Teslimat durakları (virgülle: kat2/d_223, zemin/d_10)</label>
    <input id="mis-stops" class="sel" type="text" placeholder="harita/adres, harita/adres">
    <button type="button" id="mis-start" class="btn primary" disabled>Teslimatı başlat</button>
    <button type="button" id="mis-confirm" class="btn" disabled>Teslim edildi</button>
    <button type="button" id="mis-terminal" class="btn">Terminale dön</button>
    <button type="button" id="mis-cancel" class="btn danger">Teslimatı iptal et</button>
    <div id="mis-info" class="mono note"></div>
    <p class="note">Geçici panel. Robot yalnız bu panelden onay alınca kapıdan kabine girer ve çıkar.</p>
  </div>`;
document.body.append(panel);

const $ = (id) => document.getElementById(id);
const elev = { source: null, manager: null, elevators: [], building: null, floor: '', hasRoom: true };

function loadPrefs() { try { return JSON.parse(localStorage.getItem(STORE_KEY) || '{}'); } catch (error) { return {}; } }
function savePrefs(patch) { try { localStorage.setItem(STORE_KEY, JSON.stringify({ ...loadPrefs(), ...patch })); } catch (error) { /* depolama kapali */ } }

async function command(body) {
  try {
    const response = await fetch('/api/command/elevator', { method: 'POST', body: JSON.stringify(body) });
    const result = await response.json();
    $('elev-msg').textContent = `${result.ok ? '✔' : '✖'} ${result.message}`;
  } catch (error) { $('elev-msg').textContent = `✖ İstek başarısız: ${error}`; }
}

function stepKey(manager) {
  const step = manager.elevator.step || '';
  return step.startsWith('RESUME_') ? step.slice('RESUME_'.length) : step;
}

function render() {
  const manager = elev.manager;
  const info = manager && manager.elevator;
  const active = Boolean(info && info.id);
  const waiting = active ? info.waiting_for : '';
  const idle = Boolean(manager) && manager.mode === 'IDLE' && !active;
  $('elev-start').disabled = !idle || !$('elev-select').value;
  $('elev-cancel').hidden = !active;
  $('elev-arrive').disabled = !idle || !$('elev-floor').value;
  $('elev-exit').disabled = !idle;
  const mission = manager && manager.mission;
  const missionOn = Boolean(mission && mission.stops.length);
  $('mis-start').disabled = !idle || missionOn;
  $('mis-confirm').disabled = !(mission && mission.waiting_confirm);
  $('mis-info').textContent = missionOn
    ? `Durak ${mission.index + 1}/${mission.stops.length}: ${mission.stops[mission.index] || '-'}${mission.waiting_confirm ? ' (onay bekliyor)' : ''}` : '';
  const confirm = $('elev-confirm');
  confirm.disabled = !waiting;
  confirm.textContent = waiting ? CONFIRM_TEXT[waiting] || 'Onayla' : 'Onay beklenmiyor';
  const badge = $('elev-mode');
  badge.textContent = manager ? manager.mode : 'bağlantı yok';
  badge.className = `elev-mode mono ${waiting ? 'warn' : (active ? 'ok' : '')}`;
  const current = active ? stepKey(manager) : '';
  const room = elev.hasRoom;
  let reached = true;
  $('elev-steps').innerHTML = STEPS.filter(([key]) => room || !['TO_FRONT', 'TO_DOOR'].includes(key)).map(([key, label]) => {
    const effective = !room && key === 'NAV_DOOR_OUT' ? 'NAV_FRONT' : key;
    const now = active && (current === effective || (effective === 'NAV_DOOR_OUT' && current === 'NAV_DOOR_OUT'));
    if (now) reached = false;
    const done = active && reached;
    return `<li class="${now ? 'now' : (done ? 'done' : '')}">${label}</li>`;
  }).join('');
  const parts = [];
  if (active && info.step) parts.push(`adım ${info.step}`);
  if (active && info.clearance_m !== null) parts.push(`ön mesafe ${info.clearance_m.toFixed(2)} m`);
  if (active && waiting === 'resume') parts.push(`durma nedeni: ${manager.message}`);
  $('elev-detail').textContent = parts.join(' · ');
  if (active && manager.message && waiting !== 'resume') $('elev-msg').textContent = manager.message;
}

function connect() {
  if (elev.source) return;
  elev.source = new EventSource('/api/events');
  elev.source.onmessage = (event) => {
    try { elev.manager = JSON.parse(event.data).manager; } catch (error) { return; }
    render();
  };
  elev.source.onerror = () => { elev.manager = null; render(); };
}
function disconnect() { if (elev.source) { elev.source.close(); elev.source = null; } }

async function loadElevators() {
  try {
    const info = await (await fetch('/api/static')).json();
    elev.elevators = info.elevators || [];
    elev.building = info.building || null;
    elev.floor = info.floor || '';
  } catch (error) { elev.elevators = []; elev.building = null; }
  const select = $('elev-select');
  select.innerHTML = elev.elevators.map((item) => `<option value="${item.id}">${item.name || item.id}</option>`).join('');
  const saved = loadPrefs().selected;
  if (saved && elev.elevators.some((item) => item.id === saved)) select.value = saved;
  updateRoom();
  renderCatalog();
  if (elev.building && elev.building.error) { $('elev-msg').textContent = `✖ ${elev.building.error}`; return; }
  if (!elev.elevators.length) $('elev-msg').textContent = 'Bu katın haritasında asansör noktası yok (harita editöründe Asansör alanını doldurun).';
}
function doors(stop) { return stop.doors.map((door) => door.toUpperCase()).join('/'); }
// Secili asansorun gittigi diger katlar ve butun asansorlerin katalogu.
function renderCatalog() {
  const catalog = (elev.building && elev.building.elevators) || [];
  const chosen = catalog.find((entry) => entry.id === $('elev-select').value);
  const others = chosen ? chosen.stops.filter((stop) => stop.floor !== elev.floor) : [];
  $('elev-floor').replaceChildren(...others.map((stop) => new Option(`Kat ${stop.floor} · kapı ${doors(stop)}`, stop.floor)));
  $('elev-catalog').replaceChildren(...catalog.map((entry) => Object.assign(document.createElement('li'), {
    textContent: `${entry.id} · öncelik ${entry.priority}${entry.enabled ? '' : ' · kapalı'} · `
      + entry.stops.map((stop) => `kat ${stop.floor} (${doors(stop)})`).join(', '),
  })));
}
function updateRoom() {
  const item = elev.elevators.find((entry) => entry.id === $('elev-select').value);
  elev.hasRoom = item ? item.has_room : true;
}
$('elev-select').addEventListener('change', () => { savePrefs({ selected: $('elev-select').value }); updateRoom(); renderCatalog(); render(); });
$('elev-floor').addEventListener('change', render);

// Harita (kat) degisince asansor listesi yenilenir.
window.addEventListener('agv-map-loaded', () => { if (!panel.hidden) loadElevators().then(render); });

$('elev-start').addEventListener('click', () => command({ command: 'start', elevator_id: $('elev-select').value }));
$('elev-confirm').addEventListener('click', () => command({ command: 'confirm' }));
$('elev-cancel').addEventListener('click', () => command({ command: 'cancel' }));
async function mission(body) {
  try {
    const response = await fetch('/api/command/mission', { method: 'POST', body: JSON.stringify(body) });
    const result = await response.json();
    $('elev-msg').textContent = `${result.ok ? '✔' : '✖'} ${result.message}`;
  } catch (error) { $('elev-msg').textContent = `✖ İstek başarısız: ${error}`; }
}
$('mis-start').addEventListener('click', () => mission({
  command: 'start', stops: $('mis-stops').value.split(',').map((item) => item.trim()).filter(Boolean),
}));
$('mis-confirm').addEventListener('click', () => mission({ command: 'confirm' }));
$('mis-terminal').addEventListener('click', () => mission({ command: 'go_terminal' }));
$('mis-cancel').addEventListener('click', () => mission({ command: 'cancel' }));
$('elev-exit').addEventListener('click', () => command({ command: 'exit', elevator_id: '' }));
$('elev-arrive').addEventListener('click', () => command({
  command: 'floor_arrival', elevator_id: $('elev-select').value, target_floor: $('elev-floor').value,
}));

function setOpen(open) {
  panel.hidden = !open;
  savePrefs({ open });
  const button = document.getElementById('elev-open');
  if (button) button.setAttribute('aria-pressed', String(open));
  if (open) { loadElevators().then(render); connect(); } else disconnect();
}
function setMinimized(minimized) {
  $('elev-body').hidden = minimized;
  $('elev-min').textContent = minimized ? '+' : '–';
  $('elev-min').setAttribute('aria-expanded', String(!minimized));
  savePrefs({ minimized });
}
$('elev-close').addEventListener('click', () => setOpen(false));
$('elev-min').addEventListener('click', () => setMinimized(!$('elev-body').hidden));
document.getElementById('elev-open')?.addEventListener('click', () => setOpen(panel.hidden));

let dragOffset = null;
$('elev-head').addEventListener('pointerdown', (event) => {
  if (event.target.closest('button')) return;
  const box = panel.getBoundingClientRect();
  dragOffset = { x: event.clientX - box.left, y: event.clientY - box.top };
  $('elev-head').setPointerCapture(event.pointerId);
});
$('elev-head').addEventListener('pointermove', (event) => {
  if (!dragOffset) return;
  panel.style.left = `${Math.min(Math.max(0, event.clientX - dragOffset.x), window.innerWidth - panel.offsetWidth)}px`;
  panel.style.top = `${Math.min(Math.max(0, event.clientY - dragOffset.y), window.innerHeight - panel.offsetHeight)}px`;
  panel.style.bottom = 'auto';
});
$('elev-head').addEventListener('pointerup', () => {
  if (dragOffset) savePrefs({ left: panel.style.left, top: panel.style.top });
  dragOffset = null;
});

const prefs = loadPrefs();
if (prefs.left && prefs.top) { panel.style.left = prefs.left; panel.style.top = prefs.top; panel.style.bottom = 'auto'; }
setMinimized(Boolean(prefs.minimized));
setOpen(Boolean(prefs.open));
