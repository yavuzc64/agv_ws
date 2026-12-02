// AGV Konsolu: yuzen, kucultulebilir sanal kumanda. Joystick tutuldukca ~20 Hz /api/command/joystick
// gonderir; birakinca, sekme gizlenince ya da odak gidince sifir gonderir. Sunucu tarafi zaman asimi
// da (agv_console joystick_timeout_s) robotu durdurur. Hiz tavanlari sunucudadir, burada yalniz oran gider.
const SEND_PERIOD_MS = 50;
const DEAD_ZONE = 0.08;
const STORE_KEY = 'agv-joystick';

const panel = document.createElement('section');
panel.id = 'joy';
panel.setAttribute('aria-label', 'Kumanda');
panel.innerHTML = `
  <div class="joy-head" id="joy-head">
    <span class="joy-title">Kumanda</span>
    <span id="joy-state" class="joy-state mono">kilitli</span>
    <span class="grow"></span>
    <button type="button" id="joy-min" class="ib flat joy-min" aria-expanded="true" aria-label="Kumandayı küçült veya aç">–</button>
  </div>
  <div class="joy-body" id="joy-body">
    <button type="button" id="joy-arm" class="btn" aria-pressed="false">Kilidi aç</button>
    <div id="joy-pad" class="joy-pad disabled" role="application" aria-label="Joystick: yukarı ileri, aşağı geri, sağ ve sol dönüş">
      <div id="joy-knob" class="joy-knob"></div>
    </div>
    <label class="joy-speed"><span class="tl">Hız</span>
      <input id="joy-scale" type="range" min="10" max="100" step="5" value="50">
      <span id="joy-scale-v" class="mono">%50</span></label>
    <p class="note">Tutarken sürer, bırakınca durur. Kol varsa kol önce gelir; görev askıya alınır.</p>
  </div>`;
document.body.append(panel);

const $ = (id) => document.getElementById(id);
const pad = $('joy-pad');
const knob = $('joy-knob');
const joy = { armed: false, active: false, linear: 0, angular: 0, timer: null, inflight: false };

function loadPrefs() {
  try { return JSON.parse(localStorage.getItem(STORE_KEY) || '{}'); } catch (error) { return {}; }
}
function savePrefs(patch) {
  try { localStorage.setItem(STORE_KEY, JSON.stringify({ ...loadPrefs(), ...patch })); } catch (error) { /* tarayici depolamasi kapali */ }
}

async function post(linear, angular) {
  if (joy.inflight && (linear !== 0 || angular !== 0)) return;
  joy.inflight = true;
  try {
    await fetch('/api/command/joystick', { method: 'POST', body: JSON.stringify({ linear, angular }) });
  } catch (error) { /* baglanti yoksa sunucu zaman asimi durdurur */ }
  joy.inflight = false;
}

function setState(text, cls) {
  const badge = $('joy-state');
  badge.textContent = text;
  badge.className = `joy-state mono ${cls || ''}`;
}

function stop() {
  clearInterval(joy.timer); joy.timer = null;
  const wasActive = joy.active;
  joy.active = false; joy.linear = 0; joy.angular = 0;
  knob.style.transform = 'translate(0px, 0px)';
  setState(joy.armed ? 'hazır' : 'kilitli', joy.armed ? 'ok' : '');
  if (wasActive) { post(0, 0); setTimeout(() => post(0, 0), 60); }
}

function updateFromPointer(event) {
  const box = pad.getBoundingClientRect();
  const radius = box.width / 2 - knob.offsetWidth / 2;
  let dx = event.clientX - (box.left + box.width / 2);
  let dy = event.clientY - (box.top + box.height / 2);
  const length = Math.hypot(dx, dy);
  if (length > radius) { dx = (dx / length) * radius; dy = (dy / length) * radius; }
  knob.style.transform = `translate(${dx}px, ${dy}px)`;
  const scale = Number($('joy-scale').value) / 100;
  const norm = (value) => (Math.abs(value / radius) < DEAD_ZONE ? 0 : value / radius);
  joy.linear = -norm(dy) * scale;
  joy.angular = -norm(dx) * scale;
}

pad.addEventListener('pointerdown', (event) => {
  if (!joy.armed) return;
  pad.setPointerCapture(event.pointerId);
  joy.active = true;
  updateFromPointer(event);
  setState('sürüyor', 'warn');
  post(joy.linear, joy.angular);
  joy.timer = setInterval(() => post(joy.linear, joy.angular), SEND_PERIOD_MS);
});
pad.addEventListener('pointermove', (event) => { if (joy.active) updateFromPointer(event); });
for (const name of ['pointerup', 'pointercancel', 'lostpointercapture']) pad.addEventListener(name, stop);
window.addEventListener('blur', stop);
document.addEventListener('visibilitychange', () => { if (document.hidden) stop(); });

function setArmed(armed) {
  joy.armed = armed;
  $('joy-arm').setAttribute('aria-pressed', String(armed));
  $('joy-arm').textContent = armed ? 'Kilitle' : 'Kilidi aç';
  pad.classList.toggle('disabled', !armed);
  if (!armed) stop(); else setState('hazır', 'ok');
}
$('joy-arm').addEventListener('click', () => setArmed(!joy.armed));
$('joy-scale').addEventListener('input', (event) => {
  $('joy-scale-v').textContent = `%${event.target.value}`;
  savePrefs({ scale: event.target.value });
});

function setMinimized(minimized) {
  $('joy-body').hidden = minimized;
  $('joy-min').textContent = minimized ? '+' : '–';
  $('joy-min').setAttribute('aria-expanded', String(!minimized));
  if (minimized) setArmed(false);
  savePrefs({ minimized });
}
$('joy-min').addEventListener('click', () => setMinimized(!$('joy-body').hidden));

// Basligi surukleyerek paneli tasi; ekran disina cikmasin.
let dragOffset = null;
$('joy-head').addEventListener('pointerdown', (event) => {
  if (event.target.closest('button')) return;
  const box = panel.getBoundingClientRect();
  dragOffset = { x: event.clientX - box.left, y: event.clientY - box.top };
  $('joy-head').setPointerCapture(event.pointerId);
});
$('joy-head').addEventListener('pointermove', (event) => {
  if (!dragOffset) return;
  const left = Math.min(Math.max(0, event.clientX - dragOffset.x), window.innerWidth - panel.offsetWidth);
  const top = Math.min(Math.max(0, event.clientY - dragOffset.y), window.innerHeight - panel.offsetHeight);
  panel.style.left = `${left}px`; panel.style.top = `${top}px`;
  panel.style.right = 'auto'; panel.style.bottom = 'auto';
});
$('joy-head').addEventListener('pointerup', () => {
  if (dragOffset) savePrefs({ left: panel.style.left, top: panel.style.top });
  dragOffset = null;
});

const prefs = loadPrefs();
if (prefs.scale) { $('joy-scale').value = prefs.scale; $('joy-scale-v').textContent = `%${prefs.scale}`; }
if (prefs.left && prefs.top) {
  panel.style.left = prefs.left; panel.style.top = prefs.top; panel.style.right = 'auto'; panel.style.bottom = 'auto';
}
setMinimized(Boolean(prefs.minimized));
