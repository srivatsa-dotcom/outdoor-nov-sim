{
const $ = id => document.getElementById(id);
const store = { get: k => { try { return localStorage.getItem('fns.' + k) } catch { return null } }, set: (k, v) => { try { localStorage.setItem('fns.' + k, v) } catch {} } };
const S = { distro: store.get('distro') || 'humble', world: null, robot: store.get('robot') || 'skid4', robots: [], worlds: [], pin: null,
  ros: null, rosOk: false, state: null, ctrl: 'joystick', teleop: { lx: 0, lz: 0, az: 0 }, sentZero: true, running: false };
const M_PER_DEG = 111320;

// ---------- helpers ----------
const api = (path, opt) => fetch(`/${S.distro}/${path}`, opt).then(async r => {
  if (r.status === 502 || r.status === 504) throw new Error(`the ROS 2 ${cap(S.distro)} container isn't running. Start it with: docker compose up --build ${S.distro}`);
  const j = await r.json().catch(() => ({ error: `${r.status} ${r.statusText}` }));
  if (!r.ok) throw new Error(j.error || r.statusText); return j });
const post = (path, body) => api(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
function log(msg) { const li = document.createElement('li'), s = document.createElement('span'); s.textContent = new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' }); li.append(s, msg); $('log').prepend(li); while ($('log').children.length > 60) $('log').lastChild.remove() }
const fmt = (v, d = 1, u = '') => v == null || Number.isNaN(v) ? '—' : (+v).toFixed(d) + u;
const robot = () => S.robots.find(r => r.id === S.robot);
function setBusy(btn, busy, text) { btn.disabled = busy; if (text) btn.textContent = text }

// ---------- map ----------
const map = L.map('map', { zoomControl: true }).setView([20, 0], 2);
const sat = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', { maxZoom: 20, maxNativeZoom: 19, attribution: 'Imagery © Esri, Maxar, Earthstar Geographics' }).addTo(map);
const osm = L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 19, attribution: '© OpenStreetMap contributors' });
L.control.layers({ Satellite: sat, Streets: osm }, null, { position: 'bottomright' }).addTo(map);
const pinMk = L.circleMarker([0, 0], { radius: 8, color: '#f3eada', weight: 3, fillColor: '#34634f', fillOpacity: 1 });
const youMk = L.circleMarker([0, 0], { radius: 6, color: '#fff', weight: 2, fillColor: '#2a7de1', fillOpacity: 1 });
const accC = L.circle([0, 0], { radius: 1, color: '#2a7de1', weight: 1, fillOpacity: .08 });
const area = L.rectangle([[0, 0], [0, 0]], { color: '#f3eada', weight: 2, fill: false, dashArray: '6 6' });
const goalMk = L.circleMarker([0, 0], { radius: 7, color: '#0d1a0f', weight: 2, fillColor: '#f3eada', fillOpacity: 1 });
const trail = L.polyline([], { color: '#f3eada', weight: 3, opacity: .85 });
const botMk = L.marker([0, 0], { icon: L.divIcon({ className: '', iconSize: [34, 34], iconAnchor: [17, 17],
  html: '<svg class="bot-icon" viewBox="-17 -17 34 34"><g id="botArrow"><circle r="15" fill="#34634f" stroke="#f3eada" stroke-width="3"/><path d="M0-10 L7 7 L0 3 L-7 7Z" fill="#f3eada"/></g></svg>' }) });
const geo = (lat0, lon0, x, y) => [lat0 + y / M_PER_DEG, lon0 + x / (M_PER_DEG * Math.cos(lat0 * Math.PI / 180))];

function setPin(lat, lon, why) {
  S.pin = [lat, lon]; pinMk.setLatLng(S.pin).addTo(map); drawArea(); $('build').disabled = false;
  const g = $('gmaps'); g.href = `https://www.google.com/maps/@${lat},${lon},18z/data=!3m1!1e3`; g.hidden = false;
  $('locNote').textContent = `${why}: ${lat.toFixed(6)}, ${lon.toFixed(6)}`;
  map.setView(S.pin, Math.max(map.getZoom(), 17));
}
function drawArea() {
  if (!S.pin) return; const h = +$('size').value / 2, [lat, lon] = S.pin;
  area.setBounds([geo(lat, lon, -h, -h), geo(lat, lon, h, h)]).addTo(map);
}
$('size').onchange = drawArea;

// live location
let watchId = null, firstFix = true;
$('locate').onclick = () => {
  if (!navigator.geolocation) return log('This browser has no location access. Paste coordinates instead.');
  if (!isSecureContext) return log('Live location needs https or http://localhost. Open the app at localhost, or paste coordinates.');
  firstFix = true; $('locNote').textContent = 'Finding you…';
  if (watchId != null) navigator.geolocation.clearWatch(watchId);
  watchId = navigator.geolocation.watchPosition(p => {
    const { latitude: la, longitude: lo, accuracy: acc } = p.coords;
    youMk.setLatLng([la, lo]).addTo(map); accC.setLatLng([la, lo]).setRadius(acc).addTo(map);
    if (firstFix) { firstFix = false; setPin(la, lo, `You are here (±${Math.round(acc)} m)`); log(`Live location found, accurate to about ${Math.round(acc)} m.`) }
  }, e => { $('locNote').textContent = e.code === 1 ? 'Location permission was denied. Allow it in the browser, or paste coordinates.' : `Could not get your location: ${e.message}`; },
  { enableHighAccuracy: true, maximumAge: 5000, timeout: 20000 });
};
// paste coordinates or a Google Maps link
function parseLatLon(t) {
  // the place pin (!3d…!4d…) comes before @lat,lon, which is only the map view's centre
  const pats = [/!3d(-?\d+\.\d+)!4d(-?\d+\.\d+)/, /@(-?\d+\.\d+),(-?\d+\.\d+)/, /[?&](?:q|ll|query|center|destination)=(-?\d+\.?\d*),\s*(-?\d+\.?\d*)/, /^\s*(-?\d+\.?\d*)\s*[, ]\s*(-?\d+\.?\d*)\s*$/];
  for (const p of pats) { const m = t.match(p); if (m) { const la = +m[1], lo = +m[2]; if (Math.abs(la) <= 85 && Math.abs(lo) <= 180) return [la, lo] } }
  return null;
}
$('pasteForm').onsubmit = e => {
  e.preventDefault(); const t = $('paste').value.trim(), ll = parseLatLon(t);
  if (ll) return setPin(...ll, 'Pinned');
  log(/goo\.gl|maps\.app/.test(t) ? 'Short Google Maps links can’t be read here. Open it, then copy the full address bar link (it contains @lat,lon).' : 'Couldn’t find coordinates. Use “lat, lon” or a full Google Maps link.');
};

map.on('click', e => {
  if ($('goalMode').checked) return sendGoal(e.latlng.lat, e.latlng.lng);
  if (!S.running) setPin(e.latlng.lat, e.latlng.lng, 'Pinned');
});

// ---------- worlds ----------
async function loadWorlds() {
  try { S.worlds = await api('api/worlds') } catch { S.worlds = [] }
  const sel = $('worlds'); sel.length = 1;
  for (const w of S.worlds) { const o = new Option(`${w.lat.toFixed(4)}, ${w.lon.toFixed(4)} · ${w.size} m`, w.id); sel.add(o) }
  const want = S.world?.id || store.get('world'); if (want && S.worlds.some(w => w.id === want)) { sel.value = want; useWorld(S.worlds.find(w => w.id === want), false) }
}
$('worlds').onchange = () => { const w = S.worlds.find(w => w.id === $('worlds').value); if (w) useWorld(w, true) };
function useWorld(w, fly) {
  S.world = w; store.set('world', w.id);
  $('worldNote').textContent = `Field ready: ${w.size} m square, ground ${w.min_elev.toFixed(0)}–${w.max_elev.toFixed(0)} m above sea level${w.imagery === 'none' ? ', plain texture (imagery unavailable)' : ''}${w.buildings != null ? `, ${w.buildings} buildings` : ', no buildings (rebuild to add them)'}${w.roads ? `, ${w.roads} road surfaces` : ''}.`;
  if (fly) { S.pin = [w.lat, w.lon]; pinMk.setLatLng(S.pin).addTo(map); $('size').value = String(w.size); drawArea(); map.setView(S.pin, 17) }
  loadTerrain3d();
}
$('build').onclick = async () => {
  if (!S.pin) return;
  setBusy($('build'), true, 'Building terrain…'); $('worldNote').textContent = 'Downloading elevation and imagery for this square…';
  try { const w = await post('api/world', { lat: S.pin[0], lon: S.pin[1], size: +$('size').value }); (w.log || []).forEach(log); await loadWorlds(); $('worlds').value = w.id; useWorld(w, false); log('Terrain built. Pick a robot and start the simulation.') }
  catch (e) { $('worldNote').textContent = `Terrain build failed: ${e.message}`; log(`Terrain build failed: ${e.message}`) }
  finally { setBusy($('build'), false, 'Build terrain here') }
};

// ---------- robots ----------
async function loadRobots() {
  try { S.robots = await api('api/robots') } catch { S.robots = [] }
  if (!robot()) S.robot = S.robots[0]?.id;
  const box = $('robots'); box.replaceChildren();
  for (const r of S.robots) {
    const b = document.createElement('div'), btn = document.createElement('button'), t = document.createElement('b'), s = document.createElement('small');
    btn.className = 'card' + (r.id === S.robot ? ' on' : ''); btn.setAttribute('aria-pressed', r.id === S.robot);
    t.textContent = r.label; s.textContent = r.about; btn.append(t, s); btn.onclick = () => { S.robot = r.id; store.set('robot', r.id); loadRobots() };
    b.append(btn);
    if (!r.builtin) { const rm = document.createElement('button'); rm.className = 'rm'; rm.textContent = `Remove ${r.label}`; rm.onclick = async () => { try { await api(`api/robots/${r.id}`, { method: 'DELETE' }); log(`Removed ${r.label}.`); loadRobots() } catch (e) { log(e.message) } }; b.append(rm) }
    box.append(b);
  }
  applyRobotType();
}
function applyRobotType() {
  const r = robot(), t = S.running ? S.state?.type || r?.type : r?.type;
  document.body.classList.toggle('is-drone', t === 'drone');
  document.body.classList.toggle('has-arms', t === 'humanoid' || t === 'semi_humanoid');
  if (r) { $('vmax').max = Math.max(1, r.max_speed * 1.5).toFixed(1); if (+$('vmax').value > +$('vmax').max) $('vmax').value = r.max_speed; $('vmax').oninput() }
}
$('zip').onchange = async () => {
  const f = $('zip').files[0]; if (!f) return;
  if (f.size > 300 * 1024 * 1024) { $('zipNote').textContent = 'That zip is over 300 MB.'; return }
  $('zipNote').textContent = `Uploading ${f.name}…`;
  try { const r = await api('api/robots', { method: 'PUT', headers: { 'Content-Type': 'application/zip', 'X-Filename': f.name }, body: f }); S.robot = r.id; store.set('robot', r.id); $('zipNote').textContent = `Installed ${r.label} (${r.format.toUpperCase()}, ${r.type}).`; log(`Robot ${r.label} uploaded.`); loadRobots() }
  catch (e) { $('zipNote').textContent = `Upload refused: ${e.message}` }
  $('zip').value = '';
};

// ---------- simulation ----------
$('start').onclick = async () => {
  if (!S.world) return log('Build or pick a field first.');
  setBusy($('start'), true, 'Starting Gazebo…'); $('simNote').textContent = `Launching Gazebo Harmonic with ROS 2 ${cap(S.distro)}…`;
  try { await post('api/sim/start', { world: S.world.id, robot: S.robot }); S.running = true; trail.setLatLngs([]); log(`Simulation started on ${cap(S.distro)} with ${robot()?.label}.`); $('simNote').textContent = 'Running. Drive with the controls or tap the map with GPS goals on.' }
  catch (e) { $('simNote').textContent = `Could not start: ${e.message}`; log(`Start failed: ${e.message}`); $('logBox').open = true }
  finally { setBusy($('start'), false, 'Start in Gazebo'); pollSim() }
};
$('stop').onclick = async () => { try { await post('api/sim/stop', {}); S.running = false; log('Simulation stopped.'); $('simNote').textContent = 'Stopped.' } catch (e) { log(e.message) } };
const cap = s => s[0].toUpperCase() + s.slice(1);
async function pollSim() {
  try { const i = await api('api/info'); S.running = !!i.sim.running; if (i.sim.warning) $('simNote').textContent = i.sim.warning }
  catch { S.running = false }
  if ($('logBox').open) api('api/sim/log').then(l => { $('simLog').textContent = l.lines.join('\n') || 'No log yet.' }).catch(() => {});
}
$('logBox').ontoggle = pollSim;
async function pollDistros() {
  for (const [d, el] of [['humble', 'stH'], ['jazzy', 'stJ']]) {
    fetch(`/${d}/api/info`).then(r => r.ok ? r.json() : Promise.reject()).then(i => { $(el).textContent = i.sim.running ? 'running' : 'ready' }).catch(() => { $(el).textContent = 'offline' });
  }
}

// ---------- ROS link ----------
let stateSub, scanSub, teleopPub, cmdPub, reconnectT;
function connectRos() {
  clearTimeout(reconnectT); if (S.ros) { S.ros.removeAllListeners?.(); S.ros.close() }
  if (!window.ROSLIB) { $('stRos').textContent = 'roslib failed to load'; return }
  const url = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/${S.distro}/ws`;
  const ros = S.ros = new ROSLIB.Ros({ url });
  ros.on('connection', () => {
    if (ros !== S.ros) return; S.rosOk = true; $('stRos').textContent = `connected to ${cap(S.distro)}`;
    stateSub = new ROSLIB.Topic({ ros, name: '/nav/state', messageType: 'std_msgs/String', throttle_rate: 100, queue_length: 1 });
    stateSub.subscribe(m => { try { onState(JSON.parse(m.data)) } catch {} });
    scanSub = new ROSLIB.Topic({ ros, name: '/scan', messageType: 'sensor_msgs/LaserScan', throttle_rate: 250, queue_length: 1 });
    scanSub.subscribe(onScan);
    teleopPub = new ROSLIB.Topic({ ros, name: '/teleop/cmd_vel', messageType: 'geometry_msgs/Twist' });
    cmdPub = new ROSLIB.Topic({ ros, name: '/nav/cmd', messageType: 'std_msgs/String' });
    sendCmd({ op: 'speed', value: +$('vmax').value }, true);
  });
  const down = () => { if (ros !== S.ros) return; S.rosOk = false; $('stRos').textContent = 'offline, retrying'; reconnectT = setTimeout(connectRos, 3000) };
  ros.on('close', down); ros.on('error', () => {});
}
function sendCmd(c, quiet) {
  if (!S.rosOk || !cmdPub) { if (!quiet) log('Not connected to ROS yet. Start the simulation first.'); return false }
  cmdPub.publish({ data: JSON.stringify(c) }); return true;
}
function sendGoal(lat, lon) { if (sendCmd({ op: 'goto', lat, lon })) { goalMk.setLatLng([lat, lon]).addTo(map); log(`GPS goal sent: ${lat.toFixed(6)}, ${lon.toFixed(6)}`) } }

// ---------- telemetry ----------
let lastMsg = '';
function onState(s) {
  S.state = s; applyRobotType();
  if (s.msg && s.msg !== lastMsg) { lastMsg = s.msg; log(s.msg) }
  if (s.lat != null) {
    const ll = [s.lat, s.lon]; botMk.setLatLng(ll).addTo(map);
    const hdg = ((90 - s.yaw * 180 / Math.PI) % 360 + 360) % 360; document.getElementById('botArrow')?.setAttribute('transform', `rotate(${hdg})`);
    const pts = trail.getLatLngs(); const last = pts[pts.length - 1];
    if (!last || map.distance(last, ll) > 0.5) { trail.addLatLng(ll); if (pts.length > 2000) trail.setLatLngs(pts.slice(-1500)); trail.addTo(map) }
    if (s.goal) goalMk.setLatLng([s.goal.lat, s.goal.lon]).addTo(map); else goalMk.remove();
  }
  const hdg = s.yaw != null ? Math.round(((90 - s.yaw * 180 / Math.PI) % 360 + 360) % 360) + '°' : '—';
  const rows = [['Latitude', fmt(s.lat, 6)], ['Longitude', fmt(s.lon, 6)], ['Altitude', fmt(s.alt, 1, ' m')], ['Speed', fmt(s.speed, 1, ' m/s')],
    ['Heading', hdg], ['Mode', { manual: 'Manual', auto: 'Autonomous', idle: 'Idle' }[s.mode] || '—'], ['To goal', s.dist != null ? fmt(s.dist, 0, ' m') : '—'], ['Obstacle ahead', s.front != null ? fmt(s.front, 1, ' m') : 'clear']];
  $('tele').replaceChildren(...rows.map(([k, v]) => { const d = document.createElement('div'), t = document.createElement('dt'), dd = document.createElement('dd'); t.textContent = k; dd.textContent = v; d.append(t, dd); return d }));
  const hud = $('hud'); hud.hidden = false; hud.textContent = `${cap(S.distro)} · ${{ manual: 'Manual', auto: 'Autonomous', idle: 'Idle' }[s.mode]} · ${fmt(s.speed, 1, ' m/s')} · ${s.msg || ''}`;
  update3d(s); updateG3d(s);
}

// ---------- controllers ----------
const vmax = () => +$('vmax').value, wmax = 1.2;
$('vmax').oninput = () => { $('vmaxOut').textContent = (+$('vmax').value).toFixed(1) + ' m/s' };
$('vmax').onchange = () => sendCmd({ op: 'speed', value: vmax() }, true);
$('ctrlTabs').onclick = e => { const c = e.target.dataset.c; if (!c) return; S.ctrl = c;
  for (const b of $('ctrlTabs').children) b.classList.toggle('on', b.dataset.c === c);
  document.querySelectorAll('.ctrl').forEach(p => p.hidden = p.dataset.p !== c) };

// joystick
const joy = { x: 0, y: 0 };
{ const pad = $('pad'), knob = $('knob');
  const move = e => { const r = pad.getBoundingClientRect(), R = r.width / 2; let x = (e.clientX - r.left - R) / R, y = (e.clientY - r.top - R) / R; const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m } joy.x = x; joy.y = y; knob.style.transform = `translate(${x * (R - 35)}px,${y * (R - 35)}px)` };
  pad.onpointerdown = e => { pad.setPointerCapture(e.pointerId); move(e) };
  pad.onpointermove = e => { if (pad.hasPointerCapture(e.pointerId)) move(e) };
  pad.onpointerup = pad.onpointercancel = () => { joy.x = joy.y = 0; knob.style.transform = '' };
}
// levers spring back
for (const id of ['lvFwd', 'lvTurn', 'lvClimb', 'joyClimb']) $(id).addEventListener('pointerup', () => { if ($('spring').checked || id === 'joyClimb') $(id).value = 0 });
// hold buttons + keys
const held = new Set();
document.querySelectorAll('[data-hold]').forEach(b => {
  b.onpointerdown = e => { b.setPointerCapture(e.pointerId); held.add(b.dataset.hold) };
  b.onpointerup = b.onpointercancel = b.onlostpointercapture = () => held.delete(b.dataset.hold);
});
$('bStop').onclick = () => { held.clear(); sendCmd({ op: 'stop' }) };
document.querySelectorAll('[data-cmd]').forEach(b => b.onclick = () => runText(b.dataset.cmd));
const keyMap = { w: 'f', arrowup: 'f', s: 'b', arrowdown: 'b', a: 'l', arrowleft: 'l', d: 'r', arrowright: 'r', q: 'u', e: 'd' };
addEventListener('keydown', e => { if (e.target.matches('input,select,textarea')) return; const k = keyMap[e.key.toLowerCase()]; if (k) { held.add('k' + k); e.preventDefault() } });
addEventListener('keyup', e => { const k = keyMap[e.key.toLowerCase()]; if (k) held.delete('k' + k) });
addEventListener('blur', () => held.clear());

function readControls() {
  let lx = 0, az = 0, lz = 0; const has = k => held.has(k) || held.has('k' + k);
  lx += (has('f') ? 1 : 0) - (has('b') ? 1 : 0); az += (has('l') ? 1 : 0) - (has('r') ? 1 : 0); lz += (has('u') ? 1 : 0) - (has('d') ? 1 : 0);
  if (S.ctrl === 'joystick') {
    lx += -joy.y; az += -joy.x; lz += +$('joyClimb').value / 100;
    const gp = navigator.getGamepads?.()[0]; const dz = v => Math.abs(v) < .12 ? 0 : v;
    if (gp) { lx += -dz(gp.axes[1] || 0); az += -dz(gp.axes[0] || 0); lz += -dz(gp.axes[3] || 0) }
  }
  if (S.ctrl === 'levers') { lx += +$('lvFwd').value / 100; az += +$('lvTurn').value / 100; lz += +$('lvClimb').value / 100 }
  const c = v => Math.max(-1, Math.min(1, v));
  return { lx: c(lx) * vmax(), az: c(az) * wmax, lz: c(lz) * 1.5 };
}
setInterval(() => {
  const t = readControls(), active = Math.abs(t.lx) + Math.abs(t.az) + Math.abs(t.lz) > 0.01;
  if (!teleopPub || !S.rosOk || (!active && S.sentZero)) return;
  teleopPub.publish({ linear: { x: t.lx, y: 0, z: t.lz }, angular: { x: 0, y: 0, z: t.az } });
  S.sentZero = !active;
}, 100);

// text commands
function runText(raw) {
  const t = raw.trim().toLowerCase(); let m; const num = s => parseFloat(s);
  const cmds = [
    [/^(?:forward|fwd|f)\s+(-?[\d.]+)$/, m => ({ op: 'move', value: num(m[1]) })],
    [/^(?:back|backward|b)\s+([\d.]+)$/, m => ({ op: 'move', value: -num(m[1]) })],
    [/^(?:left|l)\s+([\d.]+)$/, m => ({ op: 'turn', value: num(m[1]) })],
    [/^(?:right|r)\s+([\d.]+)$/, m => ({ op: 'turn', value: -num(m[1]) })],
    [/^up\s+([\d.]+)$/, m => ({ op: 'climb', value: num(m[1]) })],
    [/^down\s+([\d.]+)$/, m => ({ op: 'climb', value: -num(m[1]) })],
    [/^speed\s+([\d.]+)$/, m => { $('vmax').value = m[1]; $('vmax').oninput(); return { op: 'speed', value: num(m[1]) } }],
    [/^arms\s+(up|down|-?[\d.]+)$/, m => ({ op: 'arms', value: m[1] === 'up' ? 90 : m[1] === 'down' ? 0 : num(m[1]) })],
    [/^wave$/, () => ({ op: 'wave' })], [/^stop$/, () => ({ op: 'stop' })],
    [/^(?:home)$/, () => S.world ? { op: 'goto', lat: S.world.lat, lon: S.world.lon } : null],
  ];
  if ((m = t.match(/^goto\s+(.+)$/))) { const ll = parseLatLon(m[1]); if (!ll) return log('Use: goto lat, lon'); return sendGoal(...ll) }
  for (const [re, f] of cmds) if ((m = t.match(re))) { const c = f(m); if (c && sendCmd(c)) log(`Sent: ${raw.trim()}`); return }
  log(`Unknown command “${raw.trim()}”. Try: forward 3, left 90, up 5, goto lat, lon, stop.`);
}
$('textForm').onsubmit = e => { e.preventDefault(); if ($('cmdIn').value.trim()) runText($('cmdIn').value); $('cmdIn').value = '' };

// ---------- 3D terrain view ----------
let R3 = null;
function init3d() {
  if (R3 || !window.THREE) return;
  const el = $('three'), renderer = new THREE.WebGLRenderer({ antialias: true }); renderer.setPixelRatio(Math.min(devicePixelRatio, 2)); el.prepend(renderer.domElement);
  const scene = new THREE.Scene(); scene.background = new THREE.Color('#cdd6c4');
  const cam = new THREE.PerspectiveCamera(50, 1, 0.3, 20000), ctl = new THREE.OrbitControls(cam, renderer.domElement);
  ctl.enableDamping = true; ctl.maxPolarAngle = 1.5;
  scene.add(new THREE.HemisphereLight('#fffaf0', '#3a4a30', 0.9)); const sun = new THREE.DirectionalLight('#fff', 0.6); sun.position.set(-1, 2, 1); scene.add(sun);
  const scanGeo = new THREE.BufferGeometry(); scanGeo.setAttribute('position', new THREE.Float32BufferAttribute(new Float32Array(360 * 3), 3));
  const scan = new THREE.Points(scanGeo, new THREE.PointsMaterial({ color: '#ff5a36', size: 0.25 })); scene.add(scan);
  R3 = { renderer, scene, cam, ctl, scan, bot: null, terrain: null, follow: true };
  new ResizeObserver(() => { const w = el.clientWidth, h = el.clientHeight; if (!w || !h) return; renderer.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix() }).observe(el);
  ctl.addEventListener('start', () => { R3.follow = false });
  (function loop() { requestAnimationFrame(loop); if (el.hidden) return; ctl.update(); renderer.render(scene, cam) })();
}
async function loadTerrain3d() {
  init3d(); if (!R3 || !S.world) return; const w = S.world;
  try {
    const buf = await fetch(`/${S.distro}/worlds/${w.id}/heights.bin`).then(r => { if (!r.ok) throw new Error(r.status); return r.arrayBuffer() });
    const h = new Float32Array(buf), g = new THREE.PlaneGeometry(w.size, w.size, w.res - 1, w.res - 1); g.rotateX(-Math.PI / 2);
    const p = g.attributes.position; for (let i = 0; i < p.count; i++) p.setY(i, h[i]); g.computeVertexNormals();
    const tex = new THREE.TextureLoader().load(`/${S.distro}/worlds/${w.id}/texture.jpg`); tex.anisotropy = R3.renderer.capabilities.getMaxAnisotropy();  // keeps roads sharp at low camera angles
    if (R3.terrain) { R3.scene.remove(R3.terrain); R3.terrain.geometry.dispose() }
    R3.terrain = new THREE.Mesh(g, new THREE.MeshLambertMaterial({ map: tex })); R3.scene.add(R3.terrain);
    R3.cam.position.set(-w.size * 0.45, w.range + w.size * 0.4, w.size * 0.55); R3.ctl.target.set(0, w.center_h, 0); R3.follow = true; R3.framed = false;
    $('threeEmpty').hidden = true;
    S.heights = h; loadBuildings3d(w, h); loadRoads3d(w, h);
  } catch (e) { log(`3D terrain failed to load: ${e.message}`) }
}
async function loadBuildings3d(w, h) {
  if (R3.buildings) { R3.scene.remove(R3.buildings); R3.buildings.traverse(o => o.geometry?.dispose()) }
  const list = await fetch(`/${S.distro}/worlds/${w.id}/buildings.json`).then(r => r.ok ? r.json() : []).catch(() => []);
  const g = new THREE.Group(), mat = new THREE.MeshLambertMaterial({ color: '#e3dccd' }), n = w.res - 1;
  const hAt = (x, y) => { const c = Math.round((x + w.size / 2) / w.size * n), r = Math.round((w.size / 2 - y) / w.size * n); return h[Math.max(0, Math.min(n, r)) * w.res + Math.max(0, Math.min(n, c))] || 0 };
  for (const b of list) {
    const shape = new THREE.Shape(b.pts.map(([x, y]) => new THREE.Vector2(x, y)));
    const geo = new THREE.ExtrudeGeometry(shape, { depth: b.h + 1, bevelEnabled: false }); geo.rotateX(-Math.PI / 2); // shape y (north) -> -z
    const m = new THREE.Mesh(geo, mat); m.position.y = Math.min(...b.pts.map(([x, y]) => hAt(x, y))) - 1; g.add(m);
  }
  R3.buildings = g; R3.scene.add(g);
}
async function loadRoads3d(w, h) {
  if (R3.roads) { R3.scene.remove(R3.roads); R3.roads.traverse(o => o.geometry?.dispose()) }
  const list = await fetch(`/${S.distro}/worlds/${w.id}/roads.json`).then(r => r.ok ? r.json() : []).catch(() => []);
  const n = w.res - 1, H = (r, c) => h[Math.max(0, Math.min(n, r)) * w.res + Math.max(0, Math.min(n, c))] || 0;
  const hAt = (x, y) => { const c = (x + w.size / 2) / w.size * n, r = (w.size / 2 - y) / w.size * n, c0 = Math.floor(c), r0 = Math.floor(r), fc = c - c0, fr = r - r0;
    return H(r0, c0) * (1 - fc) * (1 - fr) + H(r0, c0 + 1) * fc * (1 - fr) + H(r0 + 1, c0) * (1 - fc) * fr + H(r0 + 1, c0 + 1) * fc * fr };
  const T = 4, g = new THREE.Group(), maxAniso = R3.renderer.capabilities.getMaxAnisotropy(), mats = {};
  const mat = k => mats[k] ||= (() => { const t = new THREE.TextureLoader().load(`/${S.distro}/worlds/${w.id}/${k}.png`); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = maxAniso;
    return new THREE.MeshLambertMaterial({ map: t, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }) })();
  for (const rd of list) {  // same strip as the Gazebo roads.obj: 3 cm over the ground, texture repeats every 4 m
    const pos = [], uv = [], idx = [], half = rd.w / 2; let along = 0;
    rd.pts.forEach(([x, y], j) => {
      const a = rd.pts[Math.max(j - 1, 0)], b = rd.pts[Math.min(j + 1, rd.pts.length - 1)], dx = b[0] - a[0], dy = b[1] - a[1], ln = Math.hypot(dx, dy) || 1;
      if (j) along += Math.hypot(x - rd.pts[j - 1][0], y - rd.pts[j - 1][1]);
      for (const sx of [-1, 1]) { const px = x - sx * dy / ln * half, py = y + sx * dx / ln * half; pos.push(px, hAt(px, py) + 0.03, -py); uv.push((sx + 1) / 2 * rd.w / T, along / T) }
      if (j) { const q = 2 * (j - 1); idx.push(q, q + 2, q + 1, q + 1, q + 2, q + 3) }  // counter-clockwise from above, so the face points up
    });
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); geo.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2)); geo.setIndex(idx); geo.computeVertexNormals();
    g.add(new THREE.Mesh(geo, mat(rd.mat)));
  }
  R3.roads = g; R3.scene.add(g);
}
function botMesh(type) {
  const g = new THREE.Group(), m = c => new THREE.MeshLambertMaterial({ color: c }), add = (geo, c, x, y, z) => { const o = new THREE.Mesh(geo, m(c)); o.position.set(x, y, z); g.add(o); return o };
  if (type === 'drone') { add(new THREE.BoxGeometry(0.5, 0.15, 0.5), '#f3eada', 0, 0.1, 0); for (const [x, z] of [[.4, .4], [-.4, .4], [.4, -.4], [-.4, -.4]]) add(new THREE.CylinderGeometry(.2, .2, .03, 16), '#34634f', x, .2, z) }
  else if (type === 'humanoid') { add(new THREE.BoxGeometry(.25, .9, .4), '#34634f', 0, .45, 0); add(new THREE.BoxGeometry(.25, .55, .4), '#f3eada', 0, 1.2, 0); add(new THREE.SphereGeometry(.13, 16, 12), '#f3eada', 0, 1.65, 0) }
  else { add(new THREE.BoxGeometry(.9, .3, .55), '#f3eada', 0, .3, 0); add(new THREE.BoxGeometry(.2, .12, .5), '#34634f', .3, .5, 0);
    if (type === 'semi_humanoid') { add(new THREE.BoxGeometry(.3, .7, .4), '#34634f', 0, .8, 0); add(new THREE.SphereGeometry(.14, 16, 12), '#f3eada', 0, 1.3, 0) } }
  // tall marker so the robot is easy to find on a big field
  const pole = add(new THREE.CylinderGeometry(.06, .06, 12, 6), '#f3eada', 0, 6, 0); pole.material.transparent = true; pole.material.opacity = .7;
  return g;
}
function update3d(s) {
  if (!R3 || s.x == null) return;
  if (!R3.bot || R3.botType !== s.type) { if (R3.bot) R3.scene.remove(R3.bot); R3.bot = botMesh(s.type); R3.botType = s.type; R3.scene.add(R3.bot) }
  R3.bot.position.set(s.x, s.z, -s.y); R3.bot.rotation.y = s.yaw;
  if (!R3.framed) { R3.framed = true; R3.cam.position.set(s.x - 25, s.z + 18, -s.y + 25); R3.ctl.target.set(s.x, s.z, -s.y) }
  if (R3.follow) { R3.ctl.target.lerp(new THREE.Vector3(s.x, s.z, -s.y), .2) }
}
function onScan(m) {
  const s = S.state; if (!R3 || !s || s.x == null) return;
  const a = R3.scan.geometry.attributes.position.array; a.fill(0);
  const n = Math.min(360, m.ranges.length);
  for (let i = 0; i < n; i++) { const r = m.ranges[i]; if (!(r > m.range_min && r < m.range_max)) { a.set([s.x, s.z, -s.y], i * 3); continue }
    const ang = s.yaw + m.angle_min + i * m.angle_increment; a.set([s.x + r * Math.cos(ang), s.z + 0.5, -(s.y + r * Math.sin(ang))], i * 3) }
  R3.scan.geometry.attributes.position.needsUpdate = true;
}
const showView = v => {
  for (const [id, el, k] of [['vMap', 'map', 'map'], ['v3d', 'three', '3d'], ['vG3d', 'g3d', 'g3d']]) { $(id).classList.toggle('on', v === k); $(el).hidden = v !== k }
  if (v === 'map') map.invalidateSize(); else if (v === '3d') { init3d(); R3 && (R3.follow = true) } else initG3d();
};
$('vMap').onclick = () => showView('map'); $('v3d').onclick = () => showView('3d'); $('vG3d').onclick = () => showView('g3d');

// ---------- Google photorealistic 3D (browser only; Google's terms keep it out of Gazebo) ----------
const CESIUM = 'https://cdn.jsdelivr.net/npm/cesium@1.121.0/Build/Cesium/';
let G = null;
const loadScript = src => new Promise((ok, no) => { const s = document.createElement('script'); s.src = src; s.onload = ok; s.onerror = () => no(new Error('could not load ' + src)); document.head.append(s) });
$('keyForm').onsubmit = e => { e.preventDefault(); const k = $('gkey').value.trim(); if (!/^[\w-]{20,}$/.test(k)) return log('That doesn’t look like a Google API key.'); store.set('gkey', k); $('gkey').value = ''; initG3d() };
$('gKey').onclick = () => { store.set('gkey', ''); location.reload() };
$('gFollow').onclick = () => { if (G) G.viewer.trackedEntity = G.viewer.trackedEntity ? undefined : G.bot; $('gFollow').classList.toggle('on', !!G?.viewer.trackedEntity) };
async function initG3d() {
  const key = store.get('gkey');
  $('keyForm').hidden = !!key; if (!key || G) return;
  let viewer;
  try {
    window.CESIUM_BASE_URL = CESIUM;
    const css = document.createElement('link'); css.rel = 'stylesheet'; css.href = CESIUM + 'Widgets/widgets.css'; document.head.append(css);
    if (!window.Cesium) { log('Loading Google 3D…'); await loadScript(CESIUM + 'Cesium.js') }
    Cesium.GoogleMaps.defaultApiKey = key;
    viewer = new Cesium.Viewer('g3d', { globe: false, baseLayer: false, baseLayerPicker: false, geocoder: false, homeButton: false, sceneModePicker: false,
      navigationHelpButton: false, animation: false, timeline: false, fullscreenButton: false, infoBox: false, selectionIndicator: false });
    viewer.scene.skyAtmosphere.show = true;
    viewer.scene.primitives.add(await Cesium.createGooglePhotorealistic3DTileset(key));
    const HR = Cesium.HeightReference, col = Cesium.Color.fromCssColorString;
    const bot = viewer.entities.add({ position: Cesium.Cartesian3.fromDegrees(0, 0), show: false,
      point: { pixelSize: 16, color: col('#34634f'), outlineColor: Cesium.Color.WHITE, outlineWidth: 3, heightReference: HR.RELATIVE_TO_3D_TILE, disableDepthTestDistance: Number.POSITIVE_INFINITY },
      label: { text: 'robot', font: '600 14px Figtree, sans-serif', pixelOffset: new Cesium.Cartesian2(0, -22), fillColor: Cesium.Color.WHITE, outlineColor: col('#0d1a0f'), outlineWidth: 3, style: Cesium.LabelStyle.FILL_AND_OUTLINE, heightReference: HR.RELATIVE_TO_3D_TILE, disableDepthTestDistance: Number.POSITIVE_INFINITY } });
    const goal = viewer.entities.add({ position: Cesium.Cartesian3.fromDegrees(0, 0), show: false,
      point: { pixelSize: 12, color: Cesium.Color.WHITE, outlineColor: col('#0d1a0f'), outlineWidth: 2, heightReference: HR.CLAMP_TO_3D_TILE, disableDepthTestDistance: Number.POSITIVE_INFINITY } });
    G = { viewer, bot, goal };
    const c = S.state?.lat != null ? [S.state.lon, S.state.lat] : S.world ? [S.world.lon, S.world.lat] : S.pin ? [S.pin[1], S.pin[0]] : null;
    if (c) viewer.camera.setView({ destination: Cesium.Cartesian3.fromDegrees(c[0], c[1] - 0.004, 900), orientation: { heading: 0, pitch: Cesium.Math.toRadians(-35) } });
    document.querySelector('.gtools').hidden = false;
    if (S.state) updateG3d(S.state);
  } catch (e) {
    // Cesium rejects with a RequestErrorEvent (statusCode + response) rather than an Error
    const why = e?.message || (e?.statusCode ? `Google answered ${e.statusCode}${/key/i.test(String(e.response)) ? ' (API key refused)' : ''}` : String(e));
    log(`Google 3D failed: ${why}. Check the key has the Map Tiles API enabled and allows http://localhost:8080/*.`);
    if (viewer && !viewer.isDestroyed()) viewer.destroy();
    G = null; store.set('gkey', ''); $('keyForm').hidden = false;
  }
}
function updateG3d(s) {
  if (!G || s.lat == null) return;
  // height above the ground under the robot: the terrain grid gives ground level in the sim frame
  let above = 1;
  if (S.heights && S.world) { const w = S.world, n = w.res - 1, c = Math.round((s.x + w.size / 2) / w.size * n), r = Math.round((w.size / 2 - s.y) / w.size * n);
    above = Math.max(1, s.z - (S.heights[Math.max(0, Math.min(n, r)) * w.res + Math.max(0, Math.min(n, c))] || 0) + 1) }
  G.bot.position = Cesium.Cartesian3.fromDegrees(s.lon, s.lat, above); G.bot.show = true;
  if (s.goal) { G.goal.position = Cesium.Cartesian3.fromDegrees(s.goal.lon, s.goal.lat); G.goal.show = true } else G.goal.show = false;
}

// ---------- distro switch ----------
function setDistro(d) {
  S.distro = d; store.set('distro', d);
  for (const b of document.querySelectorAll('[data-d]')) { b.classList.toggle('on', b.dataset.d === d); b.setAttribute('aria-pressed', b.dataset.d === d) }
  connectRos(); loadRobots(); loadWorlds(); pollSim();
}
document.querySelectorAll('[data-d]').forEach(b => b.onclick = () => { if (b.dataset.d !== S.distro) { log(`Switched to ROS 2 ${cap(b.dataset.d)}.`); setDistro(b.dataset.d) } });

setDistro(S.distro); pollDistros(); setInterval(pollDistros, 5000); setInterval(pollSim, 3000);
log('Welcome. Use your live location or tap the map to pick a field.');
}
