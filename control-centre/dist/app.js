{
/* MS-60 fleet control: frontend.
   Talks to the control-centre API (backend/app.py). When no server answers (the
   hosted demo), it runs the same Python backend and simulator in the browser
   with Pyodide. */
const $ = s => document.querySelector(s);
const esc = v => String(v ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const fmt = (v, d = 0) => v == null || Number.isNaN(v) ? '–' : Number(v).toFixed(d);
const pc = v => v == null ? '–' : Math.round(v * 100) + '%';
const TZ = 'Asia/Dubai';
const tfmt = new Intl.DateTimeFormat('en-GB', {timeZone: TZ, hour: '2-digit', minute: '2-digit'});
const tfmtS = new Intl.DateTimeFormat('en-GB', {timeZone: TZ, hour: '2-digit', minute: '2-digit', second: '2-digit'});
const dfmt = new Intl.DateTimeFormat('en-GB', {timeZone: TZ, weekday: 'short', day: 'numeric', month: 'short'});
const hm = t => tfmt.format(new Date(t * 1000));
const ago = s => s == null ? 'never' : s < 90 ? `${Math.round(s)} s ago` : s < 5400 ? `${Math.round(s / 60)} min ago` : `${(s / 3600).toFixed(1)} h ago`;
const dur = m => m == null ? '–' : m < 90 ? `${Math.round(m)} min` : `${(m / 60).toFixed(1)} h`;
const FLAGS = [[1, 'Sensitive', 'FW-20: max 0.15 m/s'], [2, 'Sense', 'stop for a held optical reading'], [4, 'Shelter', 'wind parking spot'], [8, 'No reverse', 'narrow leg']];
const ALARM_MODES = ['CAPSIZED', 'LEAK_SOS', 'STUCK'];
const WARN_MODES = ['LOW_POWER', 'RETURNING', 'HOLD', 'AVOID', 'RENDEZVOUS'];
const MODE_TXT = {BOOT: 'Booting', PARKED: 'Parked', PATROL: 'Patrolling', VERIFY: 'Verifying', AVOID: 'Avoiding', RETURNING: 'Returning', HOLD: 'Holding',
  LOW_POWER: 'Low power', CAPSIZED: 'Capsized', LEAK_SOS: 'Leak SOS', STUCK: 'Stuck', RENDEZVOUS: 'Rendezvous', GOTO: 'Going to point'};
const STATUS_TXT = {CLEAN: 'Clean', OIL_SUSPECTED: 'Oil suspected', HIGH_CONFIDENCE: 'Oil, high confidence', ALGAE_BLOOM: 'Algae bloom'};
const SEV = {critical: ['Critical', 'alarm', '#ff3b30'], warning: ['Warning', 'warn', '#ff9500'], info: ['Notice', 'info', '#007aff']};
const PLAN_COLORS = ['#0a84ff', '#ff9f0a', '#bf5af2', '#30d158', '#ff375f', '#64d2ff', '#ffd60a', '#ac8e68', '#5e5ce6', '#ff453a', '#66d4cf', '#a2845e'];
const ICON = {
  warn: '<svg viewBox="0 0 24 24" fill="currentColor"><path d="M12 3 1.8 20.5h20.4L12 3zm-1 6h2v6h-2zm0 8h2v2h-2z"/></svg>',
  check: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"><path d="m5 12.5 4.5 4.5L19 7.5"/></svg>',
  drop: '<svg viewBox="0 0 24 24" fill="currentColor"><path d="M12 2.5S5 10.2 5 14.5a7 7 0 0 0 14 0C19 10.2 12 2.5 12 2.5z"/></svg>',
  sos: '<svg viewBox="0 0 24 24" fill="currentColor"><circle cx="12" cy="12" r="5"/><path d="M12 1v3M12 20v3M1 12h3M20 12h3" stroke="currentColor" stroke-width="2.4"/></svg>',
  area: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linejoin="round"><path d="M4 6l7-3 9 5-3 12-10-2z"/></svg>',
  boat: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M3 15c2 1.5 4 1.5 6 0s4-1.5 6 0 4 1.5 6 0"/><path d="M6 12l6-8 6 8z"/></svg>',
  route: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><circle cx="5" cy="18" r="2.2"/><circle cx="19" cy="6" r="2.2"/><path d="M7 18h7a3 3 0 0 0 0-6H10a3 3 0 0 1 0-6h7"/></svg>',
  radio: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><circle cx="12" cy="12" r="2"/><path d="M8 8a5.5 5.5 0 0 0 0 8M16 8a5.5 5.5 0 0 1 0 8M5 5a10 10 0 0 0 0 14M19 5a10 10 0 0 1 0 14"/></svg>',
};

const S = {st: null, sel: null, tab: 'fleet', edit: null, sec: null, area: null, pick: null, hist: {}, base: 'chart',
  layersOn: {sectors: 1, routes: 1, tracks: 1, mesh: 1, transit: 1, range: 0, mangrove: 1},
  clockAt: 0, nowAt: 0, warp: 1, logFilter: 'all', alertView: 'active', partition: null, confirmRemove: false, sheet: null};
let T; // transport
const store = {get: k => { try { return localStorage.getItem(k); } catch { return null; } }, set: (k, v) => { try { localStorage.setItem(k, v); } catch {} }};

/* ------------------------------------------------------------ transport */
function toast(msg) { const t = $('#toast'); t.textContent = msg; t.classList.add('show'); clearTimeout(toast.h); toast.h = setTimeout(() => t.classList.remove('show'), 3200); }
function boot(msg, pct, note) { $('#boot-msg').textContent = msg; if (pct != null) $('#boot-bar').style.width = pct + '%'; if (note != null) $('#boot-note').textContent = note; }

async function remoteTransport() {
  const r = await fetch('api/state', {cache: 'no-store'});
  if (!r.ok || !(r.headers.get('content-type') || '').includes('json')) throw new Error('no server');
  const first = await r.json();
  const token = () => { try { return localStorage.getItem('ms60token') || ''; } catch { return ''; } };
  const api = async (method, path, body) => {
    const res = await fetch(path.replace(/^\//, ''), {method, headers: {'content-type': 'application/json', ...(token() ? {authorization: 'Bearer ' + token()} : {})},
      body: method === 'GET' ? undefined : JSON.stringify(body || {})});
    const j = await res.json().catch(() => ({}));
    if (res.status === 401) { const t = window.prompt ? null : null; throw new Error('This server needs an access token (set MS60_TOKEN). Add it under Log > Settings.'); }
    if (!res.ok) throw new Error(j.error || res.statusText);
    return j;
  };
  const listen = cb => {
    const open = () => {
      const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + location.pathname.replace(/[^/]*$/, '') + 'ws' + (token() ? '?token=' + encodeURIComponent(token()) : ''));
      ws.onmessage = e => cb(JSON.parse(e.data));
      ws.onclose = () => setTimeout(open, 2000);
    };
    open();
  };
  return {mode: 'remote', first, api, listen};
}

async function demoTransport() {
  boot('No control-centre server here, so the backend runs in your browser', 5, 'Loading Python (Pyodide) and the MS-60 backend code. This takes 10 to 30 seconds the first time.');
  await new Promise((ok, bad) => { const s = document.createElement('script'); s.src = 'https://cdn.jsdelivr.net/pyodide/v0.29.5/full/pyodide.js'; s.onload = ok; s.onerror = () => bad(new Error('could not load Pyodide')); document.head.appendChild(s); });
  boot('Starting Python', 20);
  const py = await loadPyodide({indexURL: 'https://cdn.jsdelivr.net/pyodide/v0.29.5/full/'});
  boot('Loading numpy and cryptography', 40);
  await py.loadPackage(['numpy', 'cryptography', 'sqlite3']);
  boot('Loading the control-centre backend', 65);
  const res = await fetch('py/bundle.json'); if (!res.ok) throw new Error('backend bundle missing');
  const bundle = await res.json();
  for (const [path, b64] of Object.entries(bundle)) {
    const dir = '/app/' + path.split('/').slice(0, -1).join('/'); py.FS.mkdirTree(dir);
    py.FS.writeFile('/app/' + path, Uint8Array.from(atob(b64), c => c.charCodeAt(0)));
  }
  boot('Planning patrol routes for every sector and uploading them over the simulated mesh', 80);
  await new Promise(r => setTimeout(r, 30));
  py.runPython(`
import sys, json
sys.path.insert(0, '/app')
from ms60.site import build
core, api, sim = build('/app/sites/marawah.json', sim=True, warp=30)
_ev = []
core.on(lambda k, d: _ev.append({'type': k, 'data': d}))
def _call(m, p, b):
    c, o = api.handle(m, p, json.loads(b) if b else {})
    return json.dumps({'code': c, 'body': o}, default=str)
def _step(dt):
    sim.advance(dt * sim.clock.warp)
    ev = _ev[:]
    _ev.clear()
    ev.append({'type': 'clock', 'data': {'now': core.clock.now(), 'warp': sim.clock.warp, 'sim': sim.view()}})
    return json.dumps(ev, default=str)
`);
  const call = py.globals.get('_call'), step = py.globals.get('_step');
  const api = async (method, path, body) => {
    await new Promise(r => setTimeout(r, 0));
    const {code, body: out} = JSON.parse(call(method, path, JSON.stringify(body || {})));
    if (code >= 400) throw new Error(out.error || 'error ' + code);
    return out;
  };
  const first = await api('GET', '/api/state');
  const listen = cb => {
    let last = performance.now();
    setInterval(() => {
      const now = performance.now(); const dt = Math.min((now - last) / 1000, 2); last = now;
      for (const e of JSON.parse(step(dt))) cb(e);
    }, 250);
  };
  return {mode: 'demo', first, api, listen};
}

/* ------------------------------------------------------------ map */
const dark = matchMedia('(prefers-color-scheme: dark)');
const map = L.map('map', {zoomControl: true, attributionControl: true, zoomSnap: 0.25}).setView([24.29, 53.28], 13);
const bounds = [[24.235, 53.14], [24.345, 53.40]];
const S2 = 'Contains modified Copernicus Sentinel-2 data (25 Jan 2025)';
const chartL = L.imageOverlay('chart-light.png', bounds, {attribution: 'Chart drawn from ' + S2});
const chartD = L.imageOverlay('chart-dark.png', bounds, {attribution: 'Chart drawn from ' + S2});
const sat = L.imageOverlay('basemap.jpg', bounds, {attribution: S2});
const esri = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', {maxZoom: 19, attribution: 'Imagery © Esri, Maxar, Earthstar Geographics'});
const mangrove = L.imageOverlay('mangrove.png', bounds, {opacity: .7, className: 'mangrove-ov'});
map.fitBounds([[24.255, 53.18], [24.325, 53.37]]);
window.ms60map = map; // for scripted checks
const G = {sectors: L.layerGroup().addTo(map), routes: L.layerGroup().addTo(map), tracks: L.layerGroup().addTo(map), mesh: L.layerGroup().addTo(map),
  transit: L.layerGroup().addTo(map), range: L.layerGroup(), incidents: L.layerGroup().addTo(map), area: L.layerGroup().addTo(map),
  boats: L.layerGroup().addTo(map), edit: L.layerGroup().addTo(map), sim: L.layerGroup().addTo(map), gw: L.layerGroup().addTo(map)};
const boatMarkers = {};
const LAYERS = [['sectors', 'Sectors'], ['routes', 'Patrol routes'], ['tracks', 'Recent tracks'], ['transit', 'Transit paths'], ['mesh', 'Radio links'], ['range', 'Gateway range'], ['mangrove', 'Mangrove overlay']];

function setBase(b) {
  if (b === 'live' && T && T.mode !== 'remote') b = 'sat';
  S.base = b; store.set('ms60base', b);
  for (const l of [chartL, chartD, sat, esri]) l.remove();
  const chart = dark.matches ? chartD : chartL;
  ({chart, sat, live: esri})[b].addTo(map);
  if (b === 'live') esri.bringToBack();
  $('#map').style.background = b === 'chart' ? (dark.matches ? '#10263a' : '#96c7e8') : '#0b1926';
  document.querySelectorAll('#basemap button').forEach(x => x.classList.toggle('on', x.dataset.base === b));
  drawStatic();
}
dark.addEventListener('change', () => setBase(S.base));
$('#basemap').addEventListener('click', ev => { const b = ev.target.closest('button'); if (b) setBase(b.dataset.base); });
$('#layerlist').innerHTML = LAYERS.map(([k, l]) => `<label><span>${l}</span><input type="checkbox" class="switch" data-layer="${k}" ${S.layersOn[k] ? 'checked' : ''}></label>`).join('');
$('#layerlist').addEventListener('change', ev => { const k = ev.target.dataset.layer; if (k) { S.layersOn[k] = ev.target.checked ? 1 : 0; drawStatic(); } });

function legend() {
  const items = [`<span><span class="ln" style="border-top:3px solid #0a84ff"></span>Patrol route (boat colour)</span>`];
  if (S.layersOn.transit) items.push(`<span><span class="ln" style="border-color:#ffffff;border-top-style:dotted;border-top-width:3px;filter:drop-shadow(0 0 1px #000)"></span>Transit path over water</span>`);
  if (S.layersOn.mesh) items.push(`<span><span class="ln" style="border-color:#5ac8fa"></span>Radio link to gateway</span>`, `<span><span class="ln" style="border-color:#ff9f0a"></span>Relayed through another boat</span>`);
  if (S.base !== 'chart' && S.layersOn.mangrove) items.push(`<span><span class="sw" style="background:#3ddc84"></span>Mangrove (from the satellite scene)</span>`);
  $('#legend').innerHTML = items.join('');
}

function boatIcon(b, sel) {
  const st = b.status || {};
  const crit = activeAlarms().some(a => a.boat === b.id && a.severity === 'critical') || S.st.sos.some(s => s.boat === b.id && !s.cleared);
  const warn = !crit && activeAlarms().some(a => a.boat === b.id && a.severity === 'warning' && !a.acked);
  const off = !b.online;
  const html = `<div class="boat-ic${sel ? ' sel' : ''}">${crit ? '<div class="ring"></div>' : warn ? '<div class="ring warn"></div>' : ''}
    <svg width="22" height="22" viewBox="-11 -11 22 22" style="transform:rotate(${st.heading || 0}deg)">
      <path d="M0,-10 L7,8 L0,4 L-7,8 Z" fill="${off ? '#8e8e93' : b.color}" stroke="#fff" stroke-width="1.6" stroke-linejoin="round"/></svg>
    <span class="lbl">${esc(b.name)}${off ? ' · silent' : ''}</span></div>`;
  return L.divIcon({html, className: '', iconSize: [22, 22], iconAnchor: [11, 11]});
}

/* Predicted position: from the last report, follow the active route at the reported speed (max 10 min). */
function predict(b) {
  const st = b.status; if (!st || b.lat == null) return null;
  const age = Math.max(0, Math.min(600, S_now() - (b.last_seen || 0)));
  if (st.mode !== 'PATROL' || !b.route || !st.speed || age < 2) return [b.lat, b.lon];
  const w = b.route.waypoints; if (!w.length) return [b.lat, b.lon];
  let p = L.latLng(b.lat, b.lon), i = st.wp_index % w.length, left = st.speed * age;
  for (let k = 0; k < 40 && left > 0; k++) {
    const q = L.latLng(w[i].lat, w[i].lon), d = p.distanceTo(q);
    if (d >= left) { const f = left / d; return [p.lat + (q.lat - p.lat) * f, p.lng + (q.lng - p.lng) * f]; }
    left -= d; p = q; i = (i + 1) % w.length;
  }
  return [p.lat, p.lng];
}
function S_now() { return S.clockAt + (performance.now() - S.nowAt) / 1000 * (S.warp || 0); }

function drawBoats() {
  if (!S.st) return;
  for (const [id, m] of Object.entries(boatMarkers)) if (!S.st.boats.some(b => b.id === +id)) { m.remove(); delete boatMarkers[id]; }
  const alarmKey = activeAlarms().map(a => a.id + (a.acked ? 'a' : '')).join(',');
  for (const b of S.st.boats) {
    if (b.lat == null) continue;
    const pos = predict(b) || [b.lat, b.lon];
    let m = boatMarkers[b.id];
    if (!m) {
      m = boatMarkers[b.id] = L.marker(pos, {icon: boatIcon(b, S.sel === b.id), zIndexOffset: 1000, keyboard: true, title: b.name}).addTo(G.boats);
      m.on('click', () => selectBoat(b.id));
    }
    m.setLatLng(pos);
    const key = [b.status && b.status.heading, b.online, S.sel === b.id, b.status && b.status.mode, b.name, b.color, S.st.sos.length, alarmKey].join('|');
    if (m._k !== key) { m.setIcon(boatIcon(b, S.sel === b.id)); m._k = key; }
  }
}

function casing(pts, color, w, opts = {}) {
  L.polyline(pts, {color: '#000', weight: w + 3, opacity: .28, interactive: false, ...opts, dashArray: null}).addTo(opts.to);
  L.polyline(pts, {color, weight: w, opacity: .95, interactive: false, ...opts}).addTo(opts.to);
}

function drawStatic() {
  if (!S.st) return;
  const st = S.st, boatsById = Object.fromEntries(st.boats.map(b => [b.id, b]));
  for (const k of ['sectors', 'routes', 'tracks', 'mesh', 'transit', 'incidents', 'gw', 'range', 'sim', 'area']) G[k].clearLayers();
  const hideNormal = !!S.area;
  for (const s of st.sectors) {
    const b = boatsById[s.boat]; const col = b ? b.color : '#8e8e93';
    if (S.sec && S.sec.id === s.id) continue;
    L.polygon(s.polygon, {color: col, weight: 1.5, opacity: hideNormal ? .35 : .9, fillOpacity: hideNormal ? .02 : .07, dashArray: '6 5', interactive: false})
      .bindTooltip(esc(s.name), {permanent: !hideNormal, direction: 'center', className: 'sec-lbl'}).addTo(G.sectors);
    if (s.park) L.circleMarker(s.park, {radius: 5, color: '#fff', weight: 2, fillColor: col, fillOpacity: 1}).bindTooltip('Park point · ' + esc(s.name)).addTo(G.sectors);
  }
  if (S.partition) S.partition.forEach((p, i) => L.polygon(p.polygon, {color: PLAN_COLORS[i % PLAN_COLORS.length], weight: 2, dashArray: '2 6', fillOpacity: .12}).addTo(G.sectors));
  for (const b of st.boats) {
    if (b.route && !(S.edit && S.edit.boat === b.id) && !hideNormal) {
      const pts = b.route.waypoints.map(w => [w.lat, w.lon]);
      const line = b.route.loop ? pts.concat([pts[0]]) : pts;
      if (pts.length) casing(line, b.color, S.sel === b.id ? 3.5 : 2.4, {to: G.routes});
      if (S.sel === b.id) b.route.waypoints.forEach((w, i) => L.circleMarker([w.lat, w.lon], {radius: 3, color: '#fff', fillColor: b.color, fillOpacity: 1, weight: 1}).bindTooltip(`Waypoint ${i + 1}`).addTo(G.routes));
    }
    const tr = (b.track || []).map(p => [p[0], p[1]]);
    if (tr.length > 1) L.polyline(tr, {color: b.color, weight: 2, opacity: .6, dashArray: '1 5', lineCap: 'round', interactive: false}).addTo(G.tracks);
    if (b.transit && b.lat != null) {
      const pts = [[b.lat, b.lon], ...b.transit];
      casing(pts, '#ffffff', 2.5, {to: G.transit, dashArray: '1 6', lineCap: 'round'});
      L.circleMarker(b.transit[b.transit.length - 1], {radius: 6, color: '#fff', weight: 2, fillColor: b.color, fillOpacity: 1}).bindTooltip(`${esc(b.name)} heading here over water`).addTo(G.transit);
    }
    const path = (st.mesh.paths || {})[b.id] || [];
    const pos = id => id === 0 ? [st.gateway.lat, st.gateway.lon] : boatsById[id] && boatsById[id].lat != null ? [boatsById[id].lat, boatsById[id].lon] : null;
    for (let i = 0; i + 1 < path.length; i++) {
      const a = pos(path[i]), c = pos(path[i + 1]);
      if (a && c) L.polyline([a, c], {color: path.length > 2 ? '#ff9f0a' : '#5ac8fa', weight: 1.6, opacity: .85, dashArray: '4 6', interactive: false}).addTo(G.mesh);
    }
  }
  const gw = [st.gateway.lat, st.gateway.lon];
  L.marker(gw, {icon: L.divIcon({html: `<div class="gw-ic">${ICON.radio.replace('<svg', '<svg width="15" height="15"')}</div><span class="gw-lbl">${esc(st.gateway.name)}</span>`, className: '', iconSize: [22, 22], iconAnchor: [11, 11]})}).addTo(G.gw);
  L.circle(gw, {radius: st.config.radio_range_m, color: '#5ac8fa', weight: 1, dashArray: '3 6', fillOpacity: .03, interactive: false}).addTo(G.range);
  for (const inc of st.incidents) {
    if (inc.closed) continue;
    const algae = inc.kind === 'algae';
    L.circle([inc.lat, inc.lon], {radius: Math.max(inc.edge_m || 0, 12), color: algae ? '#34c759' : '#ff3b30', weight: 2, fillOpacity: .22}).addTo(G.incidents);
    const m = L.marker([inc.lat, inc.lon], {icon: L.divIcon({html: `<div class="inc-ic${algae ? ' algae' : ''}">${algae ? 'Algae' : 'Oil'} ${inc.id}</div>`, className: '', iconAnchor: [-8, 10]})}).addTo(G.incidents);
    m.on('click', () => setTab('alerts'));
    if (inc.drift_dir != null) {
      const d = (inc.drift_cms || 5) * 36 * 2;
      const lat2 = inc.lat + d * Math.cos(inc.drift_dir * Math.PI / 180) / 111320, lon2 = inc.lon + d * Math.sin(inc.drift_dir * Math.PI / 180) / (111320 * Math.cos(inc.lat * Math.PI / 180));
      L.polyline([[inc.lat, inc.lon], [lat2, lon2]], {color: '#ff3b30', weight: 3, dashArray: '8 5'}).bindTooltip('Drift, next 2 h').addTo(G.incidents);
    }
  }
  if (st.sim) for (const s of st.sim.slicks) L.circle([s.lat, s.lon], {radius: s.r, color: '#fff', weight: 1, dashArray: '2 3', fill: false, interactive: false}).addTo(G.sim);
  drawArea();
  for (const [k, on] of Object.entries(S.layersOn)) {
    const l = k === 'mangrove' ? mangrove : G[k]; if (!l) continue;
    (on && !(k === 'mangrove' && S.base === 'chart')) ? l.addTo(map) : l.remove();
  }
  legend();
  drawBoats();
}

/* ------------------------------------------------------------ helpers */
const activeAlarms = () => (S.st ? S.st.alarms.filter(a => !a.resolved) : []);
// alarms not already shown as an SOS call
const listedAlarms = () => activeAlarms().filter(a => !(['sos', 'leak'].includes(a.key) && S.st.sos.some(s => s.boat === a.boat && !s.cleared)));
const boatName = id => id === 0 || id == null ? 'Gateway' : (S.st.boats.find(b => b.id === id) || {name: `Node ${id}`}).name;
function alertCount() {
  const st = S.st;
  return listedAlarms().filter(a => !a.acked && a.severity !== 'info').length + st.incidents.filter(i => !i.closed && i.kind === 'oil').length + st.sos.filter(s => !s.cleared).length;
}

/* ------------------------------------------------------------ header */
function renderTop() {
  const st = S.st; if (!st) return;
  const online = st.boats.filter(b => b.online).length, patrol = st.boats.filter(b => b.status && b.status.mode === 'PATROL').length;
  const openInc = st.incidents.filter(i => !i.closed && i.kind === 'oil').length;
  const relayed = st.boats.filter(b => (b.hops || 0) > 0 && b.online).length;
  const act = activeAlarms(), crit = act.filter(a => a.severity === 'critical').length, warn = act.filter(a => a.severity === 'warning').length;
  const th = st.tide.height_cm;
  $('#site-sub').textContent = `${st.boats.length} MS-60 boats · ${T.mode === 'demo' ? 'demo in this browser' : st.config.sim ? 'simulated fleet' : 'live'}`;
  $('#kpis').innerHTML = [
    [`${online}/${st.boats.length}`, 'in contact', online < st.boats.length ? 'warn' : ''], [patrol, 'patrolling'], [relayed, 'via relay'],
    [crit + warn, crit + warn === 1 ? 'pod alarm' : 'pod alarms', crit ? 'alarm' : warn ? 'warn' : '', 'alerts'],
    [openInc, openInc === 1 ? 'oil incident' : 'oil incidents', openInc ? 'alarm' : '', 'alerts'],
    [th == null ? '–' : (th / 100).toFixed(2) + ' m', 'tide'], [`${fmt(st.weather.wind_ms, 1)} m/s`, 'wind']
  ].map(([v, l, c, tab]) => `<${tab ? 'button' : 'div'} class="kpi ${c || ''}"${tab ? ` data-tab="${tab}"` : ''}><b>${esc(v)}</b>${esc(l)}</${tab ? 'button' : 'div'}>`).join('');
  const sos = st.sos.filter(s => !s.cleared);
  const bar = $('#sosbar');
  bar.hidden = !sos.length;
  bar.innerHTML = sos.map(s => `<span>SOS from ${esc(boatName(s.boat))}: ${esc(s.reason)}, ${s.repeat}/3 at ${fmt(s.lat, 5)}, ${fmt(s.lon, 5)} · ${hm(s.t)}. Recovery beacon armed.</span>
    <button data-act="locate" data-lat="${s.lat}" data-lon="${s.lon}">Show</button><button data-act="clear-sos" data-boat="${s.boat}">Clear</button>`).join('');
  $('#alert-count').textContent = alertCount() || '';
}
$('#kpis').addEventListener('click', ev => { const b = ev.target.closest('[data-tab]'); if (b) { S.alertView = 'active'; setTab(b.dataset.tab); } });
function tickClock() {
  if (!S.st) return;
  const t = S_now();
  $('#clock').textContent = tfmtS.format(new Date(t * 1000));
  $('#clock-sub').textContent = dfmt.format(new Date(t * 1000)) + ' · Gulf time' + (S.st.config.sim ? ' · simulated' : '');
}

/* ------------------------------------------------------------ panel bits */
function setTab(t) { S.tab = t; document.querySelectorAll('#tabs button').forEach(b => b.classList.toggle('on', b.dataset.tab === t)); $('#view').scrollTop = 0; render(); }
function badgeFor(b) {
  const m = (b.status || {}).mode; if (!b.online && b.status) return `<span class="badge warn">Silent</span>`;
  if (!m) return `<span class="badge">Waiting for first report</span>`;
  const c = ALARM_MODES.includes(m) ? 'alarm' : WARN_MODES.includes(m) ? 'warn' : m === 'PATROL' || m === 'VERIFY' ? 'ok' : '';
  return `<span class="badge ${c}">${esc(MODE_TXT[m] || m)}</span>`;
}
function linkTxt(b) {
  if (b.hops == null) return 'no radio contact yet';
  const path = (S.st.mesh.paths || {})[b.id] || [];
  const via = path.slice(1, -1).map(id => (S.st.boats.find(x => x.id === id) || {}).name).filter(Boolean);
  return b.hops === 0 ? 'direct to gateway' : `relayed${via.length ? ' via ' + via.join(', ') : ''}`;
}
function sectorName(id) { const s = S.st.sectors.find(s => s.id === id); return s ? s.name : 'No sector'; }
const group = (title, body, opts = {}) => `<section class="group">${title != null ? `<div class="gh"><h3>${title}</h3>${opts.right || ''}</div>` : ''}${body}${opts.foot ? `<div class="gf">${opts.foot}</div>` : ''}</section>`;
const nav = (label, act, right = '') => `<div class="navrow"><button class="back" data-act="${act}">${esc(label)}</button><span class="grow"></span>${right}</div>`;
const tile = (v, unit, label, cls = '') => `<div class="tile ${cls}"><b>${v}${unit ? `<small>${unit}</small>` : ''}</b><span>${label}</span></div>`;
const meter = (f, cls = '') => `<div class="meter"><i class="${cls}" style="width:${Math.max(0, Math.min(100, f * 100)).toFixed(1)}%"></i></div>`;
const ESTIMATE = '<span class="estimate">Model estimate</span>';

function tideSvg() {
  const ev = S.st.tide.events; if (ev.length < 2) return '';
  const t0 = S_now() - 3 * 3600, t1 = t0 + 24 * 3600, W = 380, H = 60;
  const hAt = t => { for (let i = 0; i + 1 < ev.length; i++) { const a = ev[i], b = ev[i + 1]; if (a.utc <= t && t <= b.utc) { const x = (t - a.utc) / (b.utc - a.utc); return a.height_cm + (b.height_cm - a.height_cm) * (1 - Math.cos(Math.PI * x)) / 2; } } return null; };
  const hs = ev.map(e => e.height_cm), lo = Math.min(...hs) - 10, hi = Math.max(...hs) + 10, mean = hs.reduce((a, b) => a + b) / hs.length;
  const X = t => (t - t0) / (t1 - t0) * W, Y = h => H - (h - lo) / (hi - lo) * H;
  let d = '', win = '';
  for (let i = 0; i <= 96; i++) { const t = t0 + i / 96 * (t1 - t0), h = hAt(t); if (h == null) continue; d += (d ? 'L' : 'M') + X(t).toFixed(1) + ',' + Y(h).toFixed(1); }
  for (let i = 0; i < 96; i++) { const t = t0 + i / 96 * (t1 - t0), h = hAt(t); if (h != null && h >= mean) win += `<rect x="${X(t).toFixed(1)}" y="0" width="${(W / 96 + .5).toFixed(1)}" height="${H}" fill="currentColor" opacity=".1"/>`; }
  const xn = X(S_now());
  return `<svg viewBox="0 0 ${W} ${H}" preserveAspectRatio="none" role="img" aria-label="Tide for the next 21 hours">${win}<path d="${d}" fill="none" stroke="currentColor" stroke-width="2" vector-effect="non-scaling-stroke"/>
    <line x1="${xn}" x2="${xn}" y1="0" y2="${H}" stroke="#ff3b30" stroke-width="2" vector-effect="non-scaling-stroke"/></svg>`;
}

/* ------------------------------------------------------------ fleet */
function fleetView() {
  const st = S.st;
  if (S.sel != null) return boatView(st.boats.find(b => b.id === S.sel));
  const r = st.radio, pct = Math.min(1, r.airtime_ms_hour / r.budget_ms_hour);
  const act = activeAlarms();
  const boats = st.boats.map(b => {
    const s = b.status || {}, soc = s.soc;
    const al = act.filter(a => a.boat === b.id);
    const worst = al.some(a => a.severity === 'critical') ? 'alarm' : al.some(a => a.severity === 'warning') ? 'warn' : '';
    const up = b.upload && !['running', 'stored'].includes(b.upload.stage) ? ` · route v${b.upload.version} ${esc(b.upload.stage)}` : '';
    return `<div class="cell tap" data-boat="${b.id}"><div class="boatdot" style="background:${esc(b.color)}">${b.id}</div>
      <div class="body"><div class="title">${esc(b.name)} ${badgeFor(b)}${al.length ? `<span class="badge ${worst}">${al.length} alarm${al.length > 1 ? 's' : ''}</span>` : ''}</div>
      <div class="sub">${esc(sectorName(b.sector))} · ${esc(linkTxt(b))} · ${ago(b.age_s)}${up}</div>
      ${soc != null ? meter(soc / 100, soc < 30 ? 'low' : soc < 50 ? 'mid' : '') : ''}</div>
      <span class="val">${soc != null ? fmt(soc) + '%' : ''}</span><span class="chev">›</span></div>`; }).join('');
  return `${store.get('ms60hint-fleet') ? '' : `<div class="hint"><div class="ic" style="background:#007aff">${ICON.boat}</div><div><b>Your fleet at a glance</b><span class="small">Tap a boat here or on the map for its live telemetry and commands. Alarms for any pod problem appear under Alerts. New to the console? Open the <a href="manual.html">manual</a>.</span></div><button class="x" data-act="hide-hint" data-k="ms60hint-fleet" aria-label="Dismiss">✕</button></div>`}
    ${group('Boats', `<div class="list ind">${boats || '<div class="empty">No boats yet. Add your first one.</div>'}</div>`, {right: '<button class="link" data-act="add-boat">Add Boat</button>'})}
    ${group('Tide and patrol windows', `<div class="list"><div class="cell col tidebox">${tideSvg()}<div class="row t-foot"><span>Now ${hm(S_now())}</span><span class="grow"></span><span>+21 h</span></div></div></div>`, {foot: 'Shaded: mid to high water, when the creeks are deep enough to patrol.'})}
    ${group('Gateway radio', `<div class="list"><div class="cell"><div class="body">Frames received</div><span class="val">${r.rx} (${r.bad} rejected)</span></div>
      <div class="cell"><div class="body">Waiting to send</div><span class="val">${r.queued}</span></div>
      <div class="cell col"><div class="row"><span class="grow">Airtime, last hour</span><span class="val small">${(r.airtime_ms_hour / 1000).toFixed(1)} of ${(r.budget_ms_hour / 1000).toFixed(0)} s</span></div>${meter(pct, pct > .8 ? 'low' : 'blue')}</div>
      <div class="cell"><div class="body">Planning range</div><span class="val">${(st.config.radio_range_m / 1000).toFixed(1)} km</span></div></div>`, {foot: 'The 868 MHz band allows 1% airtime, so routes and commands queue when it is busy.'})}`;
}

function spark(rows, key, color) {
  const v = rows.map(r => r[key]).filter(x => x != null);
  if (v.length < 2) return '<svg class="spark"></svg>';
  const W = 300, H = 36, lo = Math.min(...v), hi = Math.max(...v) || 1, rng = hi - lo || 1;
  const d = v.map((x, i) => `${i ? 'L' : 'M'}${(i / (v.length - 1) * W).toFixed(1)},${(H - 3 - (x - lo) / rng * (H - 6)).toFixed(1)}`).join('');
  return `<svg class="spark" viewBox="0 0 ${W} ${H}" preserveAspectRatio="none"><path d="${d}" fill="none" stroke="${color}" stroke-width="2" vector-effect="non-scaling-stroke"/></svg>`;
}

function alarmCell(a, withBoat = true) {
  const [lbl, cls, col] = SEV[a.severity] || SEV.info;
  const b = S.st.boats.find(x => x.id === a.boat);
  const loc = b && b.lat != null ? `data-lat="${b.lat}" data-lon="${b.lon}"` : '';
  return `<div class="cell"><div class="ic" style="background:${a.resolved ? '#8e8e93' : col}">${a.resolved ? ICON.check : ICON.warn}</div>
    <div class="body"><div class="title">${withBoat ? esc(boatName(a.boat)) + ' · ' : ''}${esc(a.title)}${a.resolved ? '<span class="badge">resolved</span>' : a.acked ? '<span class="badge">acknowledged</span>' : `<span class="badge ${cls}">${lbl}</span>`}</div>
    <div class="sub">${esc(a.detail)}</div>
    <div class="sub">${a.resolved ? `${hm(a.opened)} to ${hm(a.resolved)}` : `since ${hm(a.opened)}`}${a.count > 1 ? ` · seen ${a.count}×` : ''}</div>
    ${a.resolved ? '' : `<div class="row" style="margin-top:6px">${loc ? `<button class="btn sm" data-act="locate" ${loc}>Show on map</button>` : ''}${withBoat && b ? `<button class="btn sm" data-boat="${b.id}">Open boat</button>` : ''}${a.acked ? '' : `<button class="btn sm" data-act="ack" data-id="${a.id}">Acknowledge</button>`}</div>`}</div></div>`;
}

function boatView(b) {
  if (!b) { S.sel = null; return fleetView(); }
  const s = b.status || {}, h = S.hist[b.id] || [];
  const cmds = S.st.commands.filter(c => c.boat === b.id).slice(0, 5);
  const nwp = b.route ? b.route.waypoints.length : 0;
  const al = activeAlarms().filter(a => a.boat === b.id);
  const soc = s.soc;
  return `${nav('Fleet', 'back', '<button class="btn sm" data-act="follow">Centre on map</button>')}
    <div class="head"><div class="row"><div class="boatdot" style="background:${esc(b.color)}">${b.id}</div><h2 class="t-large grow">${esc(b.name)}</h2>${badgeFor(b)}</div>
      <div class="t-sub">${esc(sectorName(b.sector))} · ${esc(linkTxt(b))} · last report ${ago(b.age_s)}${b.rssi != null ? ` · ${b.rssi} dBm` : ''}</div></div>
    ${al.length ? group('Active alarms', `<div class="list">${al.map(a => alarmCell(a, false)).join('')}</div>`) : ''}
    <div class="tiles">
      ${tile(fmt(soc), '%', 'battery', soc < 30 ? 'alarm' : soc < 50 ? 'warn' : '')}${tile(fmt(s.speed, 2), 'm/s', 'speed')}${tile(fmt(s.heading), '°', 'heading')}
      ${tile(s.depth_cm == null ? '–' : s.depth_cm, 'cm', 'depth')}${tile(fmt(s.patrol_min_left), 'min', 'patrol left today')}${tile(fmt(s.hdop, 1), '', 'GPS HDOP', s.hdop > 2 ? 'warn' : '')}
      ${tile(b.route_version ? 'v' + b.route_version : '–', '', `route${nwp ? `, wp ${(s.wp_index || 0) + 1} of ${nwp}` : ''}`)}${tile(fmt(s.pending_alerts), '', 'alerts queued')}${tile(fmt(s.bay_rh), '%', 'dry-bay humidity', s.bay_rh > 30 ? 'warn' : '')}
    </div>
    ${(s.faults || []).length ? `<div class="chips" style="margin:-12px 4px 18px">${s.faults.map(f => `<span>${esc(f.replace(/_/g, ' ').toLowerCase())}</span>`).join('')}</div>` : ''}
    ${group('Last 6 hours', `<div class="list"><div class="cell col">
      <div class="sparkrow"><span>Battery</span>${spark(h, 'soc', b.color)}<b>${fmt(s.soc)}%</b></div>
      <div class="sparkrow"><span>Speed</span>${spark(h, 'speed', b.color)}<b>${fmt(s.speed, 2)}</b></div>
      <div class="sparkrow"><span>Depth</span>${spark(h, 'depth_cm', b.color)}<b>${s.depth_cm ?? '–'} cm</b></div></div></div>`,
      {foot: 'Boats report every 5 minutes (15 in low power) to stay inside the radio duty cycle. Between reports the map moves the boat along its route at its last speed.'})}
    ${group('Commands', `<div class="btns">
      ${[['hold', 'Hold'], ['resume', 'Resume'], ['returntopark', 'Return to park'], ['patrolnow', 'Patrol now'], ['requeststatus', 'Report now'], ['clearfaults', 'Clear faults'], ['purgethrusters', 'Purge thrusters']]
        .map(([c, l]) => `<button class="btn${c === 'hold' ? ' danger' : ''}" data-cmd="${c}">${l}</button>`).join('')}
      <button class="btn" data-act="goto">Check a spot…</button></div>`, {foot: '“Check a spot” sends the boat to a point you pick, along a path that stays on water, then back to its route.'})}
    ${group('Daily patrol time', `<div class="list"><div class="cell"><div class="body">Minutes a day<div class="sub">0 lets the boat decide from its battery</div></div><input id="budget" type="number" min="0" max="600" value="0" aria-label="Patrol minutes a day"><button class="btn sm" data-act="budget">Send</button></div></div>`)}
    ${cmds.length ? group('Recent commands', `<ul class="loglist">${cmds.map(c => `<li><time>${hm(c.t)}</time><span>${esc(c.name)}: <b>${esc(c.state)}</b></span></li>`).join('')}</ul>`) : ''}
    ${group('Route', `<div class="list"><div class="cell tap" data-act="edit-route"><div class="ic" style="background:#5856d6">${ICON.route}</div><div class="body">Edit patrol route<div class="sub">${nwp ? `${nwp} waypoints, v${b.route_version}` : 'No route yet'}</div></div><span class="chev">›</span></div></div>`)}
    ${group('Boat settings', `<div class="list">
      <div class="cell"><div class="body">Name</div><input type="text" id="bname" value="${esc(b.name)}" aria-label="Boat name"></div>
      <div class="cell"><div class="body">Sector</div><select class="inp" id="bsector" aria-label="Sector"><option value="">None</option>${S.st.sectors.map(x => `<option value="${esc(x.id)}"${x.id === b.sector ? ' selected' : ''}>${esc(x.name)}</option>`).join('')}</select></div>
      <div class="cell"><div class="body">Node id<div class="sub">set on the boat with the console command id ${b.id}</div></div><span class="val">${b.id}</span></div>
      <div class="cell btncell" data-act="save-boat">Save changes</div></div>`)}
    ${group(null, `<div class="list"><div class="cell btncell danger" data-act="remove-boat">${S.confirmRemove ? `Tap again to remove ${esc(b.name)}` : 'Remove from fleet'}</div></div>`,
      {foot: 'Removing a boat frees its sector and stops the control centre tracking it. The boat itself keeps its last route until you change it.'})}`;
}

/* ------------------------------------------------------------ patrols */
function routesView() {
  const st = S.st;
  if (S.area) return areaView();
  if (S.edit) return editView();
  if (S.sec) return sectorEditView();
  return `<div class="list" style="margin-bottom:22px"><div class="cell tap" data-act="area-start"><div class="ic" style="background:#007aff">${ICON.area}</div>
      <div class="body"><div class="title">Plan an area</div><div class="sub">Outline any stretch of the reserve on the map. You get suggested paths, how many pods it needs, and how likely a spill is to be caught.</div></div><span class="chev">›</span></div></div>
    ${group('Patrol routes', `<div class="list ind">${st.boats.map(b => {
      const d = st.drafts[String(b.id)];
      return `<div class="cell tap" data-act="edit-route" data-boat="${b.id}"><div class="boatdot" style="background:${esc(b.color)}">${b.id}</div><div class="body"><div class="title">${esc(b.name)}${d ? '<span class="badge warn">draft</span>' : ''}</div>
        <div class="sub">${esc(sectorName(b.sector))} · ${b.route ? `${b.route.waypoints.length} waypoints, v${b.route_version}` : 'no route'}${b.upload ? ` · upload ${esc(b.upload.stage)}` : ''}</div></div><span class="chev">›</span></div>`; }).join('')}</div>
      <div class="row" style="margin-top:10px"><button class="btn grow" data-act="plan-all">Re-plan all as drafts</button><button class="btn primary grow" data-act="upload-all">Plan and upload all</button></div>`,
      {foot: 'Each route follows its sector\'s mangrove edge, stays on water and fits the daily patrol time with a 20% margin.'})}
    ${group('Sectors', `<div class="list">${st.sectors.map(s => {
      const b = st.boats.find(x => x.id === s.boat);
      return `<div class="cell"><i class="dot" style="background:${esc(b ? b.color : '#8e8e93')}"></i><div class="body"><div class="title">${esc(s.name)}</div><div class="sub">${s.park ? 'park point set' : 'no park point'}</div></div>
        <select class="inp" data-act="assign" data-sec="${esc(s.id)}" aria-label="Boat for ${esc(s.name)}"><option value="">No boat</option>${st.boats.map(x => `<option value="${x.id}"${x.id === s.boat ? ' selected' : ''}>${esc(x.name)}</option>`).join('')}</select>
        <button class="btn sm" data-act="edit-sector" data-sec="${esc(s.id)}">Edit</button></div>`; }).join('')}
      <div class="cell btncell" data-act="new-sector">Draw a new sector</div></div>`)}
    ${group('Split the reserve evenly', `<div class="list"><div class="cell"><div class="body">Number of sectors</div><input type="number" id="nsec" min="1" max="20" value="${st.boats.length}" aria-label="Number of sectors"><button class="btn sm" data-act="partition">Preview</button></div>
      ${S.partition ? '<div class="cell"><button class="btn grow" data-act="cancel-partition">Cancel</button><button class="btn primary grow" data-act="apply-partition">Apply</button></div>' : ''}</div>`,
      {foot: 'Divides the whole mangrove edge into equal, compact sectors, one per boat. Re-plan the routes afterwards.'})}
    ${group('Radio range for planning', `<div class="list"><div class="cell"><div class="body">Range</div><input type="number" id="range" min="200" step="100" value="${st.config.radio_range_m}" aria-label="Radio range in metres"><span class="small">m</span><button class="btn sm" data-act="range">Set</button></div></div>`,
      {foot: 'Used to draw relay paths and to warn when a route leaves radio reach. The dossier gives 5 to 15 km line of sight; use what your site survey measured.'})}`;
}

function loopRange(lm, budget) {
  const hi = Math.max(lm.p90, budget) * 1.1, X = v => (v / hi * 100).toFixed(1) + '%';
  return `<div class="range"><div class="track"></div><div class="span" style="left:${X(lm.p10)};width:calc(${X(lm.p90)} - ${X(lm.p10)})"></div><div class="med" style="left:${X(lm.median)}"></div><div class="bud" style="left:${X(budget)}" title="Daily patrol time"></div></div>
    <div class="rangelbl"><span>0</span><span>${Math.round(budget)} min daily patrol time</span></div>`;
}

function analysisBlock(a) {
  if (!a) return '';
  const lm = a.loop_min, d = a.detection, pn = a.pods_needed, budget = a.assumptions.budget_min;
  const cons = {"very steady": 'ok', steady: 'ok', variable: 'warn', unpredictable: 'alarm'}[a.consistency] || '';
  return group(`Realistic performance ${ESTIMATE}`, `<div class="list">
      <div class="cell col"><div class="row"><div class="grow"><div class="t-title3 num">${Math.round(lm.median)} min</div><div class="small">typical time for one loop</div></div><span class="badge ${cons}">${esc(a.consistency)}, ±${fmt(a.spread_pct)}%</span></div>
        ${loopRange(lm, budget)}<div class="small">8 loops in 10 take ${Math.round(lm.p10)} to ${Math.round(lm.p90)} min, depending on current, stops at roots and GPS slowdowns.</div></div>
      <div class="cell"><div class="body">Loops a day</div><span class="val">${fmt(a.loops_per_day, 1)}</span></div>
      <div class="cell"><div class="body">A spot is revisited every</div><span class="val">${dur(a.revisit_min_in_window)} of patrol</span></div>
      <div class="cell"><div class="body">Mangrove edge watched</div><span class="val">${(a.mangrove_edge_watched_m / 1000).toFixed(2)} km</span></div>
      <div class="cell"><div class="body">Energy per loop<div class="sub">${fmt(a.energy_share_of_day_pct)}% of a December day's solar harvest at this many loops</div></div><span class="val">${fmt(a.energy_wh, 1)} Wh</span></div></div>`)
    + group('Oil detection on this path', `<div class="list"><div class="cell col">
        ${[['Within 2 h', d.p_found_2h], ['Within 6 h', d.p_found_6h], ['Within 24 h', d.p_found_24h]].map(([l, v]) => `<div class="prob"><span>${l}</span>${meter(v, v < .5 ? 'mid' : '')}<b>${pc(v)}</b></div>`).join('')}
        <div class="small">Chance that a new spill along this path is seen at least once.</div></div>
      <div class="cell"><div class="body">Typical time to first sighting</div><span class="val">${d.median_hours_to_find == null ? 'over 24 h' : d.median_hours_to_find + ' h'}</span></div>
      <div class="cell"><div class="body">Confirmed (second pass) within 24 h</div><span class="val">${pc(d.p_confirmed_24h)}</span></div></div>`,
      {foot: `Accuracy per pass is assumed at ${pc(a.assumptions.p_sensor)}; the dossier says real accuracy can only be proven on a prototype. Boats patrol only in the tide windows, so most of the wait is time between windows.`})
    + group('Pods needed for this stretch', `<div class="list">
      <div class="cell"><div class="body">For 2 passes a day<div class="sub">${(pn.per_pod_edge_m / 1000).toFixed(2)} km of edge per pod in ${budget} min</div></div><span class="val"><b style="color:var(--label)">${pn.by_budget}</b> pod${pn.by_budget > 1 ? 's' : ''}</span></div>
      <div class="cell"><div class="body">Dossier rule of thumb<div class="sub">2 to 3 boats per 1 to 2 km of creek</div></div><span class="val">${pn.rule_of_thumb[0]} to ${pn.rule_of_thumb[1]}</span></div></div>`)
    + assumptionsBlock(a.assumptions);
}

function assumptionsBlock(p) {
  const f = (k, l, v, step, unit) => `<div class="cell"><div class="body">${l}</div><input type="number" data-asm="${k}" step="${step}" value="${v}" aria-label="${l}"><span class="small" style="width:44px">${unit}</span></div>`;
  return `<section class="group"><details class="assume list"><summary>Change the assumptions…</summary>
    ${f('p_sensor', 'Sensor hit rate per pass', Math.round(p.p_sensor * 100), 5, '%')}${f('current_max_ms', 'Strongest creek current', p.current_max_ms, .02, 'm/s')}
    ${f('slick_r0_median_m', 'Typical new slick radius', p.slick_r0_median_m, 5, 'm')}${f('budget_min', 'Patrol time a day', p.budget_min, 10, 'min')}
    ${f('stops_per_km_fringe', 'Stops at roots per km', p.stops_per_km_fringe, .5, '')}
    <div class="cell btncell" data-act="reanalyse">Recalculate</div></details>
    <div class="gf">Monte Carlo over ${p.runs} simulated loops and spills, using the dossier's speeds (0.40 m/s cruise, 0.15 m/s near sensitive roots) and two tide windows a day.</div></section>`;
}
function readAssumptions() {
  const o = {};
  document.querySelectorAll('[data-asm]').forEach(i => { const v = +i.value; if (!Number.isFinite(v)) return; o[i.dataset.asm] = i.dataset.asm === 'p_sensor' ? Math.min(1, Math.max(0.05, v / 100)) : v; });
  return o;
}

function editView() {
  const e = S.edit, b = S.st.boats.find(x => x.id === e.boat), st = e.stats;
  if (!b) { S.edit = null; return routesView(); }
  const cov = st ? st.coverage.reduce((a, c) => (a[c.link] = (a[c.link] || 0) + 1, a), {}) : {};
  const sel = e.selWp, w = sel != null ? e.wps[sel] : null;
  return `${nav('Patrols', 'close-edit', `<button class="btn sm" data-act="undo" ${e.undo.length ? '' : 'disabled'}>Undo</button>`)}
    <div class="head"><h2 class="t-large">${esc(b.name)}</h2><div class="t-sub">${esc(sectorName(b.sector))} · click the map to add a waypoint after the selected one, drag to move</div></div>
    <div class="btns" style="margin-bottom:22px">
      <button class="btn primary" data-act="auto-plan" title="Loop along this sector's mangrove edge, sized to the daily patrol time">Suggest a path</button>
      <button class="btn" data-act="optimize" title="Shortest order over water, with detours round land">Optimise order</button>
      <button class="btn" data-act="snap">Keep on water</button>
      <button class="btn" data-act="reverse">Reverse</button>
      <button class="btn" data-act="save-draft">Save draft</button>
      <button class="btn danger" data-act="clear-route">Clear</button></div>
    ${e.cmp ? `<p class="cmp">${esc(e.cmp)}</p>` : ''}
    ${st ? `<div class="tiles two">${tile((st.length_m / 1000).toFixed(2), 'km', 'loop length')}${tile(st.waypoints, '', `waypoints, ${st.sensitive_legs} slow legs`)}</div>
      ${st.warnings.length || st.land_legs.length ? group('Check before sending', `<ul class="warns list">${st.land_legs.length ? `<li>${st.land_legs.length} leg(s) cross land. Press “Keep on water”, or upload and the control centre will reroute them.</li>` : ''}${st.warnings.map(x => `<li>${esc(x)}</li>`).join('')}</ul>`) : ''}
      ${e.analysis ? analysisBlock(e.analysis) : `<div class="empty">Working out realistic loop times and detection odds…</div>`}
      ${group('Radio along the route', `<div class="list"><div class="cell"><div class="body">Direct to gateway</div><span class="val">${cov.direct || 0} points</span></div><div class="cell"><div class="body">Through a relay boat</div><span class="val">${cov.relay || 0}</span></div><div class="cell"><div class="body">Out of reach (stored and sent later)</div><span class="val">${cov.none || 0}</span></div></div>`)}`
      : `<div class="empty">No waypoints yet. Press “Suggest a path”, or click the map to place them.</div>`}
    ${group('Shape', `<div class="seg"><button data-act="loop" data-v="1" class="${e.loop ? 'on' : ''}">Closed loop</button><button data-act="loop" data-v="0" class="${e.loop ? '' : 'on'}">Out and back</button></div>`)}
    ${w ? group(`Waypoint ${sel + 1}`, `<div class="list"><div class="cell"><div class="body">Position</div><span class="val">${fmt(w.lat, 5)}, ${fmt(w.lon, 5)}</span></div>
      <div class="cell"><div class="row">${FLAGS.map(([f, l, t]) => `<button class="flagbtn${w.flags & f ? ' on' : ''}" data-act="flag" data-f="${f}" title="${esc(t)}">${l}</button>`).join('')}</div></div>
      <div class="cell"><div class="body">Speed cap</div><input type="number" min="0" max="60" value="${w.speed_cms || 0}" data-act="wpnum" data-k="speed_cms" aria-label="Speed cap"><span class="small">cm/s</span></div>
      <div class="cell"><div class="body">Wait here</div><input type="number" min="0" max="3600" value="${w.loiter_s || 0}" data-act="wpnum" data-k="loiter_s" aria-label="Wait time"><span class="small">s</span></div>
      <div class="cell btncell danger" data-act="del-wp">Delete waypoint</div></div>`) : ''}
    ${e.wps.length ? group('Waypoints', `<div class="wplist"><table><thead><tr><th>#</th><th>Position</th><th>Flags</th></tr></thead><tbody>
      ${e.wps.map((w, i) => `<tr data-act="selwp" data-i="${i}" class="${i === sel ? 'sel' : ''}"><td>${i + 1}</td><td class="num">${fmt(w.lat, 5)}, ${fmt(w.lon, 5)}</td><td>${FLAGS.filter(([f]) => w.flags & f).map(([, l]) => l).join(', ')}${w.loiter_s ? ' · ' + w.loiter_s + ' s' : ''}</td></tr>`).join('')}
      </tbody></table></div>`) : ''}
    ${group(`Send to ${esc(b.name)}`, `<div class="row"><button class="btn primary grow" data-act="upload" data-now="1" ${e.wps.length ? '' : 'disabled'}>Upload and switch now</button><button class="btn grow" data-act="upload" data-now="0" ${e.wps.length ? '' : 'disabled'}>Switch at next waypoint</button></div>`,
      {foot: 'Sent over the radio mesh in chunks of 6 waypoints. The boat checks the CRC and keeps its old route until the new one is complete. Any leg over land is rerouted over water first.'})}`;
}

function sectorEditView() {
  const s = S.sec;
  return `${nav('Patrols', 'cancel-sector', `<button class="btn sm primary" data-act="save-sector" ${s.poly.length >= 3 ? '' : 'disabled'}>Save</button>`)}
    <div class="head"><h2 class="t-large">${s.isNew ? 'New sector' : esc(s.name)}</h2><div class="t-sub">Click the map to add corners. Drag a corner to move it, click it to remove it. ${s.poly.length} corners.</div></div>
    ${group(null, `<div class="list"><div class="cell"><div class="body">Name</div><input type="text" id="secname" value="${esc(s.name)}" aria-label="Sector name"></div>
      <div class="cell tap" data-act="set-park"><div class="body">Park point<div class="sub">${s.park ? `${fmt(s.park[0], 5)}, ${fmt(s.park[1], 5)}` : 'Not set'}</div></div><span class="val" style="color:var(--blue)">Pick on map</span></div>
      <div class="cell btncell danger" data-act="clear-sector">Start over</div></div>`, {foot: 'The park point is where the boat waits and charges between tide windows: deeper water or a tidal choke point.'})}`;
}

/* ---------------- area planner */
function drawArea() {
  const a = S.area; if (!a) return;
  if (a.result && a.opt != null) {
    const op = a.result.options[a.opt];
    op.plans.forEach((p, i) => {
      const c = PLAN_COLORS[i % PLAN_COLORS.length];
      L.polygon(p.polygon, {color: c, weight: 1.5, dashArray: '4 5', fillOpacity: .1, interactive: false}).addTo(G.area);
      const pts = p.waypoints.map(w => [w.lat, w.lon]);
      if (pts.length > 1) casing(pts.concat([pts[0]]), c, 3, {to: G.area});
      if (pts.length) L.marker(pts[0], {icon: L.divIcon({html: `<div class="wp-ic" style="background:${c}">${i + 1}</div>`, className: '', iconSize: [20, 20], iconAnchor: [10, 10]})}).bindTooltip(`Path ${i + 1}: start and park`).addTo(G.area);
    });
  }
  if (a.poly.length > 1) L.polygon(a.poly, {color: '#0a84ff', weight: 2.5, fillOpacity: a.result ? .02 : .12, interactive: false}).addTo(G.area);
  if (!a.result) a.poly.forEach((p, i) => {
    const m = L.marker(p, {draggable: true, zIndexOffset: 2000, icon: L.divIcon({html: '<div class="vx-ic"></div>', className: '', iconSize: [14, 14], iconAnchor: [7, 7]})}).addTo(G.area);
    m.on('click', ev => { L.DomEvent.stopPropagation(ev); a.poly.splice(i, 1); soon(); });
    m.on('dragend', () => { const q = m.getLatLng(); a.poly[i] = [+q.lat.toFixed(6), +q.lng.toFixed(6)]; soon(); });
  });
}

function areaView() {
  const a = S.area, st = S.st;
  if (!a.result) return `${nav('Patrols', 'area-cancel')}
    <div class="head"><h2 class="t-large">Plan an area</h2><div class="t-sub">Click round the stretch of mangrove you want watched. Corners can be dragged, or clicked to remove.</div></div>
    ${group(null, `<div class="list"><div class="cell"><div class="body">Corners placed</div><span class="val">${a.poly.length}</span></div>
      <div class="cell btncell danger" data-act="area-clear">Start over</div></div>`)}
    <button class="btn primary lg" data-act="area-suggest" ${a.poly.length >= 3 && !a.busy ? '' : 'disabled'}>${a.busy ? 'Working out paths…' : 'Suggest paths'}</button>
    <div class="gf" style="margin-top:8px">You get two or three options around the number of pods the area needs, each with its own paths, loop times and detection odds.</div>`;
  const r = a.result, op = r.options[a.opt], pn = r.pods_needed;
  const free = r.free_boats.length;
  const lacks = Math.max(0, op.pods - free);
  return `${nav('Patrols', 'area-cancel', '<button class="btn sm" data-act="area-redraw">Redraw</button>')}
    <div class="head"><h2 class="t-large">Suggested paths</h2><div class="t-sub">${r.edge_km} km of mangrove edge inside the area</div></div>
    <div class="tiles">${tile(pn.by_budget, pn.by_budget > 1 ? 'pods' : 'pod', 'recommended')}${tile(`${pn.rule_of_thumb[0]}–${pn.rule_of_thumb[1]}`, '', 'dossier rule of thumb')}${tile(r.edge_km, 'km', 'edge to watch')}</div>
    ${group(`Options ${ESTIMATE}`, `<div class="list">${r.options.map((o, i) => {
      const lm = o.plans.map(p => p.loop_min || 0), p90 = Math.max(...o.plans.map(p => p.loop_p90 || 0));
      return `<div class="cell tap option${i === a.opt ? ' on' : ''}" data-act="area-opt" data-i="${i}"><div class="ic" style="background:${i === a.opt ? '#007aff' : '#8e8e93'}">${o.pods}</div>
        <div class="body"><div class="title">${o.pods} pod${o.pods > 1 ? 's' : ''}${o.recommended ? '<span class="badge info">Recommended</span>' : ''}</div>
        <div class="sub">${pc(o.detection.p_found_24h)} of spills seen within 24 h · typically after ${o.detection.median_hours_to_find ?? '>24'} h · ${pc(o.detection.p_confirmed_24h)} confirmed</div>
        <div class="sub">Loops ${Math.round(Math.min(...lm))} to ${Math.round(Math.max(...lm))} min, up to ${Math.round(p90)} min on a slow day</div></div></div>`; }).join('')}</div>`,
      {foot: 'More pods means shorter loops, so each spot is passed more often and a spill is found and confirmed sooner.'})}
    ${group(`Paths in this option`, `<div class="list">${op.plans.map((p, i) => `<div class="cell"><div class="ic" style="background:${PLAN_COLORS[i % PLAN_COLORS.length]}">${i + 1}</div><div class="body">Path ${i + 1}<div class="sub">${(p.length_m / 1000).toFixed(2)} km · ${Math.round(p.loop_min)} min typical, ${Math.round(p.loop_p90)} min on a slow day</div></div></div>`).join('')}</div>`)}
    ${group('Put it to work', `<div class="list"><div class="cell"><div class="body">Name</div><input type="text" id="areaname" value="${esc(a.name || 'Area')}" aria-label="Area name"></div>
      <div class="cell"><div class="body">Boats without a sector</div><span class="val">${free}</span></div>
      <div class="cell"><div class="body">Add new boats for the rest<div class="sub">${lacks ? `${lacks} more needed for this option` : 'enough free boats'}</div></div><input type="checkbox" class="switch" id="area-add" ${lacks ? 'checked' : ''} ${lacks ? '' : 'disabled'}></div>
      <div class="cell"><div class="body">Upload the routes now</div><input type="checkbox" class="switch" id="area-up" checked></div></div>
      <button class="btn primary lg" style="margin-top:12px" data-act="area-apply">Create ${op.pods} sector${op.pods > 1 ? 's' : ''}</button>`,
      {foot: 'Each path becomes a sector with its own park point (the path\'s first point). Free boats are assigned nearest first. Your existing sectors are kept; edit or reassign them under Patrols.'})}`;
}

/* ------------------------------------------------------------ alerts */
function alertsView() {
  const st = S.st;
  const seg = `<div class="seg" style="margin-bottom:18px">${[['active', 'Active'], ['history', 'History']].map(([k, l]) => `<button data-act="alertv" data-v="${k}" class="${S.alertView === k ? 'on' : ''}">${l}</button>`).join('')}</div>`;
  if (S.alertView === 'history') {
    const items = [
      ...st.alarms.filter(a => a.resolved).map(a => ({t: a.resolved, html: alarmCell(a)})),
      ...st.incidents.filter(i => i.closed).map(i => ({t: i.closed === true ? i.opened : i.closed, html: incCell(i)})),
      ...st.sos.filter(s => s.cleared).map(s => ({t: s.t, html: `<div class="cell"><div class="ic" style="background:#8e8e93">${ICON.sos}</div><div class="body"><div class="title">${esc(boatName(s.boat))} · SOS: ${esc(s.reason)}<span class="badge">cleared</span></div><div class="sub">${hm(s.t)}</div></div></div>`})),
    ].sort((a, b) => b.t - a.t);
    return seg + group('Resolved', `<div class="list">${items.map(x => x.html).join('') || '<div class="empty">Nothing resolved yet.</div>'}</div>`);
  }
  const act = listedAlarms().sort((a, b) => ['critical', 'warning', 'info'].indexOf(a.severity) - ['critical', 'warning', 'info'].indexOf(b.severity) || b.opened - a.opened);
  const sos = st.sos.filter(s => !s.cleared);
  const inc = st.incidents.filter(i => !i.closed).reverse();
  const nothing = !act.length && !sos.length && !inc.length;
  return seg + (nothing ? `<div class="list" style="margin-bottom:22px"><div class="empty"><div class="ic" style="background:#34c759;margin:0 auto 10px;width:44px;height:44px;border-radius:50%">${ICON.check}</div><b style="color:var(--label)">All clear</b><br>No pod faults, no oil. Every boat problem the firmware can report (leaks, capsizes, clogged thrusters, sensor and GPS faults, lost contact, failed uploads) and every oil or algae alert appears here.</div></div>` : '')
    + (sos.length ? group('SOS', `<div class="list">${sos.map(s => `<div class="cell"><div class="ic" style="background:#ff3b30">${ICON.sos}</div><div class="body"><div class="title">${esc(boatName(s.boat))}: ${esc(s.reason)}</div><div class="sub">${hm(s.t)} · ${fmt(s.lat, 5)}, ${fmt(s.lon, 5)} · beacon reports every 10 min</div>
        <div class="row" style="margin-top:6px"><button class="btn sm" data-act="locate" data-lat="${s.lat}" data-lon="${s.lon}">Show on map</button><button class="btn sm" data-act="clear-sos" data-boat="${s.boat}">Clear</button></div></div></div>`).join('')}</div>`) : '')
    + (act.length ? group('Pod health', `<div class="list">${act.map(a => alarmCell(a)).join('')}</div>`,
        {right: act.some(a => !a.acked) ? '<button class="link" data-act="ack-all">Acknowledge all</button>' : '', foot: 'Alarms clear themselves when the boat reports the fault is gone. Acknowledging only marks that someone has seen it.'}) : '')
    + (inc.length ? group('Oil and algae', `<div class="list">${inc.map(incCell).join('')}</div>`) : '')
    + group('Feed for responders', `<div class="list"><div class="cell"><div class="body small">${T.mode === 'remote' ? 'Alerts in the dossier\'s JSON format are at <a href="api/alerts.json">api/alerts.json</a>. Start the server with --webhook URL to push each one to the EAD portal.' : 'On a real server, alerts are also served as JSON at /api/alerts.json and can be pushed to the EAD portal with --webhook.'}</div></div></div>`);
}
function incCell(i) {
  const st = S.st;
  const als = i.alerts.map(k => st.alerts.find(a => a.key === k)).filter(Boolean);
  const last = als[als.length - 1] || {};
  const vb = i.verify_requested ? st.boats.find(b => b.id === i.verify_requested.boat) : null;
  const conf = als.flatMap(a => a.confirmations || []);
  const algae = i.kind === 'algae';
  const c = i.status === 'HIGH_CONFIDENCE' ? 'alarm' : i.status === 'OIL_SUSPECTED' ? 'warn' : 'ok';
  return `<div class="cell"><div class="ic" style="background:${i.closed ? '#8e8e93' : algae ? '#34c759' : '#ff3b30'}">${ICON.drop}</div><div class="body">
    <div class="title">${algae ? 'Algae' : 'Oil'} incident ${i.id}<span class="badge ${i.closed ? '' : c}">${i.closed ? 'closed' : esc(STATUS_TXT[i.status] || i.status)}</span></div>
    <div class="sub">Opened ${hm(i.opened)} · ${als.length} alert${als.length > 1 ? 's' : ''} · ${fmt(last.confidence)}% confidence${i.edge_m ? ` · about ${i.edge_m} m across` : ''}${i.drift_dir != null ? ` · drifting ${i.drift_dir}° at ${i.drift_cms} cm/s` : ''}</div>
    ${vb ? `<div class="sub">${esc(vb.name)} sent to confirm at ${hm(i.verify_requested.t)}, travelling over water</div>` : ''}
    ${conf.length ? `<div class="sub">${conf.map(x => `${esc(boatName(x.boat))}: ${esc(STATUS_TXT[x.status])}`).join(' · ')}</div>` : ''}
    ${i.closed ? '' : `<div class="row" style="margin-top:6px"><button class="btn sm" data-act="locate" data-lat="${i.lat}" data-lon="${i.lon}">Show on map</button>
      <select class="inp" data-inc="${i.id}" style="width:auto;height:28px;font-size:13px" aria-label="Boat to send"><option value="">Nearest boat</option>${st.boats.map(b => `<option value="${b.id}">${esc(b.name)}</option>`).join('')}</select>
      <button class="btn sm" data-act="verify" data-inc="${i.id}">Send to confirm</button><button class="btn sm" data-act="close-inc" data-inc="${i.id}">Close</button></div>`}</div></div>`;
}

/* ------------------------------------------------------------ log */
function logView() {
  const ev = S.st.events.filter(e => S.logFilter === 'all' || (S.logFilter === 'alarms' ? ['alarm', 'sos', 'warn'].includes(e.level) : e.kind === S.logFilter));
  return `<div class="seg" style="margin-bottom:18px">${[['all', 'All'], ['alarms', 'Warnings'], ['route', 'Routes'], ['command', 'Commands'], ['fleet', 'Fleet']].map(([k, l]) => `<button data-act="logf" data-v="${k}" class="${S.logFilter === k ? 'on' : ''}">${l}</button>`).join('')}</div>
    ${group(null, `<ul class="loglist">${ev.map(e => `<li class="${esc(e.level)}"><time>${hm(e.t)}</time><span>${esc(e.text)}</span></li>`).join('') || '<li><span></span><span class="small">Nothing here yet.</span></li>'}</ul>`)}
    ${group('Wind broadcast', `<div class="list"><div class="cell"><div class="body">Wind</div><input type="number" id="wind" step="0.5" min="0" value="${S.st.weather.wind_ms}" aria-label="Wind m/s"><span class="small">m/s</span></div>
      <div class="cell"><div class="body">From</div><input type="number" id="wdir" min="0" max="359" value="${S.st.weather.from_deg}" aria-label="Wind from degrees"><span class="small">°</span></div>
      <div class="cell btncell" data-act="wind">Send to boats</div></div>`, {foot: 'Boats take the wind from the gateway to pick shelter spots. Set it here until the buoy has a weather station.'})}
    ${group('Access token', `<div class="list"><div class="cell"><input type="text" class="wide" id="tok" placeholder="Only if the server sets MS60_TOKEN" value="${esc(store.get('ms60token') || '')}" aria-label="Access token"></div><div class="cell btncell" data-act="tok">Save token</div></div>`)}
    ${group('About', `<div class="list"><div class="cell"><div class="body">Connected to</div><span class="val">${T.mode === 'remote' ? 'control-centre server' : 'backend in this browser (demo)'}</span></div>
      <div class="cell"><div class="body">Fleet</div><span class="val">${S.st.config.sim ? 'simulated' : 'live gateway'}</span></div>
      <a class="cell tap" href="manual.html" style="color:inherit;text-decoration:none"><div class="body">User manual</div><span class="chev">›</span></a>
      <div class="cell tap" data-act="welcome"><div class="body">Show the welcome tour</div><span class="chev">›</span></div></div>`)}`;
}

let renderQ = 0;
function render() {
  if (!S.st) return;
  const v = $('#view'); const sc = v.scrollTop;
  v.innerHTML = S.tab === 'fleet' ? fleetView() : S.tab === 'routes' ? routesView() : S.tab === 'alerts' ? alertsView() : logView();
  v.scrollTop = sc;
  renderTop();
}
function soon() { if (renderQ) return; renderQ = requestAnimationFrame(() => { renderQ = 0; const a = document.activeElement; if (a && a.closest('#view') && ['INPUT', 'SELECT'].includes(a.tagName)) { renderTop(); drawStatic(); drawEdit(); return; } if (S.tab === 'routes' && document.querySelector('#view details[open]')) { renderTop(); drawStatic(); drawEdit(); return; } render(); drawStatic(); drawEdit(); }); }

/* ------------------------------------------------------------ sheets */
function openSheet(kind, data = {}) { S.sheet = {kind, ...data}; renderSheet(); }
function closeSheet() { S.sheet = null; $('#sheet').hidden = true; $('#sheet').innerHTML = ''; }
function renderSheet() {
  const sh = S.sheet, el = $('#sheet'); if (!sh) return closeSheet();
  el.hidden = false;
  if (sh.kind === 'welcome') {
    const f = (bg, ic, t, d) => `<div class="feat"><div class="ic" style="background:${bg}">${ic}</div><div><b>${t}</b><span>${d}</span></div></div>`;
    el.innerHTML = `<div class="scrim" data-act="sheet-close"><div class="sheet welcome" role="dialog" aria-modal="true" aria-label="Welcome">
      <div class="logo">${ICON.boat.replace('<svg', '<svg width="30" height="30"')}</div><h2 class="t-title2">Welcome to Marawah Fleet</h2>
      <p class="small" style="text-align:center;margin:6px 0 4px">One place to watch, steer and plan every MS-60 boat in the reserve.</p>
      ${f('#007aff', ICON.boat, 'Watch the fleet live', 'Every boat on the chart with its battery, mode and radio path. Tap one for telemetry and commands.')}
      ${f('#ff3b30', ICON.warn, 'Act on alarms', 'Oil and algae sightings and any pod fault, from a leak to a clogged thruster, land under Alerts.')}
      ${f('#5856d6', ICON.area, 'Plan by area', 'Outline a stretch of mangrove under Patrols to get suggested paths, the pods it needs, and realistic loop times and detection odds.')}
      ${f('#34c759', ICON.route, 'Boats stay on water', 'Every route and every trip to check a spot is routed over water, never across the islands.')}
      <button class="btn primary lg" style="margin-top:8px" data-act="sheet-close">Get started</button>
      <p style="text-align:center;margin:12px 0 0"><a href="manual.html">Read the manual</a></p></div></div>`;
    return;
  }
  if (sh.kind === 'add-boat') {
    const st = S.st, d = sh;
    const sec = st.sectors.find(s => s.id === d.sector);
    const park = d.park || (sec && sec.park) || null;
    const ok = !!park && d.name.trim() && d.node > 0;
    el.innerHTML = `<div class="scrim" data-act="sheet-close"><div class="sheet" role="dialog" aria-modal="true" aria-label="Add a boat">
      <div class="sh"><button data-act="sheet-close">Cancel</button><h2>Add Boat</h2><button class="done" data-act="add-boat-go" ${ok && !d.busy ? '' : 'disabled'}>${d.busy ? 'Adding…' : 'Add'}</button></div>
      ${group(null, `<div class="list"><div class="cell"><div class="body">Name</div><input type="text" id="nb-name" value="${esc(d.name)}" aria-label="Name"></div>
        <div class="cell"><div class="body">Node id</div><input type="number" id="nb-node" min="1" max="65534" value="${d.node}" aria-label="Node id"></div></div>`,
        {foot: `Before launch, plug into the boat's USB console and type <b>id ${d.node}</b>, then reboot, so it answers to this id. It also needs the fleet's network key.`})}
      ${group('Where it works', `<div class="list"><div class="cell"><div class="body">Sector</div><select class="inp" id="nb-sector" aria-label="Sector"><option value="">None for now</option>${st.sectors.map(s => `<option value="${esc(s.id)}"${s.id === d.sector ? ' selected' : ''}>${esc(s.name)}${s.boat != null ? ` (now ${esc(boatName(s.boat))})` : ''}</option>`).join('')}</select></div>
        <div class="cell tap" data-act="nb-park"><div class="body">Park point<div class="sub">${park ? `${fmt(park[0], 5)}, ${fmt(park[1], 5)}${!d.park && sec ? ' (from the sector)' : ''}` : 'Not set'}</div></div><span class="val" style="color:var(--blue)">Pick on map</span></div>
        <div class="cell"><div class="body">Plan and upload a route now<div class="sub">${d.sector ? 'along the sector\'s mangrove edge' : 'needs a sector'}</div></div><input type="checkbox" class="switch" id="nb-plan" ${d.plan && d.sector ? 'checked' : ''} ${d.sector ? '' : 'disabled'}></div></div>`,
        {foot: 'The park point is where the boat waits and charges: deeper water or a tidal choke point. It must be on water. Taking a sector from another boat leaves that boat without one.'})}
      ${d.err ? `<p class="small" style="color:var(--red);margin:0 4px">${esc(d.err)}</p>` : ''}</div></div>`;
  }
}
$('#sheet').addEventListener('click', async ev => {
  const el = ev.target.closest('[data-act]');
  if (!el) return;
  if (el.dataset.act === 'sheet-close') { if (el.classList.contains('scrim') && ev.target !== el) return; if (S.sheet && S.sheet.kind === 'welcome') store.set('ms60welcome', '1'); closeSheet(); return; }
  const d = S.sheet;
  if (el.dataset.act === 'nb-park') { readSheet(); $('#sheet').hidden = true; pickOnMap('Click the park point, on water', ll => { d.park = ll; S.sheet = d; renderSheet(); }, () => { S.sheet = d; renderSheet(); }); return; }
  if (el.dataset.act === 'add-boat-go') {
    readSheet(); d.busy = true; d.err = null; renderSheet();
    try {
      const sec = S.st.sectors.find(s => s.id === d.sector);
      const b = await T.api('POST', '/api/boats', {id: d.node, name: d.name.trim(), sector: d.sector || null, park: d.park || (sec && sec.park), plan: !!(d.plan && d.sector)});
      closeSheet(); toast(`${b.name} added${d.plan && d.sector ? ': route uploading' : ''}`); await refresh(); selectBoat(b.id);
    } catch (e) { d.busy = false; d.err = e.message; renderSheet(); }
  }
});
$('#sheet').addEventListener('change', () => { if (S.sheet && S.sheet.kind === 'add-boat') { readSheet(); renderSheet(); } });
function readSheet() {
  const d = S.sheet; if (!d || d.kind !== 'add-boat') return;
  const n = $('#nb-name'); if (n) d.name = n.value;
  const id = $('#nb-node'); if (id) d.node = Math.round(+id.value || 0);
  const s = $('#nb-sector'); if (s) d.sector = s.value || null;
  const p = $('#nb-plan'); if (p) d.plan = p.checked;
}
$('#sheet').addEventListener('input', ev => { if (ev.target.id === 'nb-name' || ev.target.id === 'nb-node') { readSheet(); const go = document.querySelector('[data-act=add-boat-go]'); const sec = S.st.sectors.find(s => s.id === S.sheet.sector); if (go) go.disabled = !((S.sheet.park || (sec && sec.park)) && S.sheet.name.trim() && S.sheet.node > 0); } });

/* ------------------------------------------------------------ actions */
async function call(method, path, body, ok) {
  try { const r = await T.api(method, path, body); if (ok) toast(ok); return r; } catch (e) { toast(e.message); throw e; }
}
async function refresh() { S.st = await T.api('GET', '/api/state'); S.clockAt = S.st.now; S.nowAt = performance.now(); if (S.st.sim) S.warp = S.st.sim.warp; else S.warp = 1; soon(); }
async function loadHist(id) { try { S.hist[id] = await T.api('GET', `/api/boats/${id}/history?minutes=360`); } catch { S.hist[id] = []; } soon(); }

function selectBoat(id) {
  S.sel = id; S.confirmRemove = false; if (S.tab !== 'fleet' && !S.edit && !S.area) setTab('fleet');
  loadHist(id); soon();
}

function startEdit(boatId) {
  const b = S.st.boats.find(x => x.id === boatId);
  const d = S.st.drafts[String(boatId)];
  const src = d || b.route || {waypoints: [], park: [], loop: true};
  S.edit = {boat: boatId, wps: src.waypoints.map(w => ({...w})), park: (src.park || []).map(w => ({...w})), loop: src.loop !== false, undo: [], selWp: null, stats: null, cmp: null, analysis: null, asm: {}};
  S.area = null; S.sel = boatId; setTab('routes'); restats(); drawStatic(); drawEdit();
}
function pushUndo() { S.edit.undo.push(JSON.stringify(S.edit.wps)); if (S.edit.undo.length > 60) S.edit.undo.shift(); S.edit.cmp = null; }
let statT, anaT;
function restats() {
  clearTimeout(statT);
  statT = setTimeout(async () => {
    if (!S.edit) return;
    if (!S.edit.wps.length) { S.edit.stats = null; S.edit.analysis = null; soon(); return; }
    try { S.edit.stats = await T.api('POST', '/api/plan/stats', {waypoints: S.edit.wps, loop: S.edit.loop, boat: S.edit.boat}); } catch (e) { toast(e.message); }
    soon(); reanalyse(400);
  }, 150);
}
function reanalyse(delay = 0) {
  clearTimeout(anaT);
  anaT = setTimeout(async () => {
    const e = S.edit; if (!e || e.wps.length < 2) return;
    try { e.analysis = await T.api('POST', '/api/analyse/route', {waypoints: e.wps, loop: e.loop, assumptions: e.asm}); } catch (err) { e.analysis = null; }
    soon();
  }, delay);
}
function drawEdit() {
  G.edit.clearLayers();
  if (S.edit) {
    const e = S.edit, b = S.st.boats.find(x => x.id === e.boat); if (!b) return;
    const pts = e.wps.map(w => [w.lat, w.lon]);
    if (pts.length > 1) casing(e.loop ? pts.concat([pts[0]]) : pts, b.color, 3, {to: G.edit});
    const bad = new Set((e.stats && e.stats.land_legs) || []);
    for (const i of bad) { const a = pts[i], c = pts[(i + 1) % pts.length]; if (a && c) L.polyline([a, c], {color: '#ff3b30', weight: 5, opacity: .9}).bindTooltip('Crosses land').addTo(G.edit); }
    e.wps.forEach((w, i) => {
      const m = L.marker([w.lat, w.lon], {draggable: true, zIndexOffset: 2000, icon: L.divIcon({html: `<div class="wp-ic${i === e.selWp ? ' sel' : ''}${w.flags & 1 ? ' f1' : ''}" style="background:${esc(b.color)}">${i + 1}</div>`, className: '', iconSize: [20, 20], iconAnchor: [10, 10]})}).addTo(G.edit);
      m.on('click', ev => { L.DomEvent.stopPropagation(ev); e.selWp = i; soon(); });
      m.on('dragstart', () => pushUndo());
      m.on('dragend', () => { const p = m.getLatLng(); w.lat = +p.lat.toFixed(7); w.lon = +p.lng.toFixed(7); e.selWp = i; restats(); soon(); });
    });
  }
  if (S.sec) {
    const s = S.sec;
    if (s.poly.length > 1) L.polygon(s.poly, {color: '#0a84ff', weight: 2, fillOpacity: .1}).addTo(G.edit);
    s.poly.forEach((p, i) => {
      const m = L.marker(p, {draggable: true, zIndexOffset: 2000, icon: L.divIcon({html: '<div class="vx-ic"></div>', className: '', iconSize: [14, 14], iconAnchor: [7, 7]})}).addTo(G.edit);
      m.on('click', ev => { L.DomEvent.stopPropagation(ev); s.poly.splice(i, 1); soon(); });
      m.on('dragend', () => { const q = m.getLatLng(); s.poly[i] = [+q.lat.toFixed(6), +q.lng.toFixed(6)]; soon(); });
    });
    if (s.park) L.circleMarker(s.park, {radius: 6, color: '#fff', weight: 3, fillColor: '#0a84ff', fillOpacity: 1}).addTo(G.edit);
  }
}

function pickOnMap(text, fn, cancel) { S.pick = fn; S.pickCancel = cancel || null; const h = $('#pickhint'); h.querySelector('span').textContent = text; h.hidden = false; }
function endPick(cancelled) { const c = S.pickCancel; S.pick = null; S.pickCancel = null; $('#pickhint').hidden = true; if (cancelled && c) c(); }
document.addEventListener('keydown', e => { if (e.key === 'Escape') { if (S.pick) endPick(true); else if (S.sheet) { if (S.sheet.kind === 'welcome') store.set('ms60welcome', '1'); closeSheet(); } } });
$('#pickcancel').addEventListener('click', () => endPick(true));

map.on('click', ev => {
  const ll = [+ev.latlng.lat.toFixed(7), +ev.latlng.lng.toFixed(7)];
  if (S.pick) { const f = S.pick; endPick(); f(ll); return; }
  if (S.area && !S.area.result && S.tab === 'routes') { S.area.poly.push([+ll[0].toFixed(6), +ll[1].toFixed(6)]); soon(); return; }
  if (S.edit && S.tab === 'routes') {
    pushUndo();
    const at = S.edit.selWp == null ? S.edit.wps.length : S.edit.selWp + 1;
    S.edit.wps.splice(at, 0, {lat: ll[0], lon: ll[1], speed_cms: 0, flags: 0, loiter_s: 0});
    S.edit.selWp = at; restats(); soon(); return;
  }
  if (S.sec && S.tab === 'routes') { S.sec.poly.push([+ll[0].toFixed(6), +ll[1].toFixed(6)]); soon(); }
});

async function act(el, ev) {
  const a = el.dataset.act, e = S.edit;
  switch (a) {
    case 'back': S.sel = null; S.confirmRemove = false; soon(); break;
    case 'hide-hint': store.set(el.dataset.k, '1'); soon(); break;
    case 'welcome': openSheet('welcome'); break;
    case 'add-boat': {
      const next = Math.max(0, ...S.st.boats.map(b => b.id)) + 1;
      const freeSec = S.st.sectors.find(s => s.boat == null);
      openSheet('add-boat', {name: `Qurm ${String(next).padStart(2, '0')}`, node: next, sector: freeSec ? freeSec.id : null, park: null, plan: true});
      break;
    }
    case 'save-boat': await call('PUT', `/api/boats/${S.sel}`, {name: $('#bname').value.trim() || undefined, sector: $('#bsector').value || null}, 'Saved'); refresh(); break;
    case 'remove-boat':
      if (!S.confirmRemove) { S.confirmRemove = true; soon(); setTimeout(() => { S.confirmRemove = false; soon(); }, 5000); break; }
      { const id = S.sel; await call('DELETE', `/api/boats/${id}`, {}, 'Removed from the fleet'); S.sel = null; S.confirmRemove = false; refresh(); }
      break;
    case 'follow': { const b = S.st.boats.find(x => x.id === S.sel); if (b && b.lat != null) map.setView(predict(b), 16); break; }
    case 'goto': pickOnMap('Click the spot to check', async ll => { await call('POST', `/api/boats/${S.sel}/command`, {cmd: 'gotoverify', lat: ll[0], lon: ll[1], param: 0}, 'Sent: it will go over water, take a reading and come back'); refresh(); }); break;
    case 'budget': await call('POST', `/api/boats/${S.sel}/command`, {cmd: 'setpatrolbudget', param: +$('#budget').value || 0}, 'Patrol time sent'); break;
    case 'edit-route': startEdit(+(el.dataset.boat || S.sel)); break;
    case 'close-edit': S.edit = null; soon(); break;
    case 'undo': if (e.undo.length) { e.wps = JSON.parse(e.undo.pop()); e.selWp = null; restats(); soon(); } break;
    case 'selwp': e.selWp = +el.dataset.i; map.panTo([e.wps[e.selWp].lat, e.wps[e.selWp].lon]); soon(); break;
    case 'flag': pushUndo(); e.wps[e.selWp].flags ^= +el.dataset.f; restats(); soon(); break;
    case 'del-wp': pushUndo(); e.wps.splice(e.selWp, 1); e.selWp = null; restats(); soon(); break;
    case 'reverse': pushUndo(); e.wps.reverse(); restats(); soon(); break;
    case 'clear-route': pushUndo(); e.wps = []; e.selWp = null; restats(); soon(); break;
    case 'loop': e.loop = el.dataset.v === '1'; restats(); soon(); break;
    case 'reanalyse': e.asm = readAssumptions(); e.analysis = null; render(); reanalyse(); break;
    case 'auto-plan': {
      const b = S.st.boats.find(x => x.id === e.boat);
      if (!b.sector) { toast('Give this boat a sector first (Fleet › boat › Boat settings)'); break; }
      toast('Planning along the mangrove edge…');
      const r = await call('POST', '/api/plan/sector', {sector: b.sector, boat: b.id});
      pushUndo(); e.wps = r.waypoints; e.stats = r.stats; e.selWp = null; e.loop = true; e.analysis = null;
      e.cmp = `Suggested ${r.waypoints.length} waypoints along the ${r.stats.source}, ${(r.stats.length_m / 1000).toFixed(2)} km, all on water.`;
      const s = S.st.sectors.find(x => x.id === b.sector); if (s && s.park) e.park = [{lat: s.park[0], lon: s.park[1], flags: 4, speed_cms: 0, loiter_s: 0}];
      soon(); reanalyse(); break;
    }
    case 'optimize': {
      if (e.wps.length < 3) { toast('Add at least 3 waypoints'); break; }
      toast('Optimising…');
      const r = await call('POST', '/api/plan/optimize', {waypoints: e.wps, loop: e.loop, boat: e.boat, fix_first: true});
      pushUndo(); e.wps = r.waypoints; e.stats = r.stats; e.selWp = null;
      const d = r.before.length_m - r.stats.length_m;
      e.cmp = d > 1 ? `${(d / 1000).toFixed(2)} km shorter, about ${fmt(r.before.time_min - r.stats.time_min)} min faster a loop.` : `Already the shortest order${r.stats.land_legs.length ? '' : ', and all legs are on water'}.`;
      soon(); reanalyse(); break;
    }
    case 'snap': { const r = await call('POST', '/api/plan/snap', {waypoints: e.wps, loop: e.loop, boat: e.boat}); pushUndo(); e.wps = r.waypoints; e.stats = r.stats; e.cmp = 'Waypoints moved off land, with detours round the banks.'; soon(); reanalyse(); break; }
    case 'save-draft': await call('PUT', `/api/boats/${e.boat}/draft`, {waypoints: e.wps, park: e.park, loop: e.loop}, 'Draft saved'); refresh(); break;
    case 'upload': {
      const r = await call('POST', `/api/boats/${e.boat}/route`, {waypoints: e.wps, park: e.park, loop: e.loop, activate_now: el.dataset.now === '1'});
      toast(`Route v${r.version} is uploading over the mesh`); S.edit = null; refresh(); break;
    }
    case 'plan-all': toast('Planning every sector…'); await call('POST', '/api/plan/fleet', {upload: false}, 'Drafts ready: open a boat to review'); refresh(); break;
    case 'upload-all': toast('Planning and uploading…'); await call('POST', '/api/plan/fleet', {upload: true, activate_now: false}, 'Routes uploading; boats switch at their next waypoint'); refresh(); break;
    case 'edit-sector': { const s = S.st.sectors.find(x => x.id === el.dataset.sec); S.sec = {id: s.id, name: s.name, poly: s.polygon.map(p => [...p]), park: s.park, boat: s.boat}; soon(); break; }
    case 'new-sector': S.sec = {id: 'sector-' + Math.random().toString(36).slice(2, 7), name: 'New sector', poly: [], park: null, boat: null, isNew: true}; soon(); break;
    case 'cancel-sector': S.sec = null; soon(); break;
    case 'clear-sector': S.sec.poly = []; soon(); break;
    case 'set-park': { const nm = $('#secname'); if (nm) S.sec.name = nm.value; pickOnMap('Click the park point, on water', ll => { S.sec.park = ll; soon(); }); break; }
    case 'save-sector': { const s = S.sec; s.name = ($('#secname') && $('#secname').value) || s.name; await call('PUT', `/api/sectors/${encodeURIComponent(s.id)}`, {name: s.name, polygon: s.poly, park: s.park, boat: s.boat}, 'Sector saved'); S.sec = null; refresh(); break; }
    case 'partition': { const r = await call('POST', '/api/plan/partition', {n: +$('#nsec').value || 3}); S.partition = r; soon(); break; }
    case 'cancel-partition': S.partition = null; soon(); break;
    case 'apply-partition': {
      const boats = S.st.boats.filter(b => b.lat != null), used = new Set();
      const secs = S.partition.map((p, i) => {
        let best = null, bd = 1e18;
        for (const b of boats) { if (used.has(b.id)) continue; const d = (b.lat - p.center[0]) ** 2 + (b.lon - p.center[1]) ** 2; if (d < bd) { bd = d; best = b; } }
        if (best) used.add(best.id);
        return {id: 'sector-' + (i + 1), name: 'Sector ' + (i + 1), polygon: p.polygon, boat: best ? best.id : null, park: null};
      });
      await call('PUT', '/api/sectors', {sectors: secs}, 'Sectors applied. Re-plan the routes to match.'); S.partition = null; refresh(); break;
    }
    case 'range': await call('PUT', '/api/config', {radio_range_m: +$('#range').value}, 'Range updated'); refresh(); break;
    case 'area-start': S.edit = null; S.sec = null; S.partition = null; S.area = {poly: [], result: null, opt: null, name: 'Area'}; soon(); break;
    case 'area-cancel': S.area = null; soon(); break;
    case 'area-clear': S.area.poly = []; soon(); break;
    case 'area-redraw': S.area.result = null; S.area.opt = null; soon(); break;
    case 'area-suggest': {
      const A = S.area; A.busy = true; render();
      try {
        const r = await call('POST', '/api/plan/area', {polygon: A.poly});
        if (!r.options.length) { toast('No usable water edge in that area'); }
        else { A.result = r; A.opt = Math.max(0, r.options.findIndex(o => o.recommended)); }
      } catch {}
      A.busy = false; soon(); break;
    }
    case 'area-opt': S.area.opt = +el.dataset.i; soon(); break;
    case 'area-apply': {
      const A = S.area, op = A.result.options[A.opt];
      const name = ($('#areaname') && $('#areaname').value.trim()) || 'Area';
      const r = await call('POST', '/api/plan/apply-area', {name, plans: op.plans, add_boats: !!($('#area-add') && $('#area-add').checked), upload: $('#area-up').checked, activate_now: true});
      const n = r.made.filter(m => m.boat != null).length;
      toast(`${r.made.length} sector${r.made.length > 1 ? 's' : ''} created, ${n} with a boat`); S.area = null; refresh(); break;
    }
    case 'verify': { const sel = document.querySelector(`select[data-inc="${el.dataset.inc}"]`); await call('POST', `/api/incidents/${el.dataset.inc}/verify`, sel && sel.value ? {boat: +sel.value} : {}, 'Boat sent to confirm, over water'); refresh(); break; }
    case 'close-inc': await call('POST', `/api/incidents/${el.dataset.inc}/close`, {}, 'Incident closed'); refresh(); break;
    case 'ack': await call('POST', `/api/alarms/${el.dataset.id}/ack`, {}, 'Acknowledged'); refresh(); break;
    case 'ack-all': await call('POST', '/api/alarms/ack-all', {include_active: true}, 'All acknowledged'); refresh(); break;
    case 'clear-sos': await call('POST', `/api/sos/${el.dataset.boat}/clear`, {}, 'SOS cleared'); refresh(); break;
    case 'locate': map.setView([+el.dataset.lat, +el.dataset.lon], 17); break;
    case 'alertv': S.alertView = el.dataset.v; soon(); break;
    case 'logf': S.logFilter = el.dataset.v; soon(); break;
    case 'tok': store.set('ms60token', $('#tok').value.trim()); toast('Token saved'); break;
    case 'wind': await call('PUT', '/api/weather', {wind_ms: +$('#wind').value, from_deg: +$('#wdir').value}, 'Wind broadcast queued'); refresh(); break;
  }
}

$('#view').addEventListener('click', async ev => {
  const el = ev.target.closest('[data-act],[data-cmd],[data-boat]'); if (!el || el.tagName === 'SELECT' || el.tagName === 'INPUT') return;
  if (el.dataset.cmd) { await call('POST', `/api/boats/${S.sel}/command`, {cmd: el.dataset.cmd}, 'Command queued for the gateway').catch(() => {}); return refresh(); }
  if (!el.dataset.act && el.dataset.boat) return selectBoat(+el.dataset.boat);
  try { await act(el, ev); } catch (e) { /* toast already shown */ }
});
$('#view').addEventListener('change', async ev => {
  const el = ev.target;
  if (el.dataset.act === 'assign') { await call('PUT', `/api/sectors/${encodeURIComponent(el.dataset.sec)}`, {boat: el.value === '' ? null : +el.value}, 'Sector assigned').catch(() => {}); refresh(); }
  if (el.dataset.act === 'wpnum' && S.edit && S.edit.selWp != null) { pushUndo(); S.edit.wps[S.edit.selWp][el.dataset.k] = Math.max(0, Math.round(+el.value || 0)); restats(); }
});
$('#sosbar').addEventListener('click', async ev => {
  const el = ev.target.closest('button'); if (!el) return;
  try { await act(el, ev); } catch {}
});
document.querySelectorAll('#tabs button').forEach(b => b.addEventListener('click', () => setTab(b.dataset.tab)));
$('#warp').addEventListener('change', async ev => { const r = await call('PUT', '/api/sim/warp', {warp: +ev.target.value}); S.warp = r.warp; });
$('#scenario').addEventListener('change', async ev => {
  const kind = ev.target.value; ev.target.value = ''; if (!kind) return;
  const body = {kind};
  if (!['oil', 'algae'].includes(kind)) { if (S.sel == null) { toast('Select a boat first (tap it on the map)'); return; } body.boat = S.sel; }
  else if (S.sel != null) body.boat = S.sel;
  await call('POST', '/api/sim/scenario', body, kind === 'oil' ? 'Oil patch placed ahead of a patrolling boat' : 'Test event injected').catch(() => {});
  refresh();
});

/* ------------------------------------------------------------ live events */
function upsert(arr, d, key) { const i = arr.findIndex(x => x[key] === d[key]); if (i >= 0) arr[i] = d; else arr.push(d); return i < 0; }
function onEvent(m) {
  const st = S.st; if (!st) return;
  const d = m.data;
  switch (m.type) {
    case 'boat': upsert(st.boats, d, 'id');
      if (S.hist[d.id] && d.status) { const h = S.hist[d.id]; const s = d.status; if (!h.length || h[h.length - 1].t !== d.last_seen) h.push({t: d.last_seen, soc: s.soc, speed: s.speed, depth_cm: s.depth_cm}); }
      break;
    case 'removed': st.boats = st.boats.filter(b => b.id !== d.id); if (S.sel === d.id) S.sel = null; if (S.edit && S.edit.boat === d.id) S.edit = null; break;
    case 'alert': upsert(st.alerts, d, 'key'); break;
    case 'alarm': { const isNew = upsert(st.alarms, d, 'id'); if (isNew && d.severity === 'critical') toast(`${boatName(d.boat)}: ${d.title}`); break; }
    case 'incident': if (upsert(st.incidents, d, 'id') && d.kind === 'oil') toast('New oil incident: see Alerts'); break;
    case 'sos': upsert(st.sos, d, 'boat'); break;
    case 'log': st.events.unshift(d); st.events.length = Math.min(st.events.length, 200); break;
    case 'command': { const i = st.commands.findIndex(c => c.boat === d.boat && c.cmd_id === d.cmd_id); if (i >= 0) st.commands[i] = d; else st.commands.unshift(d); break; }
    case 'sectors': st.sectors = d; break;
    case 'clock': S.clockAt = d.now; S.nowAt = performance.now(); if (d.warp != null) S.warp = d.warp; if (d.sim) st.sim = d.sim; tickClock(); return;
  }
  soon();
}

/* ------------------------------------------------------------ start */
(async () => {
  try {
    try { T = await remoteTransport(); } catch { T = await demoTransport(); }
    S.st = T.first; S.st.alarms = S.st.alarms || []; S.clockAt = S.st.now; S.nowAt = performance.now();
    S.warp = S.st.sim ? S.st.sim.warp : 1;
    if (S.st.config.sim) { $('#simbar').hidden = false; $('#warp').value = String(S.warp); if (!$('#warp').value) $('#warp').value = '30'; }
    if (T.mode === 'remote') {
      $('#basemap [data-base=live]').hidden = false;
      let fails = 0; esri.on('tileerror', () => { if (++fails === 6 && S.base === 'live') { setBase('sat'); toast('Live imagery unreachable: showing the bundled satellite scene'); } });
    }
    setBase(store.get('ms60base') || 'chart');
    T.listen(onEvent);
    setInterval(drawBoats, 1000);
    setInterval(tickClock, 1000);
    setInterval(() => { refresh().catch(() => {}); }, 15000);
    $('#boot').remove();
    map.invalidateSize(); map.fitBounds([[24.262, 53.20], [24.322, 53.36]]);
    render(); drawStatic(); tickClock();
    if (!store.get('ms60welcome')) openSheet('welcome');
  } catch (e) {
    boot('Could not start', 100, String(e && e.message || e) + '. To run the console without the browser demo: cd backend, pip install -r requirements.txt, python app.py --sim, then open http://localhost:8060.');
  }
})();
}
