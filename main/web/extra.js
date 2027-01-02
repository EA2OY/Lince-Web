/* SPDX-License-Identifier: GPL-3.0-only — Lo añadido a la página principal: la placa, memorias de la radio, log, avisos, perfiles e inglés */
'use strict';
(() => {
const el = h => { const d = document.createElement('div'); d.innerHTML = h; return d.firstElementChild; };
const baja = (nombre, texto, tipo) => { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([texto], { type: tipo || 'text/plain' })); a.download = nombre; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 3000); };
const hoy = () => new Date().toISOString().slice(0, 10);
const guarda = (k, v) => localStorage.setItem(k, JSON.stringify(v));
const saca = (k, d) => { try { return JSON.parse(localStorage.getItem(k)) ?? d; } catch (e) { return d; } };
const T = window.LINCE_EN || {}, EN = localStorage.getItem('lince_lang') === 'en';
const tr = s => EN ? (T[s] || s) : s;

/* ---------- pestaña nueva ---------- */
const nav = document.querySelector('.navtabs'), pill = nav.querySelector('.tx-lock-pill');
nav.insertBefore(el(`<button onclick="switchTab('panePlaca',this);xPlaca()">Placa y memorias</button>`), pill);
nav.insertBefore(el(`<button onclick="location.href='/panel'">Pantalla 7300</button>`), nav.firstElementChild.nextSibling);
nav.insertBefore(el(`<button onclick="xIdioma()" title="Español / English">${EN ? 'ES' : 'EN'}</button>`), pill);
document.querySelector('main.workspace').append(el(`<section id="panePlaca" class="tab-pane"><div class="split-eq">
<div style="display:flex;flex-direction:column;gap:10px">
 <div class="panel"><div class="panel-hdr"><span class="panel-title">Actualizar LINCE Web</span><span id="xVer" class="mono" style="font-size:11px"></span></div>
  <div class="cfg-row"><input type="file" id="xOtaF" accept=".bin"><button class="sm primary" onclick="xOta()">Actualizar por WiFi</button></div>
  <progress id="xOtaP" max="100" value="0" style="width:100%;display:none"></progress>
  <div style="font-size:11px;color:var(--tx-dim)">Si la versión nueva no arranca bien, la placa vuelve sola a la anterior.</div></div>
 <div class="panel"><div class="panel-hdr"><span class="panel-title">Copia de los ajustes</span></div>
  <div class="cfg-row"><button class="sm ok-b" onclick="xCopia()">Guardar copia</button><label class="btn-like sm">Cargar copia <input type="file" accept=".json" style="display:none" onchange="xRepone(this)"></label></div>
  <div style="font-size:11px;color:var(--tx-dim)">No lleva claves ni redes WiFi.</div></div>
 <div class="panel"><div class="panel-hdr"><span class="panel-title">Aparatos USB</span><button class="sm" onclick="xUsb()">Mirar otra vez</button></div><div id="xUsbO" style="font-size:12px"></div></div>
 <div class="panel"><div class="panel-hdr"><span class="panel-title">Registro de la placa</span><span><button class="sm" onclick="xLog()">Leer</button> <button class="sm" onclick="xLogB()">Descargar</button></span></div>
  <div id="xLogR" style="font-size:12px"></div><pre id="xLogO" class="mono" style="max-height:300px;overflow:auto;font-size:11px;white-space:pre-wrap"></pre></div>
</div>
<div style="display:flex;flex-direction:column;gap:10px">
 <div class="panel"><div class="panel-hdr"><span class="panel-title">Memorias de la radio (1 a 99)</span><span id="xMemN" class="mono" style="font-size:11px"></span></div>
  <div class="cfg-row"><button class="sm primary" onclick="xMemLee()">Leer de la radio</button><button class="sm" onclick="xMemCsv()">Guardar en archivo</button><label class="btn-like sm">Cargar archivo <input type="file" accept=".csv" style="display:none" onchange="xMemSube(this)"></label><button class="sm" onclick="xMemEd(0)">Nueva</button></div>
  <div class="table-box" style="max-height:420px"><table><thead><tr><th>Canal</th><th>Nombre</th><th>MHz</th><th>Modo</th><th></th></tr></thead><tbody id="xMemT"></tbody></table></div></div>
 <div class="panel"><div class="panel-hdr"><span class="panel-title">Perfiles de la radio</span><button class="sm" onclick="xPerfN()">Guardar el actual</button></div><div id="xPerf"></div>
  <div style="font-size:11px;color:var(--tx-dim)">Guarda frecuencia, modo, filtro, ganancias y reductores. La potencia, no.</div></div>
 <div class="panel"><div class="panel-hdr"><span class="panel-title">Avisos del DX Cluster</span></div>
  <div class="cfg-row"><label><input type="checkbox" id="xAvS"> Con sonido</label><label><input type="checkbox" id="xAvN"> Estaciones que no están en mi log</label></div>
  <div class="cfg-row"><span>Indicativos o prefijos:</span><input id="xAvL" class="mono" placeholder="3Y, VP8, K1ABC" style="flex:1"></div>
  <div class="cfg-row"><span>Bandas:</span><input id="xAvB" class="mono" placeholder="20m, 10m" style="flex:1"></div><div id="xAvO" style="font-size:12px"></div></div>
</div></div></section>`));
document.querySelector('#paneSd .split-2')?.after(el(`<div class="panel" style="margin-top:10px"><div class="panel-hdr"><span class="panel-title">Repasar el cuaderno y concursos</span></div>
<div class="cfg-row"><input id="xLgQ" placeholder="Indicativo, locator o nota" style="width:170px"><input id="xLgD" type="date"><input id="xLgH" type="date"><input id="xLgB" placeholder="Banda" style="width:70px"><input id="xLgM" placeholder="Modo" style="width:70px"><button class="sm primary" onclick="xLogBusca()">Buscar</button><button class="sm" onclick="xLogDup()">Repetidos</button></div>
<div class="cfg-row"><button class="sm" onclick="xLogAdi()">Guardar ADIF</button><button class="sm" onclick="xLogCsv()">Guardar CSV</button><span>Concurso:</span><input id="xCbN" class="mono" placeholder="CQ-WPX-SSB" style="width:120px"><span>Serie:</span><input id="xCbS" type="number" min="1" value="1" style="width:70px"><button class="sm" onclick="xCabrillo()">Guardar Cabrillo</button></div>
<div style="font-size:11px;color:var(--tx-dim)">Carga antes el cuaderno. Los cambios van al archivo que guardes, no a la SD de la radio.</div>
<div class="table-box" style="max-height:340px"><table><thead><tr><th>Fecha</th><th>Hora</th><th>Indicativo</th><th>Banda</th><th>Modo</th><th>RST</th><th>Nota</th><th></th></tr></thead><tbody id="xLgT"></tbody></table></div><div id="xLgN" style="font-size:12px"></div></div>`));

/* ---------- placa ---------- */
window.xPlaca = () => { xUsb(); pintaMem(); pintaPerf(); };
window.xIdioma = () => { localStorage.setItem('lince_lang', EN ? 'es' : 'en'); location.reload(); };
window.xOta = () => {
  const f = $('xOtaF').files[0]; if (!f) return toast('Elige el archivo .bin');
  if (!confirm(`¿Poner ${f.name} en la placa? Se reinicia al acabar.`)) return;
  const x = new XMLHttpRequest(), p = $('xOtaP'); p.style.display = 'block'; p.value = 0;
  x.open('POST', '/api/ota'); if (authToken) x.setRequestHeader('X-Lince-Token', authToken); x.setRequestHeader('Content-Type', 'application/octet-stream');
  x.upload.onprogress = e => { p.value = e.loaded / e.total * 100; };
  const fin = m => { p.style.display = 'none'; toast(m); };
  x.onload = () => { let j = {}; try { j = JSON.parse(x.responseText); } catch (e) {} if (x.status === 401) { fin('Inicia sesión antes'); return handleAuthClick(); } if (j.ok) { fin('Puesta. La placa se reinicia…'); setTimeout(() => location.reload(), 15000); } else fin('No se ha puesto: ' + (j.err || 'error')); };
  x.onerror = () => fin('No se ha puesto: se ha cortado o la placa lo ha rechazado'); x.send(f);
};
window.xCopia = async () => { const j = await apiGet('/api/backup'); if (!j || j.ok === false) return toast('Inicia sesión antes'); baja(`lince-web-ajustes-${hoy()}.json`, JSON.stringify({ placa: j, navegador: { perfiles: saca('x_perf', []), avisos: saca('x_av', {}) } }, null, 1), 'application/json'); };
window.xRepone = async i => {
  const f = i.files[0]; i.value = ''; if (!f) return; let j; try { j = JSON.parse(await f.text()); } catch (e) { return toast('Ese archivo no es una copia'); }
  if (!j.placa || !confirm('¿Cambiar los ajustes de la placa por los del archivo? Se reinicia al acabar.')) return;
  const r = await apiPost('/api/restore', j.placa, true); if (!r.ok) return toast('No se ha cargado: ' + (r.err || 'error'));
  if (j.navegador) { guarda('x_perf', j.navegador.perfiles || []); guarda('x_av', j.navegador.avisos || {}); } toast('Cargada. La placa se reinicia…'); setTimeout(() => location.reload(), 9000);
};
const CLASE = { 1: 'audio', 2: 'serie', 3: 'teclado o ratón', 8: 'disco', 9: 'hub', 10: 'serie', 14: 'vídeo', 224: 'inalámbrico', 255: 'propio del fabricante' };
window.xUsb = async () => {
  const r = await fetch('/api/usb', { headers: authToken ? { 'X-Lince-Token': authToken } : {} }).catch(() => null), j = r && r.ok ? await r.json().catch(() => null) : null, d = j && j.dev; if (!d) { $('xUsbO').textContent = 'Inicia sesión para verlo.'; return; }
  const h = n => (+n || 0).toString(16).padStart(4, '0').toUpperCase();
  $('xUsbO').innerHTML = d.length ? d.map(x => `<div style="margin:5px 0 5px ${(+x.depth || 0) * 16}px"><b class="mono">${h(x.vid)}:${h(x.pid)}</b> ${x.hub ? `hub de ${+x.nports || '?'} bocas` : ''} · ${+x.ma || 0} mA${x.self ? ' · con su fuente' : ''}<br>${(x.intf || []).map(k => `<span class="tag ${k.drv ? 'ok' : ''}">${esc(CLASE[k.class] || 'clase ' + k.class)}: ${esc(k.drv || 'sin controlador')}</span>`).join(' ')}</div>`).join('') : 'No hay nada conectado.';
};
let reg = ''; window.xLog = async () => { const j = await apiGet('/api/sys/log'); if (!j || j.ok === false) return toast('Inicia sesión antes'); reg = (j.prev ? '--- ' + 'Antes del último reinicio' + ' ---\n' + j.prev + '\n--- ' + 'Ahora' + ' ---\n' : '') + String(j.now || ''); $('xVer').textContent = (j.version || '') + ' · ' + (j.built || ''); $('xLogR').textContent = Object.entries(j).filter(([k, v]) => !['ok', 'now', 'prev', 'ota'].includes(k) && typeof v !== 'object').map(([k, v]) => k + ': ' + v).join(' · '); const o = $('xLogO'); o.textContent = reg; o.scrollTop = o.scrollHeight; };
window.xLogB = async () => { await xLog(); if (reg) baja(`lince-web-registro-${hoy()}.txt`, $('xLogR').textContent + '\n\n' + reg); };

/* ---------- memorias de la radio: 39 octetos, los mismos de memorias/memorias_cb.py ---------- */
const MOD = ['LSB', 'USB', 'AM', 'CW', 'RTTY', 'FM', '', 'CW-R', 'RTTY-R']; let mem = {};
const bcdF = h => +[8, 6, 4, 2, 0].map(i => h.substr(i, 2)).join('');
const fBcd = f => { const s = String(Math.round(f)).padStart(10, '0'); return [8, 6, 4, 2, 0].map(i => s.substr(i, 2)).join(''); };
const abreMem = x => x.length < 78 ? null : { sel: parseInt(x.slice(0, 2), 16), freq: bcdF(x.slice(2, 12)), mode: parseInt(x.slice(12, 14), 16), filt: parseInt(x.slice(14, 16), 16), dt: parseInt(x.slice(16, 18), 16), resto: x, name: x.slice(58, 78).match(/../g).map(c => String.fromCharCode(parseInt(c, 16))).join('').trim() };
const hx = n => n.toString(16).padStart(2, '0');
function haceMem(m) { /* de una que ya había se conserva lo que aquí no se toca: marca, tonos y el segundo VFO */
  const b = m.resto || '00' + fBcd(m.freq) + hx(m.mode) + '0100' + '000885000885' + fBcd(m.freq) + hx(m.mode) + '0100' + '000885000885' + '20'.repeat(10);
  const nom = m.name.normalize('NFD').replace(/[^\x20-\x7e]/g, '').slice(0, 10).padEnd(10, ' '), v = fBcd(m.freq) + hx(m.mode) + hx(m.filt || 1) + hx(m.dt || 0);
  return b.slice(0, 2) + v + b.slice(18, 58) + [...nom].map(c => hx(c.charCodeAt(0))).join('');
}
const modo = m => (MOD[m.mode] || '?') + (m.dt >> 4 ? '-D' : '');
function pintaMem() { const k = Object.keys(mem).map(Number).sort((a, b) => a - b); $('xMemN').textContent = k.length ? k.length + ' usadas' : ''; $('xMemT').innerHTML = k.length ? k.map(c => { const m = mem[c]; return `<tr><td>${c}</td><td>${esc(m.name)}</td><td class="mono">${(m.freq / 1e6).toFixed(5)}</td><td>${modo(m)} F${+m.filt}</td><td><button class="sm" onclick="xMemVa(${c})">Ir</button> <button class="sm" onclick="xMemEd(${c})">Cambiar</button> <button class="sm" onclick="xMemX(${c})">Borrar</button></td></tr>`; }).join('') : '<tr><td colspan="5">Pulsa «Leer de la radio».</td></tr>'; }
let leyendo = false; window.xMemLee = async () => {
  if (leyendo) { leyendo = false; return; } leyendo = true; const nuevas = {}; let malas = 0;
  for (let c = 1; c <= 99 && leyendo; c++) { $('xMemN').textContent = `Leyendo ${c} de 99…`; const j = await apiGet('/api/radio/mem?ch=' + c); if (!j || !j.ok) { if (++malas > 4) break; continue; } const m = abreMem(j.hex); if (m) nuevas[c] = m; }
  leyendo = false; if (malas > 4) toast('La radio no contesta'); else { mem = nuevas; if (malas) toast(malas + ' sin leer'); } pintaMem(); };
window.xMemVa = async c => { const m = mem[c]; await apiPost('/api/civ/qsy', { freq: m.freq }); await apiPost('/api/civ/qsy', { mode: m.mode, filt: m.filt, data: m.dt >> 4 ? 1 : 0 }); };
async function ponMem(c, hex) { const r = await apiPost('/api/radio/mem', { ch: c, hex }, true); if (!r.ok) { toast(`El canal ${c} no se ha guardado`); return false; } const j = await apiGet('/api/radio/mem?ch=' + c); if (!j || !j.ok || j.hex.toLowerCase() !== hex.toLowerCase()) { toast(`El canal ${c} no ha quedado igual`); return false; } const m = abreMem(j.hex); if (m) mem[c] = m; else delete mem[c]; return true; }
window.xMemEd = async c => {
  const n = c || parseInt(prompt('Canal, de 1 a 99:', '1'), 10); if (!(n >= 1 && n <= 99)) return; const j = await apiGet('/api/radio/mem?ch=' + n); if (!j || !j.ok) return toast('La radio no contesta'); const a = abreMem(j.hex);
  if (!c && a && !confirm(`El canal ${n} ya tiene «${a.name}». ¿Cambiarlo?`)) return;
  const f = parseFloat((prompt('Frecuencia en MHz:', ((a ? a.freq : curFreq) / 1e6).toFixed(5)) || '').replace(',', '.')); if (!(f >= .03 && f <= 74.8)) return;
  const mo = (prompt('Modo (LSB, USB, AM, CW, RTTY, FM, CW-R, RTTY-R; con -D, datos):', a ? modo(a) : (MOD[curMode] || 'USB') + (curData ? '-D' : '')) || '').toUpperCase().trim(), d = mo.endsWith('-D'), k = MOD.indexOf(d ? mo.slice(0, -2) : mo); if (k < 0 || !mo) return toast('Ese modo no vale');
  const nom = prompt('Nombre (10 letras):', a ? a.name : ''); if (nom === null) return;
  const m = Object.assign({}, a || { filt: 1, dt: 0 }, { freq: f * 1e6, mode: k, name: nom }); m.dt = (d ? 0x10 : 0) | (m.dt & 0x0F); if (await ponMem(n, haceMem(m))) { toast(`Guardado el canal ${n}`); pintaMem(); } };
window.xMemX = async c => { if (confirm(`¿Borrar el canal ${c} de la radio?`) && await ponMem(c, 'ff')) pintaMem(); };
window.xMemCsv = () => { const k = Object.keys(mem); if (!k.length) return toast('Lee antes las memorias'); baja(`memorias-7300-${hoy()}.csv`, 'canal;nombre;hz;modo;filtro;todo\r\n' + k.map(c => { const m = mem[c]; return [c, m.name.replace(/;/g, ','), m.freq, modo(m), m.filt, m.resto].join(';'); }).join('\r\n') + '\r\n', 'text/csv'); };
window.xMemSube = async i => {
  const f = i.files[0]; i.value = ''; if (!f) return; const L = []; for (const l of (await f.text()).split(/\r?\n/).slice(1)) { const [c, nom, hz, mo, fi, t] = l.split(';'); if (!(+c >= 1 && +c <= 99) || !(+hz >= 30000 && +hz <= 74800000)) continue; const d = (mo || '').endsWith('-D'), k = MOD.indexOf(d ? mo.slice(0, -2) : mo); if (k < 0 || !mo) continue; const b = t && /^[0-9a-f]{78}$/i.test(t) ? abreMem(t) : { dt: 0 }; L.push([+c, haceMem(Object.assign({}, b, { freq: +hz, mode: k, filt: +fi || 1, name: nom || '', dt: (d ? 0x10 : 0) | (b.dt & 0x0F) }))]); }
  if (!L.length) return toast('El archivo no trae memorias'); if (!confirm(`¿Escribir ${L.length} canales en la radio? Lo que haya en ellos se pierde.`)) return; let n = 0; for (const [c, h] of L) { $('xMemN').textContent = `Escribiendo ${++n} de ${L.length}…`; if (!await ponMem(c, h)) break; } pintaMem(); };

/* ---------- perfiles ---------- */
function pintaPerf() { const p = saca('x_perf', []); $('xPerf').innerHTML = p.map((x, i) => `<div class="cfg-row"><b>${esc(x.n)}</b><span class="mono">${(x.freq / 1e6).toFixed(4)} ${esc(MOD[x.mode] || '')}</span><button class="sm primary" onclick="xPerfV(${i})">Poner</button><button class="sm" onclick="xPerfX(${i})">Borrar</button></div>`).join('') || 'Ninguno guardado.'; }
window.xPerfN = () => { const r = st.radio; if (!r || !r.ok) return toast('La radio no contesta'); const n = prompt('Nombre del perfil:'); if (!n) return; const o = { n: n.slice(0, 24) }; for (const k of ['freq', 'mode', 'filt', 'data', 'pre', 'att', 'agc', 'nb', 'nr', 'anf', 'rf', 'sql', 'nr_lvl', 'nb_lvl']) o[k] = r[k]; const p = saca('x_perf', []); p.push(o); guarda('x_perf', p.slice(-20)); pintaPerf(); };
window.xPerfX = i => { const p = saca('x_perf', []); if (!p[i] || !confirm(`¿Borrar «${p[i].n}»?`)) return; p.splice(i, 1); guarda('x_perf', p); pintaPerf(); };
window.xPerfV = async i => { const x = saca('x_perf', [])[i]; if (!x) return; let mal = 0; const s = async (u, b) => { if (!(await apiPost(u, b, true)).ok) mal++; }; await s('/api/civ/qsy', { freq: x.freq }); await s('/api/civ/qsy', { mode: x.mode, filt: x.filt, data: x.data }); await s('/api/civ/set', { cmd: 0x11, val: x.att ? 0x20 : 0 }); for (const [k, c] of [['pre', 2], ['agc', 0x12], ['nb', 0x22], ['nr', 0x40], ['anf', 0x41]]) await s('/api/civ/set', { cmd: 0x16, sub: c, val: x[k] }); for (const [k, c] of [['rf', 2], ['sql', 3], ['nr_lvl', 6], ['nb_lvl', 0x12]]) await s('/api/civ/set', { cmd: 0x14, sub: c, val: x[k] }); toast(mal ? `Puesto, menos ${mal} ajustes` : 'Perfil puesto'); };

/* ---------- avisos ---------- */
const av = saca('x_av', { s: true, n: false, l: '', b: '' }); let vistos = null, ac; for (const [k, i, p] of [['s', 'xAvS', 'checked'], ['n', 'xAvN', 'checked'], ['l', 'xAvL', 'value'], ['b', 'xAvB', 'value']]) { $(i)[p] = av[k] ?? ''; $(i).onchange = () => { av[k] = $(i)[p]; guarda('x_av', av); }; }
function pita() { try { ac = ac || new AudioContext(); [880, 1320].forEach((f, i) => { const o = ac.createOscillator(), g = ac.createGain(), t = ac.currentTime + i * .13; o.frequency.value = f; g.gain.setValueAtTime(.0001, t); g.gain.linearRampToValueAtTime(.15, t + .01); g.gain.exponentialRampToValueAtTime(.0001, t + .12); o.connect(g).connect(ac.destination); o.start(t); o.stop(t + .13); }); } catch (e) {} }
setInterval(async () => {
  const pre = (av.l || '').toUpperCase().split(/[\s,;]+/).filter(Boolean), ban = (av.b || '').toLowerCase().split(/[\s,;]+/).filter(Boolean); if (!pre.length && !av.n) { vistos = null; return; }
  let L; try { L = await fetch('/api/cluster/spots').then(r => r.json()); } catch (e) { return; } if (!Array.isArray(L)) return; const ini = !vistos; vistos = vistos || new Map(); const ya = Date.now(); for (const [k, t] of vistos) if (ya - t > 18e5) vistos.delete(k);
  for (const s of L) { const dx = String(s.dx || '').toUpperCase(), b = String(s.b || '').toLowerCase(), k = dx + b; if (!dx || vistos.has(k)) continue; if (ban.length && !ban.includes(b)) continue; if (!(pre.some(p => dx.startsWith(p)) || av.n && workedCalls.size && !workedCalls.has(dx))) continue; vistos.set(k, ya); if (ini) continue; const t = `${dx} · ${(s.f / 1e6).toFixed(4)} MHz ${s.m || ''}`; toast('' + t); const d = document.createElement('div'); d.textContent = `${new Date().toISOString().slice(11, 16)}Z ${t}`; $('xAvO').prepend(d); while ($('xAvO').children.length > 8) $('xAvO').lastChild.remove(); if (av.s) pita(); } }, 15000);

/* ---------- log ---------- */
let crudo = [], ult = []; const viejo = parseAdifText;
const campos = r => { const o = {}; for (let i = 0; i < r.length;) { const m = /<([a-z0-9_]+):(\d+)(?::[^>]*)?>/ig; m.lastIndex = i; const x = m.exec(r); if (!x) break; o[x[1].toUpperCase()] = r.substr(m.lastIndex, +x[2]); i = m.lastIndex + +x[2]; } return o; };
parseAdifText = window.parseAdifText = (t, n) => { crudo = t.replace(/^[\s\S]*?<eoh>/i, '').split(/<eor>/i).map(campos).filter(o => o.CALL); viejo(t, n); xLogBusca(); };
const pintaLog = L => { ult = L; $('xLgN').textContent = `${L.length} de ${crudo.length} contactos` + (L.length > 300 ? ' (se ven 300)' : ''); $('xLgT').innerHTML = L.slice(0, 300).map(o => { const i = crudo.indexOf(o); return `<tr><td class="mono">${esc(o.QSO_DATE || '')}</td><td class="mono">${esc((o.TIME_ON || '').slice(0, 4))}</td><td class="mono"><b>${esc(o.CALL)}</b></td><td>${esc(o.BAND || '')}</td><td>${esc(o.SUBMODE || o.MODE || '')}</td><td>${esc((o.RST_SENT || '') + ' / ' + (o.RST_RCVD || ''))}</td><td>${esc(o.COMMENT || '')}</td><td><button class="sm" onclick="xLogEd(${i})">Cambiar</button> <button class="sm" onclick="xLogX(${i})">Quitar</button></td></tr>`; }).join(''); };
window.xLogBusca = () => { const v = i => $(i).value.trim().toUpperCase(), q = v('xLgQ'), d = v('xLgD').replace(/-/g, ''), h = v('xLgH').replace(/-/g, ''), b = v('xLgB'), m = v('xLgM'); pintaLog(crudo.filter(o => (!q || [o.CALL, o.GRIDSQUARE, o.COMMENT, o.NAME, o.SIG_INFO].some(x => (x || '').toUpperCase().includes(q))) && (!d || (o.QSO_DATE || '') >= d) && (!h || (o.QSO_DATE || '') <= h) && (!b || (o.BAND || '').toUpperCase() === b) && (!m || [o.MODE, o.SUBMODE].some(x => (x || '').toUpperCase() === m))).reverse()); };
window.xLogDup = () => { const g = new Map(); for (const o of crudo) { const k = [o.CALL.toUpperCase(), (o.BAND || '').toLowerCase(), o.SUBMODE || o.MODE, o.QSO_DATE].join('|'); g.set(k, [...(g.get(k) || []), o]); } const L = [...g.values()].filter(x => x.length > 1).flat(); pintaLog(L); if (!L.length) toast('No hay repetidos el mismo día, en la misma banda y modo'); };
window.xLogEd = i => { const o = crudo[i]; for (const [k, t] of [['CALL', 'Indicativo'], ['QSO_DATE', 'Fecha (AAAAMMDD)'], ['TIME_ON', 'Hora UTC (HHMM)'], ['RST_SENT', 'RST dado'], ['RST_RCVD', 'RST recibido'], ['COMMENT', 'Nota']]) { const v = prompt(t + ':', o[k] || ''); if (v === null) break; if (k === 'CALL' && !v.trim()) continue; if (v) o[k] = v; else delete o[k]; } xLogBusca(); };
window.xLogX = i => { if (confirm(`¿Quitar ${crudo[i].CALL} de la lista?`)) { crudo.splice(i, 1); xLogBusca(); } };
window.xLogAdi = () => { if (!crudo.length) return toast('Carga antes el cuaderno'); baja(`log-${hoy()}.adi`, 'LINCE Web\r\n<ADIF_VER:5>3.1.4 <PROGRAMID:9>LINCE Web <EOH>\r\n' + crudo.map(o => Object.entries(o).map(([k, v]) => `<${k}:${v.length}>${v} `).join('') + '<EOR>').join('\r\n') + '\r\n'); };
window.xLogCsv = () => { if (!ult.length) return toast('Carga antes el cuaderno'); const K = ['QSO_DATE', 'TIME_ON', 'CALL', 'BAND', 'FREQ', 'MODE', 'SUBMODE', 'RST_SENT', 'RST_RCVD', 'GRIDSQUARE', 'NAME', 'COMMENT'], q = v => `"${String(v || '').replace(/^([=+\-@])/, "'$1").replace(/"/g, '""')}"`; baja(`log-${hoy()}.csv`, '\ufeff' + K.join(';') + '\r\n' + ult.map(o => K.map(k => q(o[k])).join(';')).join('\r\n'), 'text/csv'); };
window.xCabrillo = () => { /* los que se ven, por orden de hora; la serie enviada sigue desde el número puesto */
  if (!ult.length) return toast('Carga antes el cuaderno'); const yo = (ult.find(o => o.STATION_CALLSIGN) || {}).STATION_CALLSIGN || prompt('Tu indicativo:'); if (!yo) return; let n = Math.max(1, +$('xCbS').value || 1); const KH = { '160m': 1800, '80m': 3500, '40m': 7000, '20m': 14000, '15m': 21000, '10m': 28000, '6m': 50 }, L = [...ult].sort((a, b) => ((a.QSO_DATE || '') + (a.TIME_ON || '')).localeCompare((b.QSO_DATE || '') + (b.TIME_ON || '')));
  const f = o => { const m = (o.MODE || '').toUpperCase(), d = o.QSO_DATE || '', k = o.FREQ ? Math.round(o.FREQ * 1000) : KH[(o.BAND || '').toLowerCase()] || 0; return ['QSO:', String(k).padStart(5), m === 'CW' ? 'CW' : ['SSB', 'USB', 'LSB', 'AM'].includes(m) ? 'PH' : m === 'FM' ? 'FM' : m === 'RTTY' ? 'RY' : 'DG', `${d.slice(0, 4)}-${d.slice(4, 6)}-${d.slice(6, 8)}`, (o.TIME_ON || '').slice(0, 4), yo.toUpperCase().padEnd(13), (o.RST_SENT || '59').padEnd(3), String(o.STX || o.STX_STRING || n++).padStart(4, '0').padEnd(6), o.CALL.toUpperCase().padEnd(13), (o.RST_RCVD || '59').padEnd(3), String(o.SRX || o.SRX_STRING || '').padEnd(6), '0'].join(' '); };
  const faltan = L.filter(o => !(o.SRX || o.SRX_STRING)).length; baja(`${yo.toLowerCase().replace(/[^a-z0-9]/g, '-')}.log`, ['START-OF-LOG: 3.0', `CONTEST: ${$('xCbN').value.trim().toUpperCase() || 'OTHER'}`, `CALLSIGN: ${yo.toUpperCase()}`, 'CATEGORY-OPERATOR: SINGLE-OP', 'CREATED-BY: LINCE Web', ...L.map(f), 'END-OF-LOG:', ''].join('\r\n')); if (faltan) toast(`Ojo: ${faltan} contactos no traen el intercambio recibido`); };

/* ---------- avisos de la página ---------- */
let dicho = false; setInterval(() => {
  const s = window.st || st; if (!s) return;
  if (s.def_pass && !dicho) { dicho = true; document.body.prepend(el(`<div id="xDef" style="background:#7a2a10;color:#fff;padding:10px 14px;font-weight:600;display:flex;gap:12px;flex-wrap:wrap;align-items:center"><span>La clave sigue siendo la de fábrica. Cámbiala: hasta entonces no se puede transmitir ni actualizar.</span><button class="sm" onclick="xClave()">Cambiar la clave</button></div>`)); }
  if (!s.def_pass && dicho) { dicho = false; $('xDef')?.remove(); }
  if (s.https && location.protocol === 'http:' && !$('xTls')) document.querySelector('#panePlaca .panel').append(el(`<div id="xTls" style="font-size:12px;margin-top:6px">Para usar el micrófono, entra por <a href="https://${location.host}/" style="color:var(--acc)">https://${esc(location.host)}</a>. El navegador avisará: el certificado lo hace la propia placa.</div>`));
}, 2000);
window.xClave = () => {
  const d = el('<dialog style="background:var(--card,#16202b);color:inherit;border:1px solid var(--bd);border-radius:10px;padding:18px"><form method="dialog" style="display:grid;gap:10px;width:min(300px,80vw)"><label>Clave nueva <input type="password" id="xk1" autocomplete="new-password" style="width:100%"></label><label>Repítela <input type="password" id="xk2" autocomplete="new-password" style="width:100%"></label><div><button type="button" class="sm primary" id="xk3">Cambiar la clave</button> <button class="sm">Cancelar</button></div></form></dialog>');
  document.body.append(d); d.onclose = () => d.remove(); d.showModal();
  $('xk3').onclick = async () => { const a = $('xk1').value; if (a.length < 8 || a.length > 35) return toast('De 8 a 35 letras'); if ($('xk2').value !== a) return toast('No coinciden'); const r = await apiPost('/api/config', { new_pass: a }); if (r.ok) { d.close(); saveAuthToken('', false); updateAuthButton(false); toast('Clave cambiada. Entra con la nueva'); handleAuthClick(); } };
};
document.head.append(el('<div><link rel="manifest" href="/manifest.json"></div>').firstChild);
document.head.append(Object.assign(document.createElement('style'), { textContent: '@media(min-width:701px){.navtabs{flex-wrap:wrap}}@media(max-width:700px){.navtabs{overflow-x:auto;flex-wrap:nowrap;-webkit-overflow-scrolling:touch}.navtabs button{flex:0 0 auto;min-height:44px}.cfg-row{flex-wrap:wrap}button.sm,.btn-like.sm{min-height:36px}input,select{font-size:16px!important}#panePlaca table{font-size:12px}}' }));

/* ---------- inglés: se cambian los textos ya puestos y los que vayan saliendo ---------- */
if (EN) {
  document.documentElement.lang = 'en'; const N = Object.entries(T).filter(([k]) => k.length > 14).sort((a, b) => b[0].length - a[0].length);
  const P = [[/· llamada DX$/, '· DX calling'], [/· llamada$/, '· calling'], [/· emergencia en montaña$/, '· mountain emergency'], [/· montaña$/, '· mountains'], [/^(\d+) tramas$/, '$1 frames'], [/^(\d+) frec\.$/, '$1 freq.'], [/^PMR446 Canal /, 'PMR446 Channel '], [/^Cambian en /, 'Change in '], [/^Turno de (\S+) (\d+) de (\S+) s · par/, 'Slot of $1 $2 of $3 s · even'], [/^Turno de (\S+) (\d+) de (\S+) s · impar/, 'Slot of $1 $2 of $3 s · odd'], [/^Hoy: /, 'Today: '], [/Piso ([-\d])/, 'Floor $1'], [/^pública #/, 'public #'], [/Clave pública/, 'Public key'], [/^Sin mensajes en (.*) todavía/, 'No messages in $1 yet'], [/^Paso Corto:/, 'Short path:'], [/Paso Largo:/, 'Long path:'], [/Azimut /g, 'Azimuth '], [/por rama/, 'per leg'], [/^Emisora de FM$/, 'FM station']];
  const pasa = s => { const k = s.trim(); if (k.length < 2) return s; if (T[k]) return s.replace(k, () => T[k]); let r = s; for (const [a, b] of P) r = r.replace(a, b); if (k.length > 14) for (const [a, b] of N) if (r.includes(a)) r = r.replace(a, () => b); return r; };
  const uno = n => { if (n.nodeType === 3) { const p = n.parentNode; if (p && /^(SCRIPT|STYLE|TEXTAREA|PRE)$/.test(p.nodeName)) return; const v = pasa(n.data); if (v !== n.data) n.data = v; } else if (n.nodeType === 1) { for (const a of ['title', 'placeholder']) { const v = n.getAttribute(a); if (v) { const w = pasa(v); if (w !== v) n.setAttribute(a, w); } } n.childNodes.forEach(uno); } };
  uno(document.body); new MutationObserver(M => M.forEach(m => m.type === 'characterData' ? uno(m.target) : m.addedNodes.forEach(uno))).observe(document.body, { childList: true, subtree: true, characterData: true });
  for (const f of ['confirm', 'prompt']) { const o = window[f].bind(window); window[f] = (m, d) => o(pasa(String(m)), d); }
}
pintaMem(); pintaPerf();
{ const p = localStorage.getItem('lince_tab'); if (p && p !== 'paneRadio' && $(p)) { switchTab(p); if (p === 'panePlaca') xPlaca(); } }
})();
