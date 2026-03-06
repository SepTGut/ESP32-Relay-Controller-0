/* ══════════════════════════════════════════
   STATE
══════════════════════════════════════════ */
let relays = [];
let sensors = [];
let selectedType = 'gpio';
const MAX_HEAP = 320 * 1024;  // ESP32 typical max ~320KB

/* ══════════════════════════════════════════
   NAV
══════════════════════════════════════════ */
function nav(id, el) {
  document.querySelectorAll('.view').forEach(v => v.classList.remove('active'));
  document.querySelectorAll('.nav-item').forEach(n => n.classList.remove('active'));
  document.getElementById('view-' + id).classList.add('active');
  el.classList.add('active');
  if (id === 'status')   fetchStatus();
  if (id === 'settings') loadConfig();
  if (id === 'sensors')  renderSensors();
}

/* ══════════════════════════════════════════
   TOAST
══════════════════════════════════════════ */
let toastTimer;
function toast(msg, type = '') {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.className = 'show' + (type ? ' ' + type : '');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.className = '', 2500);
}

/* ══════════════════════════════════════════
   RELAY GRID
══════════════════════════════════════════ */
function buildGrid() {
  const g = document.getElementById('relay-grid');
  const count = document.getElementById('relay-count-label');
  const nb = document.getElementById('nav-relay-count');
  const tb = document.getElementById('tb-relays');

  nb.textContent = relays.length;
  tb.textContent = relays.length;
  count.textContent = relays.length ? `/ ${relays.length}` : '';

  if (!relays.length) {
    g.innerHTML = `<div class="empty-state"><div class="empty-icon">🔌</div><div class="empty-title">No Relays Configured</div><div class="empty-sub">Click + Add Relay to get started.</div></div>`;
    return;
  }
  g.innerHTML = '';
  relays.forEach(r => g.appendChild(makeCard(r)));
  updateActiveCount();
}

function makeCard(r) {
  const card = document.createElement('div');
  card.className = 'relay-card' + (r.state ? ' on' : '');
  card.id = 'card-' + r.id;

  const typeClass = r.type || 'gpio';
  const typeLabel = typeClass === 'pcf8574'
    ? `PCF8574 · 0x${(r.addr||32).toString(16).toUpperCase()} · P${r.pin}`
    : typeClass === 'mcp23017'
    ? `MCP23017 · 0x${(r.addr||32).toString(16).toUpperCase()} · ${r.pin<8?'A':'B'}${r.pin<8?r.pin:r.pin-8}`
    : `GPIO ${r.pin}`;

  const DAYS = ['S','M','T','W','T','F','S'];
  const dayBtns = DAYS.map((d,i) =>
    `<button class="day-btn${(r.schedule.days>>i)&1?' active':''}" onclick="toggleDay(${r.id},${i},this)">${d}</button>`
  ).join('');

  card.innerHTML = `
    <div class="rc-head">
      <div class="rc-left">
        <span class="rc-num">${String(r.id+1).padStart(2,'0')}</span>
        <input class="rc-name" value="${r.name}" maxlength="20"
          onblur="renameRelay(${r.id},this.value)"
          onkeydown="if(event.key==='Enter')this.blur()">
      </div>
      <div class="rc-right">
        <span class="state-pill ${r.state?'on':'off'}">${r.state?'ON':'OFF'}</span>
        <label class="ind-toggle">
          <input type="checkbox" ${r.state?'checked':''} onchange="toggleRelay(${r.id},this.checked)">
          <div class="ind-track"><div class="ind-thumb"></div></div>
        </label>
        <button class="rc-remove" onclick="removeRelay(${r.id})" title="Remove">✕</button>
      </div>
    </div>
    <div class="rc-body">
      <div class="rc-type ${typeClass}">${typeLabel}</div>
      <div class="rc-actions">
        <div class="act-group">
          <input class="act-num-input" id="pm-${r.id}" value="500" title="ms">
          <button class="act-exec" onclick="pulseRelay(${r.id})">Pulse</button>
        </div>
        <div class="act-group">
          <input class="act-num-input" id="ts-${r.id}" value="30" title="sec">
          <button class="act-exec" onclick="timerRelay(${r.id})">Timer</button>
        </div>
        <span class="timer-badge${r.timer_remaining>0?' visible':''}" id="tbadge-${r.id}">${r.timer_remaining>0?r.timer_remaining+'s':''}</span>
      </div>
      <div class="sched-row">
        <button class="sched-toggle-btn${r.schedule.enabled?' has-schedule':''}" onclick="toggleSchedBody(${r.id},this)">
          ${r.schedule.enabled?'◉':'◎'} Schedule${r.schedule.enabled?' — active':''}
        </button>
        <div class="sched-body" id="sched-${r.id}">
          <div class="sched-grid">
            <div class="sched-field"><label>ON</label><input type="time" id="son-${r.id}" value="${r.schedule.on}"></div>
            <div class="sched-field"><label>OFF</label><input type="time" id="soff-${r.id}" value="${r.schedule.off}"></div>
          </div>
          <div class="day-strip" id="days-${r.id}">${dayBtns}</div>
          <div class="sched-footer">
            <div class="sched-en-wrap">
              <input type="checkbox" id="sen-${r.id}" ${r.schedule.enabled?'checked':''}>
              <label for="sen-${r.id}">Enabled</label>
            </div>
            <button class="btn btn-amber btn-sm" onclick="saveSchedule(${r.id})">Save</button>
          </div>
        </div>
      </div>
    </div>`;
  return card;
}

function updateCard(r) {
  const card = document.getElementById('card-' + r.id);
  if (!card) return;
  card.className = 'relay-card' + (r.state ? ' on' : '');
  const cb = card.querySelector('input[type=checkbox]');
  if (cb) cb.checked = r.state;
  const sp = card.querySelector('.state-pill');
  if (sp) { sp.textContent = r.state ? 'ON' : 'OFF'; sp.className = 'state-pill ' + (r.state ? 'on' : 'off'); }
  const badge = document.getElementById('tbadge-' + r.id);
  if (badge) {
    if (r.timer_remaining > 0) { badge.textContent = r.timer_remaining + 's'; badge.classList.add('visible'); }
    else badge.classList.remove('visible');
  }
}

function updateActiveCount() {
  const active = relays.filter(r => r.state).length;
  const el = document.getElementById('tb-active');
  if (el) { el.textContent = active; el.style.color = active > 0 ? 'var(--amber)' : 'var(--dim)'; }
}

/* ══════════════════════════════════════════
   RELAY CONTROL
══════════════════════════════════════════ */
async function toggleRelay(id, on) {
  const res = await post(`/api/relay?id=${id}`, { state: on });
  if (res) { relays[id].state = on; updateCard(relays[id]); updateActiveCount(); }
}
async function pulseRelay(id) {
  const ms = parseInt(document.getElementById('pm-'+id).value) || 500;
  const res = await post(`/api/relay?id=${id}`, { pulse: ms });
  if (res) { relays[id].state = true; relays[id].timer_remaining = Math.ceil(ms/1000); updateCard(relays[id]); updateActiveCount(); toast(`Relay ${id+1} pulsed ${ms}ms`); }
}
async function timerRelay(id) {
  const s = parseInt(document.getElementById('ts-'+id).value) || 30;
  const res = await post(`/api/relay?id=${id}`, { timer: s });
  if (res) { relays[id].state = true; relays[id].timer_remaining = s; updateCard(relays[id]); updateActiveCount(); toast(`Relay ${id+1} timer: ${s}s`); }
}
async function renameRelay(id, name) {
  await post(`/api/relay?id=${id}`, { name });
  if (relays[id]) relays[id].name = name;
}
async function allOff() {
  await fetch('/api/alloff', { method: 'POST' });
  relays.forEach(r => { r.state = false; r.timer_remaining = 0; updateCard(r); });
  updateActiveCount();
  toast('All relays OFF', 'red');
}
async function removeRelay(id) {
  const name = relays[id]?.name || `Relay ${id+1}`;
  if (!confirm(`Remove "${name}"? It will be turned off first.`)) return;
  const card = document.getElementById('card-'+id);
  if (card) card.style.opacity = '.3';
  const r = await fetch(`/api/relay/remove?id=${id}`, { method: 'POST' });
  if (r.ok) { await pollRelays(); toast(`Removed: ${name}`, 'red'); }
  else { if (card) card.style.opacity = ''; toast('Remove failed', 'red'); }
}
function toggleSchedBody(id, btn) {
  const body = document.getElementById('sched-'+id);
  body.classList.toggle('open');
  btn.innerHTML = body.classList.contains('open')
    ? `▾ Schedule${relays[id]?.schedule.enabled?' — active':''}`
    : `${relays[id]?.schedule.enabled?'◉':'◎'} Schedule${relays[id]?.schedule.enabled?' — active':''}`;
}
function toggleDay(id, bit, btn) {
  btn.classList.toggle('active');
  const btns = document.querySelectorAll(`#days-${id} .day-btn`);
  let mask = 0; btns.forEach((b,i) => { if (b.classList.contains('active')) mask |= (1<<i); });
  if (relays[id]) relays[id].schedule.days = mask;
}
async function saveSchedule(id) {
  const en   = document.getElementById('sen-'+id).checked;
  const on   = document.getElementById('son-'+id).value || '00:00';
  const off  = document.getElementById('soff-'+id).value || '00:00';
  const days = relays[id]?.schedule.days ?? 127;
  const res  = await post(`/api/relay?id=${id}`, { schedule: { enabled:en, on, off, days } });
  if (res) { relays[id].schedule = {enabled:en,on,off,days}; toast(`Relay ${id+1} schedule saved`, 'green'); }
}

/* ══════════════════════════════════════════
   ADD RELAY MODAL
══════════════════════════════════════════ */
function openModal() { document.getElementById('modal').classList.add('open'); document.getElementById('m-name').focus(); }
function closeModal() { document.getElementById('modal').classList.remove('open'); }

function selType(type, el) {
  selectedType = type;
  document.querySelectorAll('.type-opt').forEach(o => o.classList.remove('sel'));
  el.classList.add('sel');
  document.getElementById('f-gpio').style.display = type === 'gpio'     ? 'block' : 'none';
  document.getElementById('f-pcf').style.display  = type === 'pcf8574'  ? 'block' : 'none';
  document.getElementById('f-mcp').style.display  = type === 'mcp23017' ? 'block' : 'none';
  document.getElementById('i2c-strip').classList.toggle('visible', type !== 'gpio');
}

async function scanI2C() {
  const out = document.getElementById('scan-out');
  out.textContent = 'Scanning…';
  try {
    const r = await fetch('/api/i2c/scan'); const d = await r.json();
    if (d.count === 0) { out.textContent = 'No I2C devices found. Check wiring.'; return; }
    out.innerHTML = d.devices.map(dev =>
      `<span class="found-chip" onclick="fillAddr(${dev.addr})">${dev.hex} <span style="color:var(--dim)">${dev.guess}</span></span>`
    ).join('');
  } catch(e) { out.textContent = 'Scan failed.'; }
}

function fillAddr(dec) {
  if (selectedType === 'pcf8574')  document.getElementById('m-pcf-addr').value = dec;
  if (selectedType === 'mcp23017') document.getElementById('m-mcp-addr').value = dec;
  toast(`Address 0x${dec.toString(16).toUpperCase()} selected`);
}

async function submitRelay() {
  const name = document.getElementById('m-name').value.trim() || 'Relay';
  const activeLow = document.getElementById('m-active-low').checked;
  let pin = 0, addr = 0x20;

  if (selectedType === 'gpio')     pin = parseInt(document.getElementById('m-gpio-pin').value) || 0;
  if (selectedType === 'pcf8574')  { addr = parseInt(document.getElementById('m-pcf-addr').value)||32; pin = parseInt(document.getElementById('m-pcf-pin').value)||0; if(pin>7){toast('PCF8574 pin must be 0–7','red');return;} }
  if (selectedType === 'mcp23017') { addr = parseInt(document.getElementById('m-mcp-addr').value)||32; pin = parseInt(document.getElementById('m-mcp-pin').value)||0; if(pin>15){toast('MCP23017 pin must be 0–15','red');return;} }

  const res = await post('/api/relays/add', { name, type: selectedType, pin, addr, activeLow });
  if (res && res.id !== undefined) {
    closeModal();
    document.getElementById('m-name').value = '';
    await pollRelays();
    toast(`Added: ${name}`, 'green');
  }
}

/* ══════════════════════════════════════════
   SENSOR GRID
══════════════════════════════════════════ */
const TRIGGER_LABELS = ['None','ON when active','OFF when active','Toggle on edge','Mirror state'];

function renderSensors() {
  const g   = document.getElementById('sensor-grid');
  const lbl = document.getElementById('sensor-count-label');
  const nb  = document.getElementById('nav-sensor-count');
  nb.textContent  = sensors.length;
  lbl.textContent = sensors.length ? `/ ${sensors.length}` : '';
  if (!sensors.length) {
    g.innerHTML = `<div class="empty-state"><div class="empty-icon">🔌</div><div class="empty-title">No Sensors Configured</div><div class="empty-sub">Click + Add Sensor to get started.</div></div>`;
    return;
  }
  g.innerHTML = '';
  sensors.forEach(s => g.appendChild(makeSensorCard(s)));
}

function makeSensorCard(s) {
  const card = document.createElement('div');
  const active = s.state;
  card.className = 'sensor-card' + (active ? ' active' : '');
  card.id = 'scard-' + s.id;

  const trigLabel = s.trigger_relay >= 0
    ? `→ Relay ${s.trigger_relay + 1}: ${TRIGGER_LABELS[s.trigger_mode] || '?'}`
    : '';
  const lastSeen = s.last_change_ms >= 0
    ? fmtElapsed(s.last_change_ms) + ' ago'
    : 'no change yet';

  card.innerHTML = `
    <div class="sc2-head">
      <div class="sc2-left">
        <span class="sc2-num">${String(s.id + 1).padStart(2,'0')}</span>
        <input class="sc2-name" value="${s.name}" maxlength="20"
          onblur="renameSensor(${s.id},this.value)"
          onkeydown="if(event.key==='Enter')this.blur()">
      </div>
      <div class="sc2-right">
        <span class="sensor-pill ${active ? 'active' : 'idle'}">${active ? 'ACTIVE' : 'IDLE'}</span>
        <button class="rc-remove" onclick="removeSensor(${s.id})" title="Remove">✕</button>
      </div>
    </div>
    <div class="sc2-body">
      <div class="sc2-meta">
        <span class="sc2-badge gpio">GPIO ${s.pin}</span>
        ${s.activeLow ? '<span class="sc2-badge al">Active-Low</span>' : '<span class="sc2-badge ah">Active-High</span>'}
        ${s.pullup ? '<span class="sc2-badge pu">Pull-up</span>' : ''}
        <span class="sc2-badge db">${s.debounce_ms}ms debounce</span>
      </div>
      ${trigLabel ? `<div class="sc2-trig">⚡ ${trigLabel}</div>` : ''}
      <div class="sc2-last">Last change: <span id="selapsed-${s.id}">${lastSeen}</span></div>
      <div class="sc2-edit-row">
        <div style="display:flex;gap:6px;flex-wrap:wrap;align-items:center">
          <label style="font-size:9px;color:var(--dim);letter-spacing:1px;text-transform:uppercase">Trigger relay</label>
          <select class="sc2-select" onchange="updateSensorTrigger(${s.id},'relay',this.value)">
            <option value="-1" ${s.trigger_relay<0?'selected':''}>— none —</option>
            ${relays.map((r,i)=>`<option value="${i}" ${s.trigger_relay===i?'selected':''}>${i+1}. ${r.name}</option>`).join('')}
          </select>
          <select class="sc2-select" onchange="updateSensorTrigger(${s.id},'mode',this.value)">
            ${TRIGGER_LABELS.map((l,i)=>`<option value="${i}" ${s.trigger_mode===i?'selected':''}>${l}</option>`).join('')}
          </select>
        </div>
      </div>
    </div>`;
  return card;
}

function updateSensorCard(s) {
  const card = document.getElementById('scard-' + s.id);
  if (!card) { renderSensors(); return; }
  card.className = 'sensor-card' + (s.state ? ' active' : '');
  const pill = card.querySelector('.sensor-pill');
  if (pill) { pill.textContent = s.state ? 'ACTIVE' : 'IDLE'; pill.className = 'sensor-pill ' + (s.state ? 'active' : 'idle'); }
  const el = document.getElementById('selapsed-' + s.id);
  if (el && s.last_change_ms >= 0) el.textContent = fmtElapsed(s.last_change_ms) + ' ago';
}

function fmtElapsed(ms) {
  if (ms < 0) return 'never';
  const s = Math.round(ms / 1000);
  if (s < 60)  return s + 's';
  if (s < 3600) return Math.floor(s/60) + 'm ' + (s%60) + 's';
  return Math.floor(s/3600) + 'h';
}

async function renameSensor(id, name) {
  await post(`/api/sensor?id=${id}`, { name });
  if (sensors[id]) sensors[id].name = name;
}

async function updateSensorTrigger(id, field, value) {
  const patch = {};
  if (field === 'relay') patch.trigger_relay = parseInt(value);
  if (field === 'mode')  patch.trigger_mode  = parseInt(value);
  const res = await post(`/api/sensor?id=${id}`, patch);
  if (res) { Object.assign(sensors[id], patch); }
}

async function removeSensor(id) {
  const name = sensors[id]?.name || `Sensor ${id+1}`;
  if (!confirm(`Remove "${name}"?`)) return;
  const card = document.getElementById('scard-'+id);
  if (card) card.style.opacity = '.3';
  const r = await fetch(`/api/sensor/remove?id=${id}`, { method: 'POST' });
  if (r.ok) { await pollSensors(); toast(`Removed: ${name}`, 'red'); }
  else { if (card) card.style.opacity = ''; toast('Remove failed', 'red'); }
}

async function pollSensors() {
  try {
    const r = await fetch('/api/sensors'); const data = await r.json();
    const changed = data.length !== sensors.length;
    sensors = data;
    if (changed) renderSensors();
    else sensors.forEach(s => updateSensorCard(s));
    document.getElementById('nav-sensor-count').textContent = sensors.length;
  } catch(e) {}
}

/* ── Add Sensor Modal ─────────────────────────────────────── */
function openSensorModal() {
  // Populate relay dropdown
  const sel = document.getElementById('sm-trigger-relay');
  sel.innerHTML = '<option value="-1">— none —</option>' +
    relays.map((r,i) => `<option value="${i}">${i+1}. ${r.name}</option>`).join('');
  document.getElementById('sensor-modal').classList.add('open');
  document.getElementById('sm-name').focus();
}
function closeSensorModal() { document.getElementById('sensor-modal').classList.remove('open'); }

async function submitSensor() {
  const name      = document.getElementById('sm-name').value.trim() || 'Sensor';
  const pin       = parseInt(document.getElementById('sm-pin').value) || 34;
  const debounce_ms = parseInt(document.getElementById('sm-debounce').value) || 50;
  const activeLow = document.getElementById('sm-active-low').checked;
  const pullup    = document.getElementById('sm-pullup').checked;
  const trigger_relay = parseInt(document.getElementById('sm-trigger-relay').value);
  const trigger_mode  = parseInt(document.getElementById('sm-trigger-mode').value);

  if (pin < 0 || pin > 39) { toast('GPIO pin must be 0–39', 'red'); return; }

  const res = await post('/api/sensors/add', { name, pin, activeLow, pullup, debounce_ms, trigger_relay, trigger_mode });
  if (res && res.id !== undefined) {
    closeSensorModal();
    document.getElementById('sm-name').value = '';
    await pollSensors();
    renderSensors();
    toast(`Added: ${name}`, 'green');
  }
}

/* ══════════════════════════════════════════
   PATTERN
══════════════════════════════════════════ */
let patternSteps = [{ mask: 0, ms: 500 }];

function renderSteps() {
  const c = document.getElementById('step-list');
  c.innerHTML = '';
  const n = relays.length || 8;
  patternSteps.forEach((step, si) => {
    const row = document.createElement('div');
    row.className = 'step-row';
    const bits = Array.from({length: n}, (_,bi) =>
      `<div class="bit-btn${(step.mask>>bi)&1?' on':''}" onclick="toggleBit(${si},${bi},this)" title="${relays[bi]?.name||'R'+(bi+1)}">${bi+1}</div>`
    ).join('');
    row.innerHTML = `
      <span class="step-num">STEP ${si+1}</span>
      <div class="step-bits">${bits}</div>
      <div class="step-dur-wrap">
        <input class="step-dur" value="${step.ms}" title="ms" oninput="patternSteps[${si}].ms=parseInt(this.value)||500">
        <span style="font-size:9px;color:var(--dim)">ms</span>
        <button class="step-del" onclick="delStep(${si})">✕</button>
      </div>`;
    c.appendChild(row);
  });
}
function toggleBit(si,bi,el){ el.classList.toggle('on'); if(el.classList.contains('on'))patternSteps[si].mask|=(1<<bi); else patternSteps[si].mask&=~(1<<bi); }
function addStep() { patternSteps.push({mask:0,ms:500}); renderSteps(); }
function delStep(i) { if(patternSteps.length===1)return; patternSteps.splice(i,1); renderSteps(); }
async function runPattern() {
  const repeat = parseInt(document.getElementById('repeat-val').value);
  const steps  = patternSteps.map(s => ({mask:s.mask,duration_ms:s.ms}));
  const res    = await post('/api/pattern', {steps, repeat: isNaN(repeat)?-1:repeat});
  if (res) toast('Pattern running…', 'green');
}
async function stopPattern() { await fetch('/api/pattern/stop',{method:'POST'}); toast('Pattern stopped','red'); }

/* ══════════════════════════════════════════
   SETTINGS
══════════════════════════════════════════ */
function updateMqttUi() {
  const en = document.getElementById('c-mqtt-en').checked;
  document.getElementById('mqtt-fields').style.opacity = en ? '1' : '0.35';
  document.getElementById('mqtt-fields').style.pointerEvents = en ? 'auto' : 'none';
}
async function loadConfig() {
  try {
    const r = await fetch('/api/config'); const d = await r.json();
    document.getElementById('c-ssid').value        = d.wifi_ssid||'';
    document.getElementById('c-pass').value        = d.wifi_pass||'';
    document.getElementById('c-hostname').value    = d.hostname||'relaycrtl';
    document.getElementById('mdns-prev').textContent = d.hostname||'relaycrtl';
    document.getElementById('c-mqtt-en').checked   = d.mqtt_enabled||false;
    document.getElementById('c-mqtt-broker').value = d.mqtt_broker||'';
    document.getElementById('c-mqtt-port').value   = d.mqtt_port||1883;
    document.getElementById('c-mqtt-user').value   = d.mqtt_user||'';
    document.getElementById('c-mqtt-pass').value   = d.mqtt_pass||'';
    document.getElementById('c-mqtt-prefix').value = d.mqtt_prefix||'home/relay';
    document.getElementById('c-mqtt-state-iv').value = d.mqtt_state_interval||0;
    document.getElementById('c-mqtt-group').value = d.mqtt_group_topic||'';
    document.getElementById('c-gmt').value         = d.gmt_offset||0;
    updateMqttUi();
  } catch(e) {}
}
async function saveConfig() {
  const body = {
    wifi_ssid: document.getElementById('c-ssid').value,
    wifi_pass: document.getElementById('c-pass').value,
    hostname:  document.getElementById('c-hostname').value||'relaycrtl',
    mqtt_enabled: document.getElementById('c-mqtt-en').checked,
    mqtt_broker:  document.getElementById('c-mqtt-broker').value,
    mqtt_port:    parseInt(document.getElementById('c-mqtt-port').value)||1883,
    mqtt_user:    document.getElementById('c-mqtt-user').value,
    mqtt_pass:    document.getElementById('c-mqtt-pass').value,
    mqtt_prefix:  document.getElementById('c-mqtt-prefix').value||'home/relay',
    mqtt_state_interval: parseInt(document.getElementById('c-mqtt-state-iv').value)||0,
        mqtt_group_topic: document.getElementById('c-mqtt-group').value.trim(),
    gmt_offset:   parseInt(document.getElementById('c-gmt').value)||0,
  };
  const res = await post('/api/config', body);
  if (res?.ok) toast('Saved! Rebooting…', 'green');
  else if (res) toast('Save failed', 'red');
}

/* ══════════════════════════════════════════
   STATUS
══════════════════════════════════════════ */
async function fetchStatus() {
  try {
    const r = await fetch('/api/status'); const d = await r.json();
    document.getElementById('s-ip').textContent     = d.ip||'—';
    document.getElementById('s-mdns').textContent   = d.mdns_url||'—';
    document.getElementById('s-rssi').textContent   = d.wifi_rssi ? d.wifi_rssi+' dBm' : '—';
    document.getElementById('s-uptime').textContent = fmtUptime(d.uptime_s);
    document.getElementById('s-heap').textContent   = d.free_heap ? Math.round(d.free_heap/1024)+' KB' : '—';
    document.getElementById('s-time').textContent   = d.time||'—';
    document.getElementById('s-relays').textContent = d.num_relays||0;
    if (document.getElementById('s-sensors'))
      document.getElementById('s-sensors').textContent = d.num_sensors || 0;
    const sp = document.getElementById('s-pattern');
    sp.textContent = d.pattern_active ? 'RUNNING' : 'IDLE';
    sp.className = 'stat-value' + (d.pattern_active ? ' amber' : '');
    const sm = document.getElementById('s-mqtt');
    sm.textContent = d.mqtt_connected ? 'CONNECTED' : 'OFFLINE';
    sm.className = 'stat-value' + (d.mqtt_connected ? ' green' : ' red');
    const se = document.getElementById('s-ext');
    if (se) { se.textContent = d.external_present ? 'PRESENT' : 'NONE'; se.className = 'stat-value' + (d.external_present ? ' amber' : ''); }

    // sync MQTT pill in settings
    const pill = document.getElementById('mqtt-pill');
    if (pill) { pill.textContent = d.mqtt_connected ? 'connected' : 'offline'; pill.className = 'mqtt-pill ' + (d.mqtt_connected ? 'online' : 'offline'); }
  } catch(e) {}
}
function fmtUptime(s) { if(!s)return'—'; return`${Math.floor(s/3600)}h ${Math.floor((s%3600)/60)}m ${s%60}s`; }

/* ══════════════════════════════════════════
   WEBSOCKET  (WLED-compatible /ws)
   Receives state+info JSON on every relay change.
   Falls back to polling if WS unavailable.
══════════════════════════════════════════ */
let wsConn = null;
let wsOk   = false;

function wsConnect() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  try {
    wsConn = new WebSocket(proto + '//' + location.host + '/ws');
    wsConn.onopen = () => {
      wsOk = true;
      setOnline(true);
      // Request full state immediately
      wsConn.send(JSON.stringify({ v: true }));
    };
    wsConn.onmessage = (e) => {
      try {
        const msg = JSON.parse(e.data);
        // WLED /ws sends {state:{seg:[...]},info:{}} or just state fields
        const state = msg.state || msg;
        const segs  = state.seg || [];
        if (segs.length) {
          const needRebuild = segs.length !== relays.length;
          // Map WLED seg[] back to our relay format
          relays = segs.map(s => ({
            id:    s.id,
            name:  s.n || relays.find(r => r.id === s.id)?.name || ('Relay ' + (s.id + 1)),
            state: s.on,
            timer_remaining: s.timer || 0,
            type:  relays.find(r => r.id === s.id)?.type || 'gpio',
          }));
          if (needRebuild) buildGrid();
          else relays.forEach(r => updateCard(r));
          updateActiveCount();
          setOnline(true);
        }
        // Handle sensor update (sensors-only push or full push)
        if (msg.sensors) {
          const sData = msg.sensors;
          const needRebuild = sData.length !== sensors.length;
          sensors = sData;
          document.getElementById('nav-sensor-count').textContent = sensors.length;
          const sv = document.getElementById('view-sensors');
          if (sv && sv.classList.contains('active')) {
            if (needRebuild) renderSensors();
            else sensors.forEach(s => updateSensorCard(s));
          }
        }
        // Update info fields if present
        if (msg.info) {
          const d = msg.info;
          const heapEl = document.getElementById('sb-heap');
          if (heapEl && d.freeheap) heapEl.textContent = Math.round(d.freeheap/1024) + ' KB';
          const upEl = document.getElementById('sb-uptime');
          if (upEl && d.uptime) upEl.textContent = fmtUptime(d.uptime);
          const ipEl = document.getElementById('tb-ip');
          if (ipEl && d.ip) ipEl.textContent = d.ip;
        }
      } catch(e) {}
    };
    wsConn.onclose = () => {
      wsOk = false;
      // Retry after 5s
      setTimeout(wsConnect, 5000);
    };
    wsConn.onerror = () => { wsOk = false; };
  } catch(e) { wsOk = false; }
}


async function pollRelays() {
  try {
    const r = await fetch('/api/relays'); const data = await r.json();
    const needRebuild = data.length !== relays.length;
    relays = data;
    if (needRebuild) { buildGrid(); renderSteps(); }
    else relays.forEach(r => updateCard(r));
    updateActiveCount();
    setOnline(true);

    // sidebar heap
    try {
      const s = await fetch('/api/status'); const sd = await s.json();
      const heap = sd.free_heap || 0;
      document.getElementById('sb-heap').textContent  = Math.round(heap/1024) + ' KB';
      document.getElementById('sb-uptime').textContent = fmtUptime(sd.uptime_s);
      document.getElementById('heap-bar').style.width = Math.min(100, (heap/MAX_HEAP)*100) + '%';
      document.getElementById('tb-ip').textContent = sd.ip || '—';
    } catch(e) {}
  } catch(e) { setOnline(false); }
}

function setOnline(ok) {
  document.getElementById('conn-dot').className   = 'conn-dot' + (ok ? ' online' : '');
  document.getElementById('conn-label').textContent = ok ? 'online' : 'offline';
  document.getElementById('tb-status').textContent  = ok ? 'ONLINE' : 'OFFLINE';
  document.getElementById('tb-status').style.color  = ok ? 'var(--green)' : 'var(--red)';
}

function updateClock() {
  document.getElementById('clock').textContent = new Date().toTimeString().slice(0,8);
}

async function post(url, body) {
  try {
    const r = await fetch(url, { method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify(body) });
    return await r.json();
  } catch(e) { toast('Request failed', 'red'); return null; }
}

/* ══════════════════════════════════════════
   INIT
══════════════════════════════════════════ */
updateMqttUi();
updateClock();
wsConnect();                         // connect WebSocket for live updates
pollRelays().then(() => renderSteps());
pollSensors();
setInterval(() => { if (!wsOk) { pollRelays(); pollSensors(); } }, 2500);   // only poll if WS is down
setInterval(updateClock, 1000);
// Refresh elapsed times every 10s even when WS is live
setInterval(() => { sensors.forEach(s => { const el = document.getElementById('selapsed-'+s.id); if(el&&s.last_change_ms>=0) { s.last_change_ms += 10000; el.textContent = fmtElapsed(s.last_change_ms)+' ago'; }}); }, 10000);
setInterval(() => { if(document.getElementById('view-status').classList.contains('active')) fetchStatus(); }, 3000);
