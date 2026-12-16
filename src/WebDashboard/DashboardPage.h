#pragma once
#include <pgmspace.h>

namespace monitor {

const char kDashboardPage[] PROGMEM = R"DASH(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>MPU6050 Monitor</title>
<style>
:root{color-scheme:light;--bg:#eef2f4;--paper:#fff;--line:#dce4e7;--ink:#182731;--muted:#4d636d;--accent:#075c53;--warn:#9b4a14;--x:#087a70;--y:#ad571c;--z:#255a9c}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:14px system-ui,sans-serif}
header{background:#172b35;color:#fff}
.head,main{max-width:1270px;margin:auto;padding:16px 24px}
.head{display:flex;justify-content:space-between;gap:15px;align-items:center;flex-wrap:wrap}
h1{font-size:clamp(22px,4vw,30px);margin:0}h2{font-size:17px;margin:0 0 12px}
.meta,.toolbar,.legend,.chartHead{display:flex;gap:8px 12px;align-items:center;flex-wrap:wrap}
.meta{color:#dbe8ea}.meta span{font-variant-numeric:tabular-nums}
#status{background:#314854;border-radius:5px;padding:4px 8px}
#state{color:#f8d0a7}#state.ready{color:#b6f2df}.muted,small,dt,th{color:var(--muted)}
.warning{color:var(--warn)}
.cards{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:10px}
section,.card,details{background:var(--paper);border:1px solid var(--line);border-radius:8px;min-width:0}
.card,section{padding:14px}.card strong{display:block;font-size:clamp(23px,4vw,38px);font-weight:650;line-height:1.2;margin:7px 0;white-space:nowrap}
.card small{display:block;line-height:1.4}.cards,section,.details{margin-bottom:12px}
strong,td,dd{font-variant-numeric:tabular-nums}
label.field{display:grid;gap:4px;min-width:0;font-weight:550}
.filters{display:grid;grid-template-columns:minmax(180px,2fr) minmax(90px,1fr) 3fr;gap:10px;align-items:end}
.controls .toolbar{align-self:end}
button,select,input[type=number]{border:1px solid #b9c8cd;border-radius:5px;background:#fff;color:var(--ink);font:inherit;padding:7px 9px;min-height:40px;min-width:0}
button{cursor:pointer;font-weight:600}select,input[type=number]{width:100%}
button.primary{background:var(--accent);color:white;border-color:var(--accent)}
button:disabled{opacity:.52;cursor:default}
:focus-visible{outline:2px solid #177a6f;outline-offset:2px}
#event,#plotState{min-height:19px;margin:8px 0 0}
.chartHead{justify-content:space-between}.chartHead h2{margin:0}.chartHead select{width:auto}
.legend label{cursor:pointer}.x{color:var(--x)}.y{color:var(--y)}.z{color:var(--z)}
canvas{width:100%;height:clamp(185px,29vw,340px);display:block}
.analysis{display:grid;grid-template-columns:1fr 1.1fr;gap:12px}
.referenceInputs{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:8px;margin-bottom:10px}
table{width:100%;table-layout:fixed;border-collapse:collapse;text-align:right;margin-top:7px}
th,td{border-bottom:1px solid var(--line);padding:7px 4px;overflow-wrap:anywhere}
th{font-weight:550}th:first-child,td:first-child{text-align:left;width:42%}
tr:last-child td,tr:last-child th{border-bottom:0}.activeRow{background:#e6f1ee}.stageLabel small{display:block;font-weight:400}
.details{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:8px;align-items:start}
details summary{padding:10px;font-weight:600;cursor:pointer}dl{display:grid;grid-template-columns:1fr auto;gap:6px 8px;padding:0 10px 10px;margin:0}
dd{margin:0;text-align:right;overflow-wrap:anywhere}.testSummary{margin:8px 0}.testSummary p{margin:3px 0}
@media(max-width:950px){.details{grid-template-columns:repeat(3,minmax(0,1fr))}.filters{grid-template-columns:2fr 1fr}.controls .toolbar{grid-column:1/-1}}
@media(max-width:760px){.cards{grid-template-columns:repeat(3,minmax(0,1fr))}.analysis{grid-template-columns:1fr}}
@media(max-width:480px){.head,main{padding:12px}.cards,.details{grid-template-columns:repeat(2,minmax(0,1fr))}.card:last-child{grid-column:1/-1}.card,section{padding:10px}.referenceInputs{grid-template-columns:repeat(2,minmax(0,1fr))}th,td{padding:7px 3px}.stageLabel{font-size:13px}.controls button{flex:1 1 auto}.meta{font-size:13px}}
</style>
</head>
<body>
<header><div class="head">
<div class="meta"><span id="status">Connecting</span><strong id="state">Waiting for data</strong>
<span id="calibration">Gyro —</span><span id="rate">50 Hz target</span><span id="time">Last valid frame —</span></div>
</div></header>
<main>
<div class="cards">
  <div class="card"><small id="xLabel">Roll X (°)</small><strong id="roll">—</strong><small id="relX">Δ Roll —</small></div>
  <div class="card"><small id="yLabel">Pitch Y (°)</small><strong id="pitch">—</strong><small id="relY">Δ Pitch —</small></div>
  <div class="card"><small>Spatial tilt Z (°)</small><strong id="tilt">—</strong><small id="alert" class="warning"></small></div>
  <div class="card"><small>Relative tilt (°)</small><strong id="relative">—</strong><small id="base">Baseline unset</small></div>
  <div class="card"><small>Temperature (°C)</small><strong id="temp">—</strong></div>
</div>
<section class="controls">
  <h2>Measurement controls</h2>
  <div class="filters">
    <label class="field">Filter<select id="mode">
      <option value="0">Raw accelerometer</option><option value="1">Calibrated</option><option value="2">Complementary</option>
      <option value="3">Kalman standalone</option><option value="4">Complementary + Kalman</option>
      <option value="5">Moving average</option><option value="6" selected>Hybrid final</option>
    </select></label>
    <label class="field">DLPF<select id="dlpf"><option value="on">On</option><option value="off">Off</option></select></label>
    <div class="toolbar">
      <button id="setBase" type="button" data-action="baseline">Set baseline</button>
      <button id="clearBase" type="button" data-action="clear">Clear baseline</button>
      <button id="calibrate" type="button" data-action="calibrate">Calibrate</button>
      <button id="cancelCal" type="button" data-action="cancel">Cancel</button>
    </div>
  </div>
  <p id="event" class="muted" role="status"></p>
</section>
<section>
  <div class="chartHead"><h2>Live chart</h2>
    <div class="toolbar"><label>Window <select id="window"><option>30</option><option selected>60</option><option>120</option></select> s</label>
      <button type="button" id="logging" aria-pressed="true">Pause chart</button>
      <button type="button" id="reset">Clear chart</button></div>
  </div>
  <div class="legend">
    <label class="x"><input type="checkbox" data-line="0" checked> <span id="xLegend">Roll X</span></label>
    <label class="y"><input type="checkbox" data-line="1" checked> <span id="yLegend">Pitch Y</span></label>
    <label class="z"><input type="checkbox" data-line="2" checked> Spatial tilt Z</label>
  </div>
  <canvas id="chart" role="img" aria-label="Selected X, Y and Z measurements in degrees over time"></canvas>
  <p id="plotState" class="muted" role="status">Waiting for data</p>
</section>
<div class="analysis">
  <section>
    <h2>Filter comparison</h2>
    <table><thead><tr><th scope="col">Stage / status</th><th scope="col">X (°)</th><th scope="col">Y (°)</th><th scope="col">Z (°)</th></tr></thead>
    <tbody id="stages"></tbody></table>
  </section>
  <section>
    <h2>Accuracy test</h2>
    <form id="accuracyForm">
      <div class="referenceInputs">
        <label class="field">Ref. roll (°)<input id="refX" type="number" min="-75" max="75" step="any"></label>
        <label class="field">Ref. pitch (°)<input id="refY" type="number" min="-75" max="75" step="any"></label>
        <label class="field">Ref. total (°)<input id="refZ" type="number" min="0" max="180" step="any" placeholder="Derived"></label>
        <label class="field">Duration<select id="duration"><option value="30">30 s</option><option value="60" selected>60 s</option></select></label>
      </div>
      <div class="toolbar"><button id="startTest" class="primary" type="submit">Start test</button>
        <button id="stopTest" type="button" data-action="reference-stop">Stop test</button>
        <button id="resetTest" type="button" data-action="reference-reset">Reset results</button>
        <button id="saveTest" type="button" disabled>Download JSON</button></div>
    </form>
    <div class="testSummary"><p id="testStatus">Idle</p><p id="testReference" class="muted"></p></div>
    <table><thead><tr><th scope="col">Metric (°)</th><th id="metricX" scope="col">Roll</th><th id="metricY" scope="col">Pitch</th><th scope="col">Total</th></tr></thead>
    <tbody id="metrics"></tbody></table>
  </section>
</div>
<div class="details">
  <details><summary>Sensor</summary><dl id="sensorDiag"></dl></details>
  <details><summary>Calibration</summary><dl id="calDiag"></dl></details>
  <details><summary>Sampling</summary><dl id="samplingDiag"></dl></details>
  <details><summary>Performance</summary><dl id="perfDiag"></dl></details>
  <details><summary>Data quality</summary><dl id="qualityDiag"></dl></details>
</div>
</main>
<script>
'use strict';
const $ = id => document.getElementById(id);
const text = (id, value) => { $(id).textContent = value; };
const stageNames = Array.from($('mode').options, option => option.textContent);
const empty = [null, null, null];
const rows = stageNames.map(name => {
  const row = $('stages').insertRow(), label = document.createElement('th');
  const status = document.createElement('small');
  label.scope = 'row'; label.className = 'stageLabel'; label.textContent = name;
  label.append(status); row.append(label);
  const values = empty.map(() => row.insertCell());
  return {row, status, values};
});
const metricRows = ['MAE','RMSE','Standard deviation','Peak-to-peak'].map(name => {
  const row = $('metrics').insertRow(), label = document.createElement('th');
  label.scope = 'row'; label.textContent = name; row.append(label);
  return empty.map(() => { const cell = row.insertCell(); cell.textContent = 'N/A'; return cell; });
});
const names = {
  sensorDiag: ['Address','Bus speed','I²C errors'],
  calDiag: ['Gyro bias XYZ (°/s)','Accel scale','Stationary check','Accepted / rejected','Elapsed (s)',
    'Saved gyro','Last interruption','Offline','I²C read failure','Sample gaps',
    'Motion','Invalid gravity','Accel noise','Gyro noise','Sensor data','Timeout','Gyro range','Level reference'],
  samplingDiag: ['Valid / attempted','Dropped / deadline misses','Period min / avg / max (ms)','|Jitter| P95 / P99 (µs)',
    'Startup / not ready','I²C failed / skipped'],
  perfDiag: ['Execution / max (µs)','Latency / max (µs)','Free heap / stack (B)'],
  qualityDiag: ['Accepted for statistics','Mean / RMS (°)','SD / P–P (°)','Trend (°/h)']
};
const diagnostics = Object.fromEntries(Object.entries(names).map(([id, labels]) => [id, labels.map(name => {
  const label = document.createElement('dt'), value = document.createElement('dd');
  label.textContent = name; value.textContent = '—'; $(id).append(label,value); return value;
})]));
function diag(id, values) { diagnostics[id].forEach((cell,i) => { cell.textContent = values[i]; }); }

const canvas = $('chart'), ctx = canvas.getContext('2d');
const capacity = 960, times = new Float64Array(capacity);
const series = stageNames.map(() => new Float32Array(capacity * 3));
const epochs = stageNames.map(() => new Uint32Array(capacity));
const dlpfHistory = new Uint8Array(capacity), links = new Uint32Array(capacity);
const visibility = [true,true,true], colors = ['#087a70','#ad571c','#255a9c'];
let cursor = 0, count = 0, lastSeq = null, lastUs = 0, transportEpoch = 0;
let logging = true, decimals = 3, pollMs = 125, activeMode = 6, activeDlpf = 4, busy = false;
let baselineConfirmation = false;
let baselineCapturing = false;
let viewSeconds = 60, lastValidAt = null, completedTest = null;
const format = (value, places = decimals, fallback = '—') => Number.isFinite(value) ? value.toFixed(places) : fallback;
const joined = (values, places = decimals) => values.map(v => format(v, places)).join(' / ');

function resetChart() {
  cursor = count = 0; lastSeq = null; draw();
}
function point(s) {
  times[cursor] = s.timeUs / 1e6; dlpfHistory[cursor] = s.dlpf; links[cursor] = transportEpoch;
  s.stages.forEach((stage,i) => {
    epochs[i][cursor] = stage.continuity;
    for (let axis = 0; axis < 3; axis++) {
      const v = stage.valid ? stage.value[axis] : null;
      series[i][3 * cursor + axis] = Number.isFinite(v) ? v : NaN;
    }
  });
  cursor = (cursor + 1) % capacity;
  count = Math.min(count + 1, capacity);
}
function draw() {
  const w = canvas.clientWidth, h = canvas.clientHeight, scale = Math.min(2,window.devicePixelRatio || 1);
  if (!w || !h) return;
  const bw = Math.round(w * scale), bh = Math.round(h * scale);
  if (canvas.width !== bw || canvas.height !== bh) { canvas.width = bw; canvas.height = bh; }
  ctx.setTransform(scale,0,0,scale,0,0); ctx.clearRect(0,0,w,h);
  const left = 60, right = w - 12, top = 12, bottom = h - 35;
  const first = (cursor - count + capacity) % capacity;
  const end = count ? times[(cursor - 1 + capacity) % capacity] : 0;
  const start = end - viewSeconds;
  const values = series[activeMode], continuity = epochs[activeMode];
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < count; i++) {
    const k = (first + i) % capacity;
    if (times[k] < start || dlpfHistory[k] !== activeDlpf) continue;
    for (let axis = 0; axis < 3; axis++) {
      const v = values[3*k + axis];
      if (visibility[axis] && Number.isFinite(v)) { lo = Math.min(lo,v); hi = Math.max(hi,v); }
    }
  }
  if (!Number.isFinite(lo)) { lo = -0.1; hi = 0.1; }
  const pad = Math.max(0.005,(hi-lo)*0.12); lo -= pad; hi += pad;
  const px = t => left + (t-start)*(right-left)/viewSeconds;
  const py = v => bottom - (v-lo)*(bottom-top)/(hi-lo);
  ctx.font = '11px system-ui'; ctx.fillStyle = '#4d636d'; ctx.strokeStyle = '#dce4e7';
  for (let i = 0; i <= 4; i++) {
    const v = lo + (hi-lo)*i/4, y = py(v);
    ctx.fillText(v.toFixed(decimals)+'°',1,y+4);
    ctx.beginPath(); ctx.moveTo(left,y); ctx.lineTo(right,y); ctx.stroke();
    ctx.textAlign = i === 4 ? 'right' : 'left';
    ctx.fillText(String(-viewSeconds + viewSeconds*i/4),px(start+viewSeconds*i/4),bottom+15);
  }
  ctx.textAlign = 'center'; ctx.fillText('Seconds from most recent plotted frame',(left+right)/2,h-3);
  ctx.textAlign = 'left';
  for (let axis = 0; axis < 3; axis++) {
    if (!visibility[axis]) continue;
    ctx.strokeStyle = colors[axis]; ctx.fillStyle = colors[axis]; ctx.lineWidth = 1.6; ctx.beginPath();
    let previous = -1;
    for (let i = 0; i < count; i++) {
      const k = (first + i) % capacity, v = values[3*k+axis], t = times[k];
      if (t < start || dlpfHistory[k] !== activeDlpf || !Number.isFinite(v)) { previous = -1; continue; }
      if (previous >= 0 && continuity[k] === continuity[previous] && links[k] === links[previous] &&
          t-times[previous] <= 0.5) ctx.lineTo(px(t),py(v));
      else { ctx.fillRect(px(t)-1,py(v)-1,2,2); ctx.moveTo(px(t),py(v)); }
      previous = k;
    }
    ctx.stroke(); ctx.lineWidth = 1;
  }
}
function freshness() {
  if (lastValidAt === null) return 'Last valid frame —';
  const ms = Math.max(0,performance.now()-lastValidAt);
  return 'Last valid frame ' + (ms < 1000 ? Math.round(ms) + ' ms ago' : (ms/1000).toFixed(1) + ' s ago');
}
function clearLive(status) {
  text('status',status); text('state','Measurement unavailable'); $('state').classList.remove('ready');
  text('time',freshness()); text('plotState',status);
  for (const id of ['roll','pitch','tilt','relative','temp']) text(id,'—');
  text('relX','Δ Roll —'); text('relY','Δ Pitch —'); text('alert','');
  for (const row of rows) {
    row.status.textContent = status;
    row.values.forEach(cell => { cell.textContent = '—'; });
  }
  transportEpoch++;
}
function accuracy(test) {
  const running = test.status === 'Settling' || test.status === 'Recording';
  completedTest = test.status === 'Complete' || test.status === 'Stopped' ? test : null;
  $('saveTest').disabled = completedTest === null;
  $('stopTest').disabled = !running; $('resetTest').disabled = running;
  for (const id of ['refX','refY','refZ','duration']) $(id).disabled = running;
  const mode = test.status === 'Idle' ? test.defaultMode : test.mode;
  const label = mode === 'relative' ? 'Relative' : 'Absolute';
  text('testStatus',test.status === 'Idle' ? 'Idle · ' + label : test.status + ' · ' + label + ' · ' +
    format(test.elapsed,1) + ' / ' + test.duration + ' s · ' + test.count + ' / ' + test.observed + ' valid');
  if (!running) {
    const limit = mode === 'relative' ? 180 : 75;
    for (const id of ['refX','refY']) { $(id).min = -limit; $(id).max = limit; }
    $('refZ').placeholder = mode === 'relative' ? 'Optional TOPCON Z' : 'Derived';
    $('refZ').title = mode === 'relative'
      ? 'Enter the relative spatial angle from TOPCON. A blank Z leaves its error metrics unavailable.'
      : 'A blank Z can be derived from independent absolute roll and pitch.';
  }
  text('testReference',test.status === 'Idle' ? '' : test.stageName + ' · DLPF ' + (test.dlpf ? 'on' : 'off') +
    (test.withReference ? ' · Ref. ' + joined(test.reference) + '°' + (test.totalInferred ? ' (total derived)' : '')
                        : ' · Stability only'));
  metricRows.forEach((row,m) => row.forEach((cell,axis) => {
    cell.textContent = format(test.metrics[axis][m],decimals,'N/A');
  }));
  return running;
}

function render(s) {
  if (!s.stages) { clearLive(s.status || 'Invalid'); return; }
  decimals = s.displayDecimals; pollMs = s.pollMs;
  if (lastUs && s.timeUs < lastUs) { resetChart(); lastValidAt = null; }
  activeMode = s.mode; activeDlpf = s.dlpf;
  const selected = s.stages[s.mode], values = selected.valid ? selected.value : empty;
  if (!busy) { $('mode').value = String(s.mode); $('dlpf').value = s.dlpf ? 'on' : 'off'; }
  text('status',s.status);
  const waitingGyro = selected.reason === 'Waiting for gyro calibration';
  text('state',selected.state === 'Ready' ? 'Measurement ready' :
    waitingGyro && !s.calibrating ? 'Select an accelerometer mode or calibrate gyro' : selected.reason);
  $('state').classList.toggle('ready',selected.state === 'Ready');
  text('calibration','Gyro ' + s.calibration + (s.calibrating ? ' ' + s.progress.join('/') : '') +
    (s.calibration === 'Timeout' && s.calibrationIssue !== 'Timeout' ? ' · ' + s.calibrationIssue : ''));
  text('rate',(Number.isFinite(s.actualHz) ? format(s.actualHz,1)+' / ' : '') + s.nominalHz+' Hz');
  if (Number.isFinite(s.validAgeMs)) lastValidAt = performance.now()-s.validAgeMs;
  text('time',freshness());
  ['roll','pitch','tilt'].forEach((id,i) => text(id,format(values[i])));
  text('relative',format(s.relative[2])); text('relX','Δ Roll '+format(s.relative[0]));
  text('relY','Δ Pitch '+format(s.relative[1])); text('temp',format(s.temperature,2));
  const capture = s.baselineCapture;
  const source = (s.baselineFallback ? 'Accel-only baseline · ' : 'Baseline · ') + s.baselineSource;
  baselineCapturing = capture.active;
  let baseStatus = !s.baseline ? 'Baseline unset' : s.baselineSelected ? source : 'No baseline for this filter';
  if (capture.active) baseStatus = capture.state + ' · ' + capture.accepted + ' / ' + capture.target;
  if (capture.state === 'Timeout') baseStatus = s.baseline ? 'Capture timed out · baseline kept' : 'Capture timed out';
  if (capture.state === 'Cancelled') baseStatus = s.baseline ? 'Capture cancelled · baseline kept' : 'Capture cancelled';
  text('base',baseStatus);
  text('alert',s.alertAxes ? 'Threshold ' + ['X','Y','Z'].filter((_,i) => s.alertAxes & (1<<i)).join(', ') : '');
  rows.forEach(({row,status,values:cells},i) => {
    const stage = s.stages[i];
    row.classList.toggle('activeRow',i === s.mode);
    status.textContent = stage.reason + (stage.count ? ' · ' + stage.count : '');
    cells.forEach((cell,j) => { cell.textContent = format(stage.valid ? stage.value[j] : null); });
  });
  const d = s.stats, v = d.angles;
  const testing = accuracy(s.accuracy);
  baselineConfirmation = s.baselineConfirmation;
  $('setBase').disabled = !s.baselineAvailable;
  $('clearBase').disabled = testing || (!s.baseline && !baselineCapturing);
  text('clearBase',baselineCapturing ? 'Cancel baseline' : 'Clear baseline');
  $('setBase').title = s.baselineAvailable ? 'Hold still during the capture' : 'Wait until the reference filter is ready';
  $('calibrate').disabled = s.calibrating || testing || baselineCapturing; $('cancelCal').disabled = !s.calibrating;
  $('dlpf').disabled = testing || s.calibrating || baselineCapturing;
  $('startTest').disabled = testing || !s.accuracyAvailable;
  diag('sensorDiag',[d.resources[3] ? '0x'+d.resources[3].toString(16) : '—',format(d.resources[2]/1000,0)+' kHz',format(d.counts[0],0)]);
  diag('calDiag',[joined(s.bias),s.accelConfirmed ? 'Calibrated' : 'Factory',s.calibrationStable ? 'Validated' : 'Pending',
    joined([s.progress[0],s.calibrationRejected],0),format(s.calibrationElapsed,1),
    s.gyroSaved && !s.gyroConfirmed ? 'Unverified this boot' : '—',s.calibrationIssue,...s.calibrationCounts.map(v => format(v,0))]);
  diag('samplingDiag',[joined(d.counts.slice(3),0),joined([d.counts[1],d.counts[2]],0),
    joined(d.periodUs.map(v => v === null ? null : v/1000)),joined(d.jitterUs.slice(2),0),
    joined(d.frameCounts.slice(0,2),0),joined(d.frameCounts.slice(2),0)]);
  diag('perfDiag',[joined(d.timingUs.slice(0,2),0),joined(d.timingUs.slice(2),0),joined(d.resources.slice(0,2),0)]);
  diag('qualityDiag',[format(d.n,0),joined([v[0],v[2]]),joined([v[1],v[5]]),format(v[6])]);
  if (logging && s.seq !== lastSeq) point(s);
  text('plotState',!logging ? 'Chart paused' : !selected.valid ? selected.reason : '');
  lastSeq = s.seq; lastUs = s.timeUs; draw();
}

async function request(url,options = {}) {
  const controller = new AbortController(), timeout = setTimeout(() => controller.abort(),900);
  try {
    const response = await fetch(url,{cache:'no-store',...options,signal:controller.signal});
    return await response.json();
  } finally { clearTimeout(timeout); }
}
async function poll() {
  try { render(await request('/api/snapshot')); }
  catch (_) { clearLive('Disconnected'); }
  finally { setTimeout(poll,pollMs); }
}
async function command(action) {
  if (busy) return;
  busy = true;
  text('event','Sending command…');
  try {
    let result = await request('/api/control',{
      method:'POST',headers:{'Content-Type':'text/plain','X-Monitor-Control':'1'},body:action
    });
    if (result.status === 'queued') {
      const id = result.id;
      text('event','Command queued…');
      for (let i = 0; i < 10 && result.status === 'queued'; i++) {
        if (i) await new Promise(resolve => setTimeout(resolve,170));
        result = await request('/api/command?id='+encodeURIComponent(id));
      }
    }
    text('event',result.status === 'queued' ? 'Command result unavailable' : result.reason);
  } catch (_) { text('event','Command unavailable'); }
  finally { busy = false; }
}

$('mode').addEventListener('change',e => command('mode:'+e.target.value));
$('dlpf').addEventListener('change',e => command('dlpf-'+e.target.value));
$('accuracyForm').addEventListener('submit',e => {
  e.preventDefault();
  const x = $('refX').value,y = $('refY').value,z = $('refZ').value;
  if (x === '' && y === '' && z === '') {
    command('reference-no-angle '+$('duration').value);
    return;
  }
  command(['reference-start',x || 'nan',y || 'nan',$('duration').value,z || 'auto'].join(' '));
});
document.querySelectorAll('[data-action]').forEach(b => b.addEventListener('click',() => {
  if (b.dataset.action === 'clear' && baselineCapturing) command('baseline-cancel');
  else if (b.dataset.action === 'baseline' && baselineConfirmation) {
    if (window.confirm('Gyro bias is unverified. Save an accelerometer-only baseline for this orientation?')) command('baseline-accel');
  } else command(b.dataset.action);
}));
document.querySelectorAll('[data-line]').forEach(i => i.addEventListener('change',() => {
  visibility[Number(i.dataset.line)] = i.checked; draw();
}));
$('logging').addEventListener('click',() => {
  logging = !logging; transportEpoch++;
  text('logging',logging ? 'Pause chart' : 'Resume chart');
  $('logging').setAttribute('aria-pressed',String(logging));
});
$('window').addEventListener('change',e => { viewSeconds = Number(e.target.value); draw(); });
$('reset').addEventListener('click',resetChart);
$('saveTest').addEventListener('click',() => {
  if (!completedTest) return;
  const file = new Blob([JSON.stringify(completedTest,null,2)],{type:'application/json'});
  const url = URL.createObjectURL(file), link = document.createElement('a');
  link.href = url; link.download = 'mpu6050-accuracy.json'; link.click();
  setTimeout(() => URL.revokeObjectURL(url),1000);
});
window.addEventListener('resize',draw);
draw(); poll();
</script>
</body></html>)DASH";

} // namespace monitor
