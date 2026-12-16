#pragma once
#include <pgmspace.h>

namespace monitor {

const char kDashboardPage[] PROGMEM = R"DASH(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>MPU6050 Inclination Monitor</title>
<style>
:root{color-scheme:dark;--bg:#11171c;--panel:#1a232b;--line:#33424c;--text:#edf3f6;--quiet:#a9bac6;--accent:#73dfcb;--warn:#ffc978;--x:#73dfcb;--y:#f0ad6e;--z:#9dbbff}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font:15px system-ui,sans-serif}
main{max-width:1320px;margin:auto;padding:24px}
header,.toolbar,.legend,.signals{display:flex;align-items:center;flex-wrap:wrap;gap:12px}
header{justify-content:space-between;border-bottom:1px solid var(--line);padding-bottom:18px;margin-bottom:20px}
h1{font-size:clamp(21px,3vw,32px);margin:0}h2{font-size:16px;margin:0 0 12px}
.meta,.hint,dt,th{color:var(--quiet)}.meta{display:flex;gap:12px;flex-wrap:wrap;align-items:center}
#status{border:1px solid var(--line);padding:4px 10px;border-radius:6px;color:var(--warn)}
#status.good{color:var(--accent)}.warning{color:var(--warn)}
.cards{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:10px;margin-bottom:12px}
.card,section{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:14px;min-width:0}
.card strong{display:block;font-size:clamp(20px,3vw,32px);margin:4px 0;font-weight:600}
.card small{color:var(--quiet);display:block}
.mono,.card strong,td,dd{font-variant-numeric:tabular-nums}
.toolbar{gap:8px;margin:12px 0}.toolbar label{display:flex;gap:7px;align-items:center}
button,select{font:inherit;color:var(--text);background:#24313a;border:1px solid #455763;border-radius:6px;min-height:38px;padding:6px 10px}
button{cursor:pointer}button:hover,select:hover{border-color:var(--accent)}
button:focus-visible,select:focus-visible,input:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
button:disabled{opacity:.65;cursor:default}.grow{flex:1}
canvas{width:100%;height:clamp(210px,32vw,350px);display:block;margin-top:6px}
.legend label{cursor:pointer}.legend input{vertical-align:middle}.x{color:var(--x)}.y{color:var(--y)}.z{color:var(--z)}
.details{display:grid;grid-template-columns:.9fr 1.1fr;gap:12px;margin-top:12px}
table{width:100%;border-collapse:collapse;text-align:right}
th:first-child,td:first-child{text-align:left}td,th{border-bottom:1px solid var(--line);padding:7px 4px}th{font-weight:500}
tr:last-child td{border:0}.mode-current td{color:var(--accent)}
dl{display:grid;grid-template-columns:1fr auto;gap:7px 12px;margin:0}dd{margin:0;text-align:right;overflow-wrap:anywhere}
.signals{min-height:22px;gap:8px 16px;margin:8px 0 0}
@media(max-width:850px){.cards{grid-template-columns:repeat(3,minmax(0,1fr))}.details{grid-template-columns:1fr}}
@media(max-width:520px){main{padding:12px}.cards{grid-template-columns:repeat(2,minmax(0,1fr))}.card,section{padding:10px}.meta{font-size:13px}td,th{font-size:13px}.toolbar label{max-width:100%}select{max-width:100%}.grow{display:none}}
</style>
</head>
<body>
<main>
<header>
  <h1>MPU6050 Inclination Monitor</h1>
  <div class="meta mono"><span id="status" role="status">Connecting</span><span id="rate">50 Hz target</span><span id="time">Last update —</span></div>
</header>
<div class="cards">
  <div class="card"><small id="xLabel">Roll X (°)</small><strong id="roll">—</strong><small id="relX">Δ Roll —</small></div>
  <div class="card"><small id="yLabel">Pitch Y (°)</small><strong id="pitch">—</strong><small id="relY">Δ Pitch —</small></div>
  <div class="card"><small>Total Spatial Tilt Z (°)</small><strong id="tilt">—</strong></div>
  <div class="card"><small>Relative Spatial Tilt (°)</small><strong id="relative">—</strong><small id="base">Baseline unset</small></div>
  <div class="card"><small>MPU6050 Temperature (°C)</small><strong id="temp">—</strong></div>
</div>
<section aria-labelledby="chart-title">
  <h2 id="chart-title">Live inclination</h2>
  <div class="legend">
    <label class="x"><input type="checkbox" data-line="0" checked> <span id="xLegend">Roll X</span></label>
    <label class="y"><input type="checkbox" data-line="1" checked> <span id="yLegend">Pitch Y</span></label>
    <label class="z"><input type="checkbox" data-line="2" checked> Total tilt Z</label>
  </div>
  <canvas id="chart" role="img" aria-label="Real-time chart of Roll X, Pitch Y and total tilt in degrees against time since boot">Read the latest measurements above.</canvas>
  <div class="toolbar">
    <button type="button" id="logging" aria-pressed="true">Stop logging</button>
    <button type="button" id="reset">Reset chart</button>
    <label>Filter <select id="mode">
      <option value="0">Raw</option><option value="1">Calibrated</option><option value="2">Complementary</option>
      <option value="3">Kalman standalone</option><option value="4">Complementary + Kalman</option>
      <option value="5" selected>Complementary + Kalman + Moving Average</option>
      <option value="6">Paper small-angle hybrid</option><option value="7">Experimental median hybrid</option>
      <option value="8">Experimental temperature hybrid</option>
    </select></label>
    <label>DLPF <select id="dlpf"><option value="on">On</option><option value="off">Off</option></select></label>
  </div>
  <div class="toolbar">
    <button type="button" data-action="baseline">Set baseline</button>
    <button type="button" data-action="clear">Clear baseline</button>
    <button type="button" data-action="calibrate">Start calibration</button>
    <button type="button" data-action="cancel">Cancel calibration</button>
  </div>
  <div class="signals hint"><span id="calibration"></span><span class="warning" id="alert"></span><span class="warning" id="event" role="status"></span></div>
</section>
<div class="details">
  <section aria-labelledby="comparison-title">
    <h2 id="comparison-title">Filter comparison</h2>
    <table><thead><tr><th scope="col">Stage</th><th scope="col">X (°)</th><th scope="col">Y (°)</th><th scope="col">Z (°)</th></tr></thead><tbody id="stages"></tbody></table>
  </section>
  <section aria-labelledby="diagnostics-title">
    <h2 id="diagnostics-title">Diagnostics</h2>
    <dl id="diagnostics"></dl>
  </section>
</div>
</main>
<script>
'use strict';
const $ = id => document.getElementById(id);
const stageNames = ['Raw Accelerometer','Calibrated','Complementary','Kalman Standalone',
  'Complementary + Kalman','Moving Average','Paper Small-angle (paper X/Y)','Median Hybrid','Temperature Hybrid'];
const rows = stageNames.map(name => {
  const row = $('stages').insertRow();
  const label = document.createElement('th');
  label.scope = 'row';
  label.textContent = name;
  row.append(label);
  for (let i = 0; i < 3; ++i) row.insertCell().textContent = '—';
  return row;
});
const diagnosticNames = ['Valid sensor reads / attempts','Stage samples (Z)','Mean / RMS (°)',
  'Standard deviation (°)','Min / max (°)','Peak-to-peak (°)','Trend (°/h)',
  'Gyroscope bias XYZ (°/s)','Period min / mean / max (ms)','Jitter / SD (µs)',
  '|Jitter| P95 / P99 (µs)','Execution / max (µs)','Release-to-result / max (µs)',
  'Deadline misses / dropped','I²C errors','I²C clock / address','Free heap / sample stack (B)','Reference capture'];
const diagnostics = diagnosticNames.map(name => {
  const label = document.createElement('dt'), value = document.createElement('dd');
  label.textContent = name;
  value.textContent = '—';
  $('diagnostics').append(label, value);
  return value;
});

const canvas = $('chart'), ctx = canvas.getContext('2d');
const capacity = 480, times = new Float64Array(capacity);
const series = Array.from({length: 3}, () => new Float32Array(capacity));
const visibility = [true,true,true], colors = ['#73dfcb','#f0ad6e','#9dbbff'];
let cursor = 0, count = 0, lastSeq = null, lastUs = 0, lineBreak = false, logging = true;
let decimals = 3, pollMs = 125, activeMode = 5, activeDlpf = null, pending = null;
const empty = [null, null, null];
const format = (value, places = decimals) => Number.isFinite(value) ? value.toFixed(places) : '—';
const text = (id, value) => { $(id).textContent = value; };
const joined = (values, places = decimals) => values.map(v => format(v, places)).join(' / ');

function resetChart() {
  cursor = count = 0;
  lastSeq = null;
  lineBreak = false;
  draw();
}

function point(t, values) {
  times[cursor] = t;
  for (let i = 0; i < 3; i++) series[i][cursor] = Number.isFinite(values[i]) ? values[i] : NaN;
  cursor = (cursor + 1) % capacity;
  count = Math.min(count + 1, capacity);
}

function draw() {
  const w = canvas.clientWidth, h = canvas.clientHeight, scale = window.devicePixelRatio || 1;
  if (!w || !h) return;
  const bw = Math.round(w * scale), bh = Math.round(h * scale);
  if (canvas.width !== bw || canvas.height !== bh) { canvas.width = bw; canvas.height = bh; }
  ctx.setTransform(scale, 0, 0, scale, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const left = 62, right = w - 12, top = 14, bottom = h - 37;
  const first = (cursor - count + capacity) % capacity;
  const end = count ? times[(cursor - 1 + capacity) % capacity] : 0;
  const start = count ? Math.min(times[first], end - 5) : -5;
  let low = Infinity, high = -Infinity;
  for (let a = 0; a < 3; a++) {
    if (!visibility[a]) continue;
    for (let i = 0; i < count; i++) {
      const v = series[a][(first + i) % capacity];
      if (Number.isFinite(v)) { low = Math.min(low, v); high = Math.max(high, v); }
    }
  }
  if (!Number.isFinite(low)) { low = -0.1; high = 0.1; }
  const pad = Math.max(0.005, (high - low) * 0.12);
  low -= pad; high += pad;
  const py = v => bottom - (v - low) * (bottom - top) / (high - low);
  const px = t => left + (t - start) * (right - left) / Math.max(end - start, 1);
  ctx.font = '11px system-ui';
  ctx.fillStyle = '#a9bac6';
  ctx.strokeStyle = '#33424c';
  for (let i = 0; i <= 4; i++) {
    const v = low + (high - low) * i / 4, y = py(v);
    ctx.fillText(v.toFixed(decimals) + '°', 1, y + 4);
    ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(right, y); ctx.stroke();
    const t = start + (end - start) * i / 4, x = px(t);
    if (t >= 0 && count) {
      ctx.textAlign = i === 4 ? 'right' : 'left';
      ctx.fillText(t.toFixed(1), x, bottom + 16);
      ctx.textAlign = 'left';
    }
  }
  ctx.textAlign = 'center';
  ctx.fillText('Time since boot (s)', (left + right) / 2, h - 3);
  ctx.textAlign = 'left';
  for (let a = 0; a < 3; a++) {
    if (!visibility[a]) continue;
    ctx.strokeStyle = colors[a]; ctx.lineWidth = 1.6; ctx.beginPath();
    let previous = false;
    for (let i = 0; i < count; i++) {
      const k = (first + i) % capacity, v = series[a][k];
      if (!Number.isFinite(v)) { previous = false; continue; }
      if (previous) ctx.lineTo(px(times[k]), py(v));
      else ctx.moveTo(px(times[k]), py(v));
      previous = true;
    }
    ctx.stroke(); ctx.lineWidth = 1;
  }
}

function clearLive(status) {
  text('status', status);
  $('status').classList.remove('good');
  for (const id of ['roll','pitch','tilt','relative','temp']) text(id, '—');
  text('relX', 'Δ Roll —'); text('relY', 'Δ Pitch —');
  text('time', 'Last update —'); text('base', 'Baseline —'); text('calibration', '');
  text('alert', '');
  for (const row of rows) for (let i = 1; i <= 3; i++) row.cells[i].textContent = '—';
  for (const value of diagnostics) value.textContent = '—';
  lineBreak = true;
}

function render(s) {
  if (!s.stages) { clearLive(s.status || 'Invalid'); return; }
  decimals = s.displayDecimals;
  pollMs = s.pollMs;
  if (s.mode !== activeMode || (activeDlpf !== null && s.dlpf !== activeDlpf) ||
      (lastUs && s.timeUs < lastUs)) resetChart();
  activeMode = s.mode; activeDlpf = s.dlpf;
  $('mode').value = String(s.mode);
  $('dlpf').value = s.dlpf ? 'on' : 'off';
  const xName = s.mode === 6 ? 'Paper X' : 'Roll X', yName = s.mode === 6 ? 'Paper Y' : 'Pitch Y';
  text('xLabel', xName + ' (°)'); text('yLabel', yName + ' (°)');
  text('xLegend', xName); text('yLegend', yName);
  text('status', s.status);
  $('status').classList.toggle('good', s.status === 'Connected');
  const d = s.stats, v = d.angles;
  const rate = d.periodUs[1] ? (1000000 / d.periodUs[1]).toFixed(1) + ' Hz / ' : '';
  text('rate', rate + s.nominalHz + ' Hz target');
  text('time', 'Last update ' + (s.valid ? (s.timeUs / 1000000).toFixed(2) + ' s' : '—'));
  const values = s.valid ? s.stages[s.mode] : empty;
  ['roll','pitch','tilt'].forEach((id,i) => text(id, format(values[i])));
  text('relative', format(s.relative[2])); text('relX', 'Δ Roll ' + format(s.relative[0]));
  text('relY', 'Δ Pitch ' + format(s.relative[1])); text('temp', format(s.temperature, 2));
  text('base', s.baseline ? 'Baseline set' : 'Baseline unset');
  text('calibration', 'Gyro ' + s.calibration + (s.calibration === 'Collecting'
    ? ' ' + s.progress.join('/') : '') + ' · Accel ' + (s.accelConfirmed ? 'calibrated' : 'factory scale'));
  let flags = s.alertReady && s.alertAxes ? 'Threshold crossed ' +
    ['X','Y','Z'].filter((_, i) => s.alertAxes & (1 << i)).join(', ') : '';
  if (!flags && s.prediction) flags = 'Gyro prediction';
  if (!flags && s.mode === 8 && !s.temperatureApplied) flags = 'Temperature model unavailable';
  text('alert', flags);
  rows.forEach((row, i) => {
    row.classList.toggle('mode-current', i === s.mode);
    s.stages[i].forEach((value, axis) => { row.cells[axis + 1].textContent = format(value); });
  });
  const fields = [joined([d.counts[3], d.counts[4]], 0), format(d.n, 0), joined([v[0],v[2]]),
    format(v[1]), joined([v[3],v[4]]), format(v[5]), format(v[6]), joined(s.bias),
    joined(d.periodUs.map(v => v === null ? null : v / 1000)), joined(d.jitterUs.slice(0,2), 0),
    joined(d.jitterUs.slice(2), 0), joined(d.timingUs.slice(0,2), 0), joined(d.timingUs.slice(2), 0),
    joined([d.counts[2], d.counts[1]], 0), format(d.counts[0], 0),
    format(d.resources[2] / 1000, 0) + ' kHz / ' + (d.resources[3] ? '0x' + d.resources[3].toString(16) : '—'),
    joined(d.resources.slice(0,2), 0), s.reference];
  diagnostics.forEach((value, i) => { value.textContent = fields[i]; });
  if (pending !== null && s.command[0] === pending.ticket) {
    text('event', s.command[1] ? 'Command applied' : 'Command rejected');
    pending = null;
  } else if (pending !== null && performance.now() - pending.time > 3000) {
    text('event', 'Command result unavailable');
    pending = null;
  }
  if (!s.valid && s.seq === lastSeq) lineBreak = true;
  if (logging && s.seq !== lastSeq) {
    if (count && (lineBreak || (lastUs && s.timeUs - lastUs > 500000))) {
      point(s.timeUs / 1000000, empty);
    }
    point(s.timeUs / 1000000, values);
    lineBreak = false;
    draw();
  }
  lastSeq = s.seq; lastUs = s.timeUs;
}

async function poll() {
  const controller = new AbortController(), timeout = setTimeout(() => controller.abort(), 850);
  try {
    const response = await fetch('/api/snapshot', {cache:'no-store',signal:controller.signal});
    render(await response.json());
  } catch (_) {
    clearLive('Disconnected');
  } finally {
    clearTimeout(timeout);
    setTimeout(poll, pollMs);
  }
}

async function command(action) {
  text('event', 'Sending command');
  try {
    const response = await fetch('/api/control', {
      method:'POST', headers:{'Content-Type':'text/plain','X-Monitor-Control':'1'}, body:action
    });
    if (!response.ok) throw Error(response.status);
    pending = {ticket:Number(await response.text()),time:performance.now()};
    text('event', 'Command queued');
  } catch (_) {
    text('event', 'Command unavailable');
  }
}

$('mode').addEventListener('change', e => command('mode:' + e.target.value));
$('dlpf').addEventListener('change', e => command('dlpf-' + e.target.value));
document.querySelectorAll('[data-action]').forEach(button => {
  button.addEventListener('click', () => command(button.dataset.action));
});
document.querySelectorAll('[data-line]').forEach(input => {
  input.addEventListener('change', () => { visibility[Number(input.dataset.line)] = input.checked; draw(); });
});
$('logging').addEventListener('click', () => {
  logging = !logging;
  lineBreak = true;
  $('logging').textContent = logging ? 'Stop logging' : 'Start logging';
  $('logging').setAttribute('aria-pressed', String(logging));
});
$('reset').addEventListener('click', resetChart);
window.addEventListener('resize', draw);
draw(); poll();
</script>
</body></html>)DASH";

} // namespace monitor
