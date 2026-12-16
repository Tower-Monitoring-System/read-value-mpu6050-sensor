'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

class Element {
  constructor() {
    this.cells = [];
    this.textContent = '';
    this.handlers = {};
    this.classes = new Set();
    this.classList = {
      toggle: (name, value) => value ? this.classes.add(name) : this.classes.delete(name),
      remove: name => this.classes.delete(name)
    };
  }
  append(...items) { this.cells.push(...items); }
  insertRow() { const row = new Element(); this.append(row); return row; }
  insertCell() { const cell = new Element(); this.append(cell); return cell; }
  addEventListener(name, callback) { this.handlers[name] = callback; }
  setAttribute(name, value) { this[name] = value; }
}

async function main() {
  const source = fs.readFileSync(path.join(__dirname, '../src/WebDashboard/DashboardPage.h'), 'utf8');
  const script = /<script>([\s\S]+?)<\/script>/.exec(source)[1];
  assert.doesNotMatch(source, /(?:src|href)=["'](?:https?:)?\/\//i);
  const elements = new Map();
  for (const [, id] of source.matchAll(/\bid="([^"]+)"/g)) elements.set(id, new Element());
  const element = id => elements.get(id);
  const canvas = element('chart');
  canvas.clientWidth = 600;
  canvas.clientHeight = 250;
  canvas.getContext = () => new Proxy({}, {get: () => () => {}});
  const requests = [];
  const context = vm.createContext({
    document: {
      getElementById: element,
      createElement: () => new Element(),
      querySelectorAll: () => []
    },
    window: {devicePixelRatio: 1, addEventListener: () => {}},
    performance: {now: () => 1000},
    // Never schedule background polling in the test.
    setTimeout: () => 0,
    clearTimeout: () => {},
    AbortController,
    fetch: async (url, options) => {
      requests.push({url, options});
      if (options.method === 'POST') return {ok: true, text: async () => '42'};
      return {json: async () => ({status: 'Starting'})};
    }
  });
  vm.runInContext(script, context);
  await new Promise(resolve => setImmediate(resolve));

  context.frame = {
    status: 'Connected', seq: 10, timeUs: 1000000, nominalHz: 50, displayDecimals: 3,
    pollMs: 125, mode: 5, dlpf: 4, valid: true, baseline: true, alertReady: true,
    alertAxes: 5, temperature: 27.4, relative: [0.31, 0, 0.31],
    stages: Array.from({length: 9}, () => [1.23, 0.11, 1.235]),
    calibration: 'Complete', accelConfirmed: true, bias: [0.1, -0.1, 0.1], reference: 'Idle',
    command: [0, false],
    stats: {
      n: 10, angles: [1.23, 0.01, 1.23, 1.21, 1.25, 0.04, 0.01],
      periodUs: [20000, 20000, 20000], jitterUs: [0, 0, 99, 99],
      timingUs: [200, 400, 230, 430], counts: [0, 0, 0, 90, 90],
      resources: [50000, 4000, 400000, 0x68]
    }
  };
  vm.runInContext('render(frame)', context);
  assert.equal(element('roll').textContent, '1.230');
  assert.equal(element('relative').textContent, '0.310');
  assert.equal(element('alert').textContent, 'Threshold crossed X, Z');
  assert.equal(element('stages').cells[5].cells[3].textContent, '1.235');
  assert.equal(vm.runInContext('count', context), 1);

  vm.runInContext('render(frame)', context);
  assert.equal(vm.runInContext('count', context), 1);
  element('logging').handlers.click();
  vm.runInContext('frame.seq++; render(frame)', context);
  assert.equal(vm.runInContext('count', context), 1);
  element('logging').handlers.click();
  vm.runInContext('for (let i = 0; i < 500; ++i) {frame.seq++; frame.timeUs += 125000; render(frame)}', context);
  assert.equal(vm.runInContext('count', context), 480);
  element('reset').handlers.click();
  assert.equal(vm.runInContext('count', context), 0);
  vm.runInContext('frame.mode = 6; frame.seq++; render(frame)', context);
  assert.equal(element('xLabel').textContent, 'Paper X (°)');
  assert.equal(element('yLegend').textContent, 'Paper Y');

  await vm.runInContext("command('baseline')", context);
  const request = requests.at(-1);
  assert.equal(request.url, '/api/control');
  assert.equal(request.options.method, 'POST');
  assert.equal(request.options.headers['X-Monitor-Control'], '1');
  assert.equal(request.options.body, 'baseline');
  vm.runInContext('frame.command = [42, true]; render(frame)', context);
  assert.equal(element('event').textContent, 'Command applied');
  vm.runInContext("clearLive('Disconnected')", context);
  assert.equal(element('roll').textContent, '—');
  assert.equal(element('stages').cells[5].cells[3].textContent, '—');
  assert.equal(element('status').textContent, 'Disconnected');
  console.log('Dashboard smoke passed: live values, logging, bounded history, control and disconnect');
}

main().catch(error => { console.error(error); process.exitCode = 1; });
