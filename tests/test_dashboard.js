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
  click() {}
}

async function main() {
  const source = fs.readFileSync(path.join(__dirname,'../src/WebDashboard/DashboardPage.h'),'utf8');
  const script = /<script>([\s\S]+?)<\/script>/.exec(source)[1];
  assert.doesNotMatch(source,/(?:src|href)=["'](?:https?:)?\/\//i);
  const elements = new Map();
  for (const [,id] of source.matchAll(/\bid="([^"]+)"/g)) elements.set(id,new Element());
  const element = id => elements.get(id);
  element('mode').options = Array.from(source.matchAll(/<option value="[0-8]"[^>]*>([^<]+)/g),
    ([,textContent]) => ({textContent}));
  assert.equal(element('mode').options.length,7);
  assert.match(source,/<option value="6" selected>Hybrid final/);
  const canvas = element('chart');
  canvas.clientWidth = 360;
  canvas.clientHeight = 220;
  let lines = 0;
  canvas.getContext = () => new Proxy({}, {get: (_, name) => () => { if (name === 'lineTo') ++lines; }});
  const requests = [], downloads = [];
  let rejectNext = false, allowFallback = false;
  element('setBase').dataset = {action:'baseline'};
  element('clearBase').dataset = {action:'clear'};
  const context = vm.createContext({
    document:{getElementById:element,createElement:() => new Element(),
      querySelectorAll:selector => selector === '[data-action]' ? [element('setBase'),element('clearBase')] : []},
    window:{devicePixelRatio:1,addEventListener:() => {},confirm:() => allowFallback},
    performance:{now:() => 1000},
    setTimeout:() => 0,
    clearTimeout:() => {},
    AbortController,
    Blob,
    URL:{createObjectURL:file => { downloads.push(file); return 'blob:test'; },revokeObjectURL:() => {}},
    fetch:async (url,options) => {
      requests.push({url,options});
      if (options.method === 'POST') return {json:async () => ({id:42,status:'queued'})};
      if (url.startsWith('/api/command?')) return {json:async () => rejectNext
        ? {id:42,status:'rejected',reason:'Wait for a fresh moving-average measurement'}
        : {id:42,status:'applied',reason:'Applied',result:{baseline:true}}};
      return {json:async () => ({status:'Starting'})};
    }
  });
  const run = code => vm.runInContext(code,context);
  run(script);
  await new Promise(resolve => setImmediate(resolve));
  context.frame = {
    status:'Connected',seq:10,timeUs:1000000,nominalHz:50,actualHz:49.5,validAgeMs:20,
    displayDecimals:3,pollMs:125,mode:6,dlpf:4,baseline:true,baselineSelected:true,
    baselineCapture:{state:'Complete',active:false,accepted:250,target:250},baselineAvailable:true,baselineSource:'Hybrid final',
    accuracyAvailable:true,progress:[2000,2000],
    alertAxes:5,temperature:27.4,relative:[0.31,0,0.31],
    stages:Array.from({length:7},() => ({valid:true,state:'Ready',reason:'Ready',value:[1.23,0,1.235],count:10,continuity:0})),
    calibration:'Complete',calibrating:false,accelConfirmed:true,bias:[0.1,-0.1,0.1],
    calibrationIssue:'None',calibrationCounts:Array(11).fill(0),
    accuracy:{status:'Idle',defaultMode:'relative',stage:5,reference:[null,null,null],metrics:Array.from({length:3},() => Array(4).fill(null))},
    stats:{n:10, angles:[1.23,.01,1.23,1.21,1.25,.04,.01], periodUs:[20000,20000,20000],
      jitterUs:[0,0,99,99],timingUs:[200,400,230,430],counts:[0,0,0,90,90],
      resources:[50000,4000,400000,0x68],frameCounts:[0,0,0,0]}
  };
  run('render(frame)');
  assert.equal(element('roll').textContent,'1.230');
  assert.equal(element('pitch').textContent,'0.000');
  assert.equal(element('relative').textContent,'0.310');
  assert.equal(element('time').textContent,'Last valid frame 20 ms ago');
  assert.equal(element('metrics').cells[0].cells[1].textContent,'N/A');
  assert.match(element('testStatus').textContent,/Idle · Relative/);
  assert.match(source, /id="refX"[^>]*min="-180" max="180"/);
  assert.equal(element('refY').max,180);
  assert.equal(run('count'),1);

  run('render(frame)');
  assert.equal(run('count'),1);
  lines = 0;
  run('frame.seq++; frame.timeUs += 125000; render(frame)');
  assert.equal(lines,8); // Five grid lines and three connected series.
  lines = 0;
  run('frame.seq++; frame.timeUs += 125000; frame.stages[6].continuity++; render(frame)');
  assert.equal(lines,8); // The next visible point starts a separate segment.
  run("frame.seq++; frame.timeUs += 125000; Object.assign(frame.stages[6],{valid:false,state:'Waiting',reason:'Waiting for gyro calibration',value:[0,0,0]}); render(frame)");
  assert.equal(element('roll').textContent,'—');
  assert.equal(element('plotState').textContent,'Waiting for gyro calibration');
  const retained = run('count');
  run('frame.mode = 5; render(frame)');
  assert.equal(run('count'),retained);
  assert.match(element('base').textContent,/Hybrid final/);
  assert.equal(element('roll').textContent,'1.230');
  element('logging').handlers.click();
  run('frame.seq++; render(frame)');
  assert.equal(run('count'),retained);
  element('logging').handlers.click();
  run('for (let i=0;i<1000;++i) {frame.seq++; frame.timeUs+=125000; render(frame)}');
  assert.equal(run('count'),960);
  element('reset').handlers.click();
  assert.equal(run('count'),0);
  run("frame.mode = 6; frame.seq++; frame.timeUs += 125000; frame.accuracy.defaultMode = 'absolute'; " +
      "Object.assign(frame.stages[6],{valid:true,state:'Limited',reason:'Axis undefined',value:[null,90,90]}); render(frame)");
  assert.equal(element('roll').textContent,'—');
  assert.equal(element('pitch').textContent,'90.000');
  assert.equal(element('tilt').textContent,'90.000');
  assert.equal(element('setBase').disabled,false);
  assert.equal(element('startTest').disabled,false);
  assert.equal(element('refY').max,90);
  assert.equal(run('count'),1);

  await run("command('baseline')");
  const request = requests.at(-2);
  assert.equal(request.url,'/api/control');
  assert.equal(request.options.headers['X-Monitor-Control'],'1');
  assert.equal(request.options.body,'baseline');
  assert.equal(requests.at(-1).url,'/api/command?id=42');
  assert.equal(element('event').textContent,'Applied');
  rejectNext = true;
  await run("command('baseline')");
  assert.equal(element('event').textContent,'Wait for a fresh moving-average measurement');
  run('frame.baselineConfirmation = true; render(frame)');
  const beforeConfirm = requests.length;
  element('setBase').handlers.click();
  assert.equal(requests.length,beforeConfirm);
  allowFallback = true;
  rejectNext = false;
  element('setBase').handlers.click();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(requests.at(-2).options.body,'baseline-accel');
  run("frame.baselineCapture = {state:'Collecting',active:true,accepted:41,target:250}; render(frame)");
  assert.match(element('base').textContent,/41 \/ 250/);
  element('clearBase').handlers.click();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(requests.at(-2).options.body,'baseline-cancel');
  run("frame.baselineCapture = {state:'Timeout',active:false,accepted:41,target:250}; render(frame)");
  assert.match(element('base').textContent,/baseline kept/);

  run("frame.accuracy = {status:'Recording',mode:'relative',stage:5,stageName:'Moving average',elapsed:2,duration:30,count:15,observed:16,dlpf:4,reference:[1,2,2.24],totalInferred:true,withReference:true,baseline:{capturedUs:42},metrics:[[1.5,1.581,null,3],[3,3.162,null,6],[1,1.118,null,1]]}; render(frame)");
  assert.match(element('testStatus').textContent,/15 \/ 16 valid/);
  assert.match(element('testStatus').textContent,/Relative/);
  assert.match(element('testReference').textContent,/total derived/);
  assert.equal(element('metrics').cells[0].cells[1].textContent,'1.500');
  assert.equal(element('metrics').cells[1].cells[3].textContent,'1.118');
  assert.equal(element('saveTest').disabled,true);
  run("frame.accuracy.status = 'Complete'; render(frame)");
  element('saveTest').handlers.click();
  const exported = JSON.parse(await downloads[0].text());
  assert.equal(exported.count,15);
  assert.equal(exported.mode,'relative');
  assert.equal(exported.baseline.capturedUs,42);
  run("clearLive('Disconnected')");
  assert.equal(element('roll').textContent,'—');
  assert.equal(element('stages').cells[5].cells[3].textContent,'—');
  assert.equal(element('status').textContent,'Disconnected');
  console.log('Dashboard integration passed: validity, sample freshness, chart gaps and history, command results, accuracy');
}

main().catch(error => { console.error(error); process.exitCode = 1; });
