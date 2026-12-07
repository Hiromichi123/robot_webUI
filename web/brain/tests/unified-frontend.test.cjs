const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const root = path.resolve(__dirname, '../..');
const read = name => fs.readFileSync(path.join(root, name), 'utf8');
const tabs = ['helmet','mission','mission-mgr','avoidance','debug','rosdebug','telemetry'];
for (const page of ['index.html', 'mobile.html']) {
  test(`${page}: unified left views, brain tabs and unique DOM IDs`, () => {
    const html = read(page);
    const ids = [...html.matchAll(/\bid="([^"]+)"/g)].map(m => m[1]);
    assert.equal(new Set(ids).size, ids.length);
    assert.equal(ids.filter(id => id === 'scene').length, 1);
    for (const view of ['simulation','camera','lidar','avoidance','maps']) assert.ok(html.includes(`value="${view}"`));
    assert.match(html, /data-tab-group="brain"/);
    for (const tab of tabs) {
      assert.ok(ids.includes(`brain-${tab}-tab`));
      assert.ok(ids.includes(`brain-${tab}-control-view`));
    }
    assert.equal([...html.matchAll(/<script(?=[^>]*type="module")(?=[^>]*src=)[^>]*>/g)].length, 1);
    assert.ok(!html.includes('<iframe'));
  });
}
test('mobile toolbar relocation anchors to the direct tab wrapper, not nested tab lists', () => {
  const source = read('mobile.html');
  assert.match(source, /var tabs = panel\.querySelector\('\.control-tabs-wrap'\)/);
  assert.doesNotMatch(source, /var tabs = panel\.querySelector\('\.control-tabs'\);\s*if \(tools && tabs[^\n]*panel\.insertBefore\(tools, tabs\)/);
  assert.ok(!source.includes("stage.appendChild(el)"));
});
test('all migrated browser modules parse as strict ESM, including scene identifiers', () => {
  const {spawnSync} = require('node:child_process');
  const files = ['js/main.js','brain/brain-shell.js', ...fs.readdirSync(path.join(root,'brain/js')).filter(name => /\.(js|mjs)$/.test(name)).map(name => 'brain/js/' + name)];
  for (const name of files) {
    const result = spawnSync(process.execPath, ['--input-type=module','--check'], {input:read(name), encoding:'utf8'});
    assert.equal(result.status, 0, `${name}: ${result.stderr}`);
    assert.doesNotMatch(read(name), /\b(?:let|const|var|function)\s+brain-/);
  }
});
test('brain module imports exist and use exactly one cached sensor transport', () => {
  const imports = new Map();
  for (const file of fs.readdirSync(path.join(root, 'brain/js'))) {
    if (!/\.(js|mjs)$/.test(file)) continue;
    const source = read('brain/js/' + file);
    for (const m of source.matchAll(/from\s*['"](\.\/[^'"]+)['"]/g)) {
      const [target, query] = m[1].split('?');
      assert.ok(fs.existsSync(path.join(root, 'brain/js', target)), `${file}: ${target}`);
      if (!imports.has(target)) imports.set(target, new Set());
      imports.get(target).add(query || '');
    }
    assert.ok(!source.includes("from './main.js"));
  }
  for (const [name, versions] of imports) assert.equal(versions.size, 1, `${name} has duplicate module instances`);
  assert.deepEqual([...imports.get('./ros-bridge.js')], ['v=2026110303']);
  assert.ok(!read('brain/js/ros-bridge.js').includes('advertise('));
  // 单连接方案:brain 不再直连 9090,而是复用上层原生桥的同一条 /ws
  assert.match(read('brain/js/ros-bridge.js'), /\.\.\/\.\.\/js\/ros-bridge\.js\?v=2026110303/);
  assert.doesNotMatch(read('brain/js/ros-bridge.js'), /wss?:\/\/[^'"]*9090/);
  // roslib.min.js 已由纯 ESM 协议客户端替代,页面不再加载
  assert.ok(!read('index.html').includes('roslib.min.js'));
  assert.ok(!read('mobile.html').includes('roslib.min.js'));
});
test('existing native main has brain group and no second simulation entrypoint', () => {
  const main = read('js/main.js');
  assert.match(main, /brain: BRAIN_TABS/);
  assert.match(main, /setBrainTab\(tab\)/);
  assert.match(main, /const simTabActive = isSimulationVisible\(\)/);
  assert.equal((main.match(/initBrainShell\(\)/g) || []).length, 1);
  assert.match(read('service-worker.js'), /v70-single-ws-20261103/);
});
test('viewport switching independently controls all left visual subscriptions', () => {
  const nodes = new Map(), calls = [];
  function node(id) { return {id, dataset:{}, hidden:false, value:'', classList:{toggle(){}}, addEventListener(){}}; }
  nodes.set('.viewport', node('root')); nodes.set('#unified-visual-select', node('select'));
  const visuals = ['camera','lidar','avoidance','maps'].map(name => Object.assign(node(name), {dataset:{brainVisual:name}}));
  const panels = tabs.map(name => Object.assign(node(name), {dataset:{brainPanel:name}}));
  const noop = () => {};
  const c = {document:{querySelector:s => nodes.get(s), querySelectorAll:s => s==='[data-brain-visual]'?visuals:panels, body:{classList:{toggle:noop}}}, localStorage:{setItem:noop}, window:{dispatchEvent:noop}, Event:class {},
    setCameraViewVisible:v=>calls.push(['camera',v]), setLidarViewVisible:v=>calls.push(['lidar',v]), setMapViewVisible:v=>calls.push(['maps',v]),
    setHelmetViewVisible:noop,setMissionViewVisible:noop,setMissionMgrViewVisible:noop,setGotoTuningVisible:noop,setAvoidanceViewVisible:noop,setDebugViewVisible:noop,setCameraTelemetryVisible:noop,setLidarTelemetryVisible:noop,setSensorWavesVisible:noop,onRosDebugTabShown:noop};
  vm.createContext(c);
  const source = read('brain/brain-shell.js').replace(/^import .*;$/gm, '').replace(/^export /gm, '');
  vm.runInContext(source + '\nglobalThis.api={showUnifiedVisual,isSimulationVisible,setBrainTab};', c);
  c.api.showUnifiedVisual('camera');
  assert.equal(c.api.isSimulationVisible(), false);
  assert.equal(visuals.find(n=>n.id==='camera').hidden, false);
  c.api.showUnifiedVisual('maps');
  assert.equal(visuals.find(n=>n.id==='camera').hidden, true);
  assert.deepEqual(calls.slice(-3), [['camera',false],['lidar',false],['maps',true]]);
  c.api.showUnifiedVisual('simulation'); assert.equal(c.api.isSimulationVisible(), true);
  c.api.setBrainTab('brain-mission'); assert.equal(panels.find(n=>n.id==='mission').hidden, false);
  c.api.setBrainTab('movement'); assert.ok(panels.every(n=>n.hidden));
});
test('sensor transport reuses the single native /ws connection', async () => {
  const topics = [];
  let nativeStatusCb = null, rbStatusCb = null;
  let nativeStatus = 'offline';
  class Ros { constructor() { this.isConnected = false; } close() { this.closed = true; } }
  class Topic {
    constructor(options) { this.options = options; topics.push(this); }
    subscribe(fn) { this.callback = fn; }
    unsubscribe() { this.off = true; }
  }
  const c = {
    ROSLIB: { Ros, Topic },
    NATIVE_ROS_URL_DEFAULT: 'ws://192.168.8.137/ws',
    getNativeStatusSnapshot: () => ({ connectionStatus: nativeStatus }),
    addNativeStatusListener: fn => { nativeStatusCb = fn; },
    addRbStatusListener: fn => { rbStatusCb = fn; },
    Map, Set, Promise, Error,
  };
  vm.createContext(c);
  vm.runInContext(read('brain/js/ros-bridge.js').replace(/^import .*;$/gm,'').replace(/^export /gm,'')+'\nglobalThis.api={connectRos,disconnectRos,setCameraChannel,setLidarEnabled,setCameraTelemetryEnabled,getRosClient,getStatusSnapshot};',c);
  const { api } = c;
  api.setCameraChannel('infra1'); api.setLidarEnabled(true); api.setCameraTelemetryEnabled(true);
  // 原生离线时 connectRos 只进入 connecting,不建订阅(数据必须由同一条 /ws 承载)
  const pending = api.connectRos();
  assert.equal(api.getStatusSnapshot().connectionStatus, 'connecting');
  assert.equal(topics.length, 0);
  // 原生上线 → 附加协议客户端并发出订阅;rb_status up → online
  nativeStatus = 'online'; nativeStatusCb({ connectionStatus: 'online' });
  assert.ok(topics.some(t => t.options.name === '/camera/camera/infra1/image_rect_raw'));
  assert.ok(topics.some(t => t.options.name === '/livox/imu'));
  rbStatusCb('up'); await pending;
  assert.equal(api.getStatusSnapshot().connectionStatus, 'online');
  assert.ok(api.getRosClient());
  // 相机关通道退订旧订阅;断开只退订释放客户端,不动共享的原生连接
  api.setCameraChannel(null); assert.ok(topics.find(t => t.options.name.includes('infra1')).off);
  api.disconnectRos(); assert.ok(topics.every(t => t.off)); assert.equal(api.getRosClient(), null);
  assert.equal(api.getStatusSnapshot().connectionStatus, 'offline');
  // 重连:原生仍在线且上游仍存活(rb_status 不变) → 直接 online
  const retry = api.connectRos(); await retry;
  assert.equal(api.getStatusSnapshot().connectionStatus, 'online');
});
