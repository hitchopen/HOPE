const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const test = require('node:test');
const ts = require('typescript');

// Exercise the actual panel and callbacks without a browser, ROS connection,
// robot, or exported test-only production API. JSX remains a React element tree.
function panelHarness(profile = 'linux', lifecycleState = 'STOPPED', lifecycleBusy = false, field, fieldAgeMs = 0, players = [], extraSnapshot = {}, initialState = {}, worldFrame = 'hope', mocapSource = 'none', tableSide = 'P1') {
  let now = Date.now();
  const state = [];
  let cursor = 0;
  let refCursor = 0;
  const refs = [];
  const savedStates = [];
  const published = [];
  let layoutMounted = false;
  const modules = new Map();
  let api;
  const calls = [];
  const localRequests = [];
  let localRevision = 0;
  let localOffline = false, robotAccepted = true;
  const localFetch = async (url, options) => {
    if(localOffline) throw new Error('local offline');
    if(options.method === 'POST') {
      localRequests.push(url.split('/').pop()); ++localRevision;
      return { status:202, json:async()=>({intent_revision:String(localRevision)}) };
    }
    return {ok:true,text:async()=>JSON.stringify({schema:2,session_id:'unrelated-local-session',
      producer_instance_id:'local-process',intent_revision:String(localRevision),local_stopped:false,
      state:'INVALID',reason:'test',generation:'0',forwarding:false,history_known:false,
      serve_armed:false,striker_bounces:0,receiver_bounces:0})};
  };
  const subscribed = [];
  const config = {
    laptop_wifi_ip: '192.0.2.10', hdu_wifi_ip: '192.0.2.20',
    mdu_internal_ip: '192.0.2.30', motive_ip: '', table_side: tableSide,
    operator_profile: profile, gripper_profile: 'legacy',
    pants_profile: 'v2', mocap_source: mocapSource, vrpn_ip: '', vrpn_port: '3883', vrpn_units: 'mm',
    world_frame: worldFrame ?? '',
  };
  // worldFrame null: a supervisor that predates the selection reports no such field.
  const reported = Object.fromEntries(Object.entries(config).filter(([name]) =>
    name !== 'world_frame' || worldFrame != null));
  const keyboard = require('./shortcutHarness.cjs')();
  keyboard.remove();
  let shortcutCleanup;
  const react = {
    ...require('react'),
    useState(initial) {
      const index = cursor++;
      if (!(index in state)) {
        state[index] = initial === api.EMPTY_CONFIG ? { ...config }
          : initial === api.INITIAL_SNAPSHOT ? {
            ...initial, lifecycleState, lifecycleBusy,
            playerP1: players[0], playerP2: players[1],
            field: field ? { recording: { state: 'OFF', output: '', error: '' }, ...field } : undefined,
            lifecycleConfig: { ...reported },
            lastReceived: { [api.TOPICS.lifecycleState]: Date.now(),
              [api.TOPICS.fieldStatus]: field ? Date.now() - fieldAgeMs : undefined },
            ...extraSnapshot,
          } : initial;
      }
      return [state[index], (value) => {
        state[index] = typeof value === 'function' ? value(state[index]) : value;
      }];
    },
    useRef: (current) => refs[refCursor++] ?? (refs[refCursor - 1] = { current: current === api.INITIAL_SNAPSHOT ? { ...current, lifecycleState, lifecycleBusy, lifecycleConfig: { ...reported }, ...extraSnapshot } : current }),
    useMemo: (callback) => callback(),
    useCallback: (callback) => callback,
    useEffect: (mount,deps) => {
      if (!shortcutCleanup && deps?.includes(keyboard.panel)) shortcutCleanup=mount();
    },
    useLayoutEffect: (callback) => { if (!layoutMounted) { layoutMounted = true; callback(); } },
  };
  function load(source, extra = '') {
    const exports = {};
    const code = ts.transpileModule(source + extra, {
      compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020, jsx: ts.JsxEmit.ReactJSX },
    }).outputText;
    vm.runInNewContext(code, {
      exports, ArrayBuffer, DataView, TextEncoder, AbortController, setTimeout, clearTimeout,
      Date: class extends Date { static now() { return now; } },
      window: { setInterval: () => 0, clearInterval: () => {}, fetch:localFetch, setTimeout: () => 0, clearTimeout:()=>{}, confirm: () => { throw new Error('blocking confirmation interrupts heartbeat'); } },
      require(name) {
        if (name.endsWith('.css')) return {};
        if (name === 'react') return react;
        if (name.startsWith('./')) {
          const sourcePath = ['.ts', '.tsx'].map((extension) =>
            path.join(__dirname, '../src', name + extension)).find(fs.existsSync);
          if (sourcePath) {
            if (!modules.has(sourcePath)) modules.set(sourcePath, load(fs.readFileSync(sourcePath, 'utf8')));
            return modules.get(sourcePath);
          }
        }
        return require(name);
      },
    });
    return exports;
  }
  api = load(fs.readFileSync(path.join(__dirname, '../src/HopeA3Console.tsx'), 'utf8'),
    '\nexport { HopeA3Console, TOPICS, CONFIG_FIELDS, EMPTY_CONFIG, INITIAL_SNAPSHOT, applyMessage, confirmationBlocked };');
  const context = {
    panelElement: keyboard.panel,
    initialState,
    saveState(value) { savedStates.push(value); },
    watch() {},
    subscribe(topics) { subscribed.push(...topics); },
    advertise() {},
    publish(topic, message) { published.push({ topic, message }); },
    async callService(service, payload) {
      calls.push({ service, payload });
      return payload.parameters ? { results: payload.parameters.map(() => ({ successful: true })) } : { success: robotAccepted, message: robotAccepted ? 'ok' : 'rejected' };
    },
  };
  return {
    api, keyboard, calls, subscribed, savedStates, published, localRequests,
    setLocalOffline(value) { localOffline=value; },
    setRobotAccepted(value) { robotAccepted=value; },
    advance(ms) { now += ms; },
    frame(events, didSeek = false) { context.onRender({ currentFrame: events, didSeek }, () => {}); },
    render() { cursor = 0; refCursor = 0; return api.HopeA3Console({ context }); },
  };
}

function elements(node) {
  if (Array.isArray(node)) return node.flatMap(elements);
  if (node == null || typeof node !== 'object') return [];
  return [node, ...elements(node.props?.children)];
}
// 2.0 rows (policy, table side) carry the 1.9 button label as their accessible name.
const button = (tree, name) => elements(tree).find((node) =>
  node.type === 'button' && (node.props.children === name || node.props['aria-label'] === name));

test('operator profile is subscribed and decoded from the supervisor', () => {
  const harness = panelHarness();
  harness.render();
  const topic = '/hope/lifecycle/config/operator_profile';
  assert.ok(harness.subscribed.some((subscription) => subscription.topic === topic));
  for (const profile of ['linux', 'mac']) {
    const snapshot = { lifecycleConfig: {}, lastReceived: {} };
    harness.api.applyMessage(snapshot, { topic, message: { data: profile } }, 123);
    assert.equal(snapshot.lifecycleConfig.operator_profile, profile);
    assert.equal(snapshot.lastReceived[topic], 123);
  }
});

test('Linux/Mac selection submits the selected profile with the current addresses', async () => {
  const harness = panelHarness();
  let tree = harness.render();
  assert.equal(button(tree, 'Linux').props['aria-pressed'], true);
  button(tree, 'Mac').props.onClick();
  tree = harness.render();
  assert.equal(button(tree, 'Mac').props['aria-pressed'], true);
  assert.equal(button(tree, '确认配置').props.disabled, false);
  button(tree, '确认配置').props.onClick();
  await Promise.resolve();
  assert.equal(harness.calls.length, 1);
  assert.equal(harness.calls[0].service, '/hope/lifecycle/apply_config');
  const fields = Object.fromEntries(harness.calls[0].payload.parameters.map((parameter) =>
    [parameter.name, parameter.value.string_value]));
  assert.equal(Object.keys(fields).length, Object.keys(harness.api.CONFIG_FIELDS).length);
  assert.equal(fields.gripper_profile, 'legacy');
  assert.equal(fields.operator_profile, 'mac');
  assert.equal(fields.laptop_wifi_ip, '192.0.2.10');
});

test('missing or unknown profile cannot be confirmed; active or busy sessions lock selection', () => {
  for (const profile of ['', 'windows', 'MAC']) {
    const tree = panelHarness(profile).render();
    assert.equal(button(tree, '确认配置').props.disabled, true);
  }
  for (const [status, busy] of [['RUNNING', false], ['STOPPED', true], ['STARTING', true]]) {
    const tree = panelHarness('linux', status, busy).render();
    assert.equal(button(tree, 'Linux').props.disabled, true);
    assert.equal(button(tree, 'Mac').props.disabled, true);
    assert.equal(button(tree, '确认配置').props.disabled, true);
  }
});

test('table-centre origin takes its side from P1 / P2 and is submitted and locked like the other setup', async () => {
  const harness = panelHarness();
  let tree = harness.render();
  assert.ok(harness.subscribed.some((subscription) => subscription.topic === '/hope/lifecycle/config/world_frame'));
  assert.equal(button(tree, 'HOPE · 桌角原点').props['aria-pressed'], true);
  assert.equal(button(tree, '桌面中心 · HITTER 原点').props['aria-pressed'], false);
  // No separate direction choice: only the two origins are offered.
  for (const name of ['−X 侧', '+X 侧', '−Y 侧', '+Y 侧']) { assert.equal(button(tree, name), undefined); }
  // Each case is one confirmation on a fresh panel: [saved frame, buttons pressed, expected side + frame].
  const submitted = async (savedFrame, presses) => {
    const panel = panelHarness('linux', 'STOPPED', false, undefined, 0, [], {}, {}, savedFrame);
    for (const name of presses) { button(panel.render(), name).props.onClick(); }
    assert.equal(button(panel.render(), '桌面中心 · HITTER 原点').props['aria-pressed'], presses.at(-1) !== 'HOPE · 桌角原点' &&
      (savedFrame !== 'hope' || presses.includes('桌面中心 · HITTER 原点')));
    button(panel.render(), '确认配置').props.onClick();
    await Promise.resolve();
    const fields = Object.fromEntries(panel.calls[0].payload.parameters.map((parameter) =>
      [parameter.name, parameter.value.string_value]));
    assert.equal(Object.keys(fields).length, Object.keys(panel.api.CONFIG_FIELDS).length);
    return [fields.table_side, fields.world_frame];
  };
  // One centre layout for both sides: the receiver turns the world for P2, as it does in HOPE.
  assert.deepEqual(await submitted('hope', ['桌面中心 · HITTER 原点']), ['P1', 'center_xneg']);
  assert.deepEqual(await submitted('hope', ['P2 裤子 · UCB_P2', '桌面中心 · HITTER 原点']), ['P2', 'center_xneg']);
  assert.deepEqual(await submitted('hope', ['桌面中心 · HITTER 原点', 'P2 裤子 · UCB_P2']), ['P2', 'center_xneg']);
  assert.deepEqual(await submitted('center_xneg', ['P2 裤子 · UCB_P2']), ['P2', 'center_xneg']);
  // A layout corrected from the measured position survives a side change and another press of the origin.
  assert.deepEqual(await submitted('center_ypos', ['P2 裤子 · UCB_P2']), ['P2', 'center_ypos']);
  assert.deepEqual(await submitted('center_ypos', ['P2 裤子 · UCB_P2', '桌面中心 · HITTER 原点']), ['P2', 'center_ypos']);
  assert.deepEqual(await submitted('hope', ['P2 裤子 · UCB_P2']), ['P2', 'hope']);
  assert.deepEqual(await submitted('center_xneg', ['HOPE · 桌角原点']), ['P1', 'hope']);
  for (const state of ['STARTING', 'RUNNING']) {
    tree = panelHarness('linux', state, false, undefined, 0, [], {}, {}, 'center_xpos').render();
    for (const name of ['HOPE · 桌角原点', '桌面中心 · HITTER 原点']) {
      assert.equal(button(tree, name).props.disabled, true);
    }
  }
  const unknown = panelHarness('linux', 'STOPPED', false, undefined, 0, [], {}, {}, 'corner').render();
  assert.equal(button(unknown, '确认配置').props.disabled, true);
});

test('a table-centre stream whose axes lie differently is corrected from where the robot stands', async () => {
  // Venue of 2026-12-11: origin at the table centre, Y along the table, robot 0.53 m behind its end on +Y.
  // Read as the default layout (X along the table) that is x = 1.19, y = 1.14: over the table.
  const text = (tree, className) => elements(tree).filter((node) => node.props?.className === className)
    .map((node) => elements(node).map((child) => child.props?.children).filter((value) => typeof value === 'string').join('')).join('|');
  const panel = (frame, x, y, side = 'P1') => {
    const pose = {x, y, receivedAt:Date.now(), sec:1, nanosec:0};
    const field = { mode: 'OPTITRACK', player_positions: { P1: x < 0, P2: x > 2.74, players_x_m: { ['UCB_' + side]: x } } };
    return panelHarness('linux', 'STOPPED', false, field, 0, side === 'P1' ? [pose] : [undefined, pose], {}, {}, frame, 'motive', side);
  };
  const harness = panel('center_xneg', 1.19, 1.1375);
  assert.match(text(harness.render(), 'c-why c-bad'), /UCB_A3 不在 P1 端线后方（x = 1\.19 m/);
  assert.match(text(harness.render(), 'c-why c-bad'), /朝向与当前设置不同/);
  button(harness.render(), '按实测位置校正朝向').props.onClick();
  assert.equal(button(harness.render(), '桌面中心 · HITTER 原点').props['aria-pressed'], true);
  button(harness.render(), '确认配置').props.onClick();
  await Promise.resolve();
  const fields = Object.fromEntries(harness.calls[0].payload.parameters.map((parameter) => [parameter.name, parameter.value.string_value]));
  assert.deepEqual([fields.table_side, fields.world_frame], ['P1', 'center_ypos']);
  // Once corrected the same robot reads 0.53 m behind its end, and the line says so.
  const corrected = panel('center_ypos', -0.53, -0.9425);
  assert.match(text(corrected.render(), 'c-status c-ok'), /UCB_A3 在 P1 端线后方 · x = -0\.53 m · 朝向已按实测位置校正/);
  assert.equal(button(corrected.render(), '按实测位置校正朝向'), undefined);
  // Nothing is offered in the corner frame, or when the position fits no end (beside the table).
  assert.equal(button(panel('hope', 1.19, 1.1375).render(), '按实测位置校正朝向'), undefined);
  assert.equal(button(panel('center_xneg', 1.19, -0.7).render(), '按实测位置校正朝向'), undefined);
});

test('a robot that predates the world-frame selection is neither offered nor sent it', async () => {
  const harness = panelHarness('linux', 'STOPPED', false, undefined, 0, [], {}, {}, null);
  const tree = harness.render();
  assert.equal(button(tree, 'HOPE · 桌角原点'), undefined);
  assert.equal(button(tree, '桌面中心 · HITTER 原点'), undefined);
  assert.equal(button(tree, '确认配置').props.disabled, false);
  button(tree, '确认配置').props.onClick();
  await Promise.resolve();
  const names = harness.calls[0].payload.parameters.map((parameter) => parameter.name);
  assert.equal(names.includes('world_frame'), false);
  assert.equal(names.length, Object.keys(harness.api.CONFIG_FIELDS).length - 1);
});

test('with Motive the selected body is checked against its own end line in both frames', () => {
  const line = (x, frame = 'center_xneg', source = 'motive', side = 'P1') => {
    const field = { mode: 'OPTITRACK', player_positions: { P1: x < 0, P2: x > 2.74, players_x_m: { ['UCB_' + side]: x } } };
    const harness = panelHarness('linux', 'STOPPED', false, field, 0, [], {}, {}, frame, source, side);
    const text = (className, tree = harness.render()) => elements(tree).filter((node) => node.props?.className === className)
      .map((node) => elements(node).map((child) => child.props?.children).filter((value) => typeof value === 'string').join(''))
      .join('|');
    return { bad: text('c-why c-bad'), ok: text('c-status c-ok'), harness, text };
  };
  assert.match(line(-0.6).ok, /UCB_A3 在 P1 端线后方 · x = -0\.60 m/);
  assert.equal(line(-0.6).bad, '');
  assert.match(line(3.34).bad, /UCB_A3 不在 P1 端线后方（x = 3\.34 m，P1 应小于 0）/);
  // Over the table is wrong too: that is what a mocap X axis across the table gives.
  assert.match(line(1.19).bad, /x = 1\.19 m/);
  // P2 stands behind the far end; the receiver turns the world for it.
  assert.match(line(4.64, 'center_xneg', 'motive', 'P2').ok, /UCB_A3 在 P2 端线后方 · x = 4\.64 m/);
  assert.match(line(-1.9, 'center_xneg', 'motive', 'P2').bad, /UCB_A3 不在 P2 端线后方（x = -1\.90 m，P2 应大于 2\.74）/);
  // The HOPE corner frame follows the same rule.
  assert.match(line(-1.9, 'hope').ok, /UCB_A3 在 P1 端线后方/);
  assert.match(line(4.64, 'hope', 'motive', 'P2').ok, /UCB_A3 在 P2 端线后方/);
  assert.match(line(-1.9, 'hope', 'motive', 'P2').bad, /UCB_A3 不在 P2 端线后方/);
  assert.match(line(3.34, 'hope').bad, /UCB_A3 不在 P1 端线后方/);
  // An unconfirmed side change is not judged against the old body.
  const pending = line(-1.9, 'hope');
  button(pending.harness.render(), 'P2 裤子 · UCB_P2').props.onClick();
  assert.equal(pending.text('c-why c-bad'), ''); assert.equal(pending.text('c-status c-ok'), '');
  // With Motive the row is the table end; the pants wording stays for VRPN.
  const shows = (tree, label) => elements(tree).some((node) => [].concat(node.props?.children ?? []).includes(label));
  assert.equal(shows(line(-1.9, 'hope').harness.render(), '本方站位'), true);
  assert.equal(shows(line(-1.9, 'hope').harness.render(), '裤子标识'), false);
  assert.equal(shows(line(-1.9, 'hope', 'vrpn').harness.render(), '裤子标识'), true);
  // VRPN latches the table end from the position by itself.
  assert.equal(line(3.34, 'center_xneg', 'vrpn').bad, '');
  assert.equal(line(3.34, 'hope', 'vrpn').bad, '');
});

test('pants asset buttons ignore table position and lock until STOP', () => {
  for (const [p1, p2] of [[true, false], [false, true], [false, false], [true, true]]) {
    const field = { mode: 'OPTITRACK' };
    const players = [{x:p1 ? -.5 : 1, receivedAt:Date.now(), sec:1, nanosec:0},
      {x:p2 ? 3 : 1, receivedAt:Date.now(), sec:1, nanosec:0}];
    let tree = panelHarness('linux', 'STOPPED', false, field, 0, players).render();
    assert.equal(button(tree, 'P1 裤子 · UCB_P1').props.disabled, false);
    assert.equal(button(tree, 'P2 裤子 · UCB_P2').props.disabled, false);
    for (const state of ['STARTING', 'RUNNING', 'FAILED', 'KILLING']) {
      tree = panelHarness('linux', state, false, field, 0, players).render();
      assert.equal(button(tree, 'P1 裤子 · UCB_P1').props.disabled, true);
      assert.equal(button(tree, 'P2 裤子 · UCB_P2').props.disabled, true);
    }
  }
});

test('pants remain selectable without tracking while stopped, including Kernel', () => {
  for (const players of [[], [{x:-.5, receivedAt:Date.now()-251}, {x:3, receivedAt:Date.now()-251}]]) {
    const tree = panelHarness('linux', 'STOPPED', false, undefined, 0, players).render();
    assert.equal(button(tree, 'P1 裤子 · UCB_P1').props.disabled, false);
    assert.equal(button(tree, 'P2 裤子 · UCB_P2').props.disabled, false);
  }
  const tree = panelHarness('linux', 'STOPPED', false, {mode:'KERNEL'}).render();
  assert.equal(button(tree, 'P1 裤子 · UCB_P1').props.disabled, false);
  assert.equal(button(tree, 'P2 裤子 · UCB_P2').props.disabled, false);
});

test('panel subscribes to raw unrotated player topics and decodes them directly', () => {
  const harness = panelHarness(); harness.render();
  assert.ok(harness.subscribed.some(s => s.topic === harness.api.TOPICS.playerP1));
  assert.ok(harness.subscribed.some(s => s.topic === harness.api.TOPICS.playerP2));
  const snapshot = { lifecycleConfig:{}, lastReceived:{} };
  const message = {header:{frame_id:'hope_table_global', stamp:{sec:1,nanosec:0}},
    pose:{position:{x:3,y:0,z:1},orientation:{x:0,y:0,z:0,w:1}}};
  harness.api.applyMessage(snapshot, {topic:harness.api.TOPICS.playerP2,message}, 100);
  assert.equal(snapshot.playerP2.x, 3);
  harness.api.applyMessage(snapshot, {topic:harness.api.TOPICS.playerP2,message}, 400);
  assert.equal(snapshot.playerP2.receivedAt, 100);
});

test('PASSIVE START and pants selection permit absent position evidence', () => {
  for (const verified of [true, false, undefined]) {
    for (const visible of [true, false]) {
    const players = visible ? [{x:-.5, receivedAt:Date.now(), sec:1, nanosec:0}] : [];
    const field = {mode:'OPTITRACK', player_positions: verified == null ? undefined : {P1:verified, P2:false},
      ball_model_status:{state:'CONFIGURED', configured_model:'ppq004', age_s:0, endpoints:{}}};
    const tree = panelHarness('linux','STOPPED',false,field,0,players,{lifecycleConfigRevision:1,configRuntime:{applied:true,services:[],mocapProcesses:[]},lastReceived:{'/hope/lifecycle/config/status':Date.now(),'/hope/lifecycle/state':Date.now(),'/hope/field/status':Date.now()}}).render();
    assert.equal(button(tree,'P1 裤子 · UCB_P1').props.disabled, false);
    assert.equal(button(tree,'▶ 启动系统').props.disabled, false);
    }
  }
});

test('Foxglove-normalized pose messages enable physical sides and START through the real decoder', () => {
  const decoder = panelHarness().api;
  const snapshot = { lifecycleConfig:{}, lastReceived:{} };
  const now = Date.now();
  for (const [topic, x] of [[decoder.TOPICS.playerP1, -.5], [decoder.TOPICS.playerP2, 3.2]]) {
    decoder.applyMessage(snapshot, {topic, message: {
      header: {frame_id: 'hope_table_global', stamp: {sec: 1793113809, nsec: 720394517}},
      pose: {position: {x, y: 0, z: 1}, orientation: {x: 0, y: 0, z: 0, w: 1}},
    }}, now);
  }
  const field = {mode:'OPTITRACK', player_positions:{P1:true, P2:true},
    ball_model_status:{state:'CONFIGURED', configured_model:'ppq004', age_s:0, endpoints:{}}};
  const tree = panelHarness('linux', 'STOPPED', false, field, 0,
    [snapshot.playerP1, snapshot.playerP2], {lifecycleConfigRevision:51,configRuntime:{applied:true,services:[],mocapProcesses:[]},lastReceived:{'/hope/lifecycle/config/status':Date.now(),'/hope/lifecycle/state':Date.now(),'/hope/field/status':Date.now()}}).render();
  assert.equal(button(tree, 'P1 裤子 · UCB_P1').props.disabled, false);
  assert.equal(button(tree, 'P2 裤子 · UCB_P2').props.disabled, false);
  assert.equal(button(tree, '▶ 启动系统').props.disabled, false);
});

test('automatic stop reason is displayed independently and expires with its Runner boot', () => {
  for (const [boot, age, expected] of [[42,0,true], [43,0,false], [42,1001,false]]) {
    const now=Date.now();
    const tree=panelHarness('linux','RUNNING',false,undefined,0,[], {
      runnerAlive:true, runnerBoot:42,
      mocapSafety:{boot,required:true,fresh:false,stops:1,interrupted:true},
      lastAction:'ENTER_MOTION', lastResult:'APPLIED', lastReason:'MODE_CHANGED',
      lastReceived:{'/hope/runner/alive':now,'/hope/runner/boot_id':now,
        '/hope/runner/mocap_safety_hdu_flat':now-age},
    }).render();
    const text=elements(tree).flatMap(e=>typeof e.props?.children==='string' ? [e.props.children] : []);
    assert.equal(text.some(t=>t.startsWith('已停止：动捕中断')), expected);
    assert.ok(text.includes('ENTER_MOTION → APPLIED / MODE_CHANGED'));
  }
});
test('UInt64 CDR boot ids decode from BigInt without permitting lossy identities', () => {
  const harness=panelHarness();
  const snapshot={lastReceived:{}, lifecycleConfig:{}};
  for (const [wire, expected] of [
    [42, 42], [42n, 42], [2n**52n, 2**52],
    [0n, undefined], [-1n, undefined], [1.5, undefined],
    [2n**52n + 1n, undefined], [2n**60n, undefined],
  ]) {
    harness.api.applyMessage(snapshot,{topic:harness.api.TOPICS.runnerBoot,message:{data:wire}},100);
    assert.equal(snapshot.runnerBoot,expected,`boot ${wire}`);
  }
});

test('decoded UInt64 boot matches the safety packet in the rendered panel', () => {
  const harness=panelHarness();
  for (const boot of [42, 42n]) {
    const now=Date.now();
    const snapshot={lastReceived:{}, lifecycleConfig:{}};
    for (const [topic, data] of [
      [harness.api.TOPICS.runnerAlive, true],
      [harness.api.TOPICS.runnerBoot, boot],
      [harness.api.TOPICS.mocapSafety, [1,42,7,1,1,0,1,1,0,120,1,1,1,0,0]],
    ]) {
      harness.api.applyMessage(snapshot,{topic,message:{data}},now);
    }
    const tree=panelHarness('linux','RUNNING',false,undefined,0,[],snapshot).render();
    const text=elements(tree).flatMap(e=>typeof e.props?.children==='string' ? [e.props.children] : []);
    assert.ok(text.includes('已停止：动捕中断 · 正在受控恢复到 PD_STAND'));
    assert.ok(!text.includes('动捕安全状态不可用'));
  }
});

test('UInt64 flight ids decode exactly and render in the MOTION swing label', () => {
  const harness=panelHarness();
  const snapshot={lastReceived:{}, lifecycleConfig:{}};
  for (const [wire, expected] of [
    [42, 42], [42n, 42], [0n, 0], [9007199254740991n, Number.MAX_SAFE_INTEGER],
    [9007199254740992n, undefined], [9007199254740993n, undefined],
    [18446744073709551615n, undefined],
  ]) {
    harness.api.applyMessage(snapshot,{topic:harness.api.TOPICS.commandFlight,message:{data:wire}},100);
    assert.equal(snapshot.commandFlight,expected,`flight ${wire}`);
  }
  for (const [topic, data] of [
    [harness.api.TOPICS.commandFlight, 42n],
    [harness.api.TOPICS.commandCountdown, .125],
    [harness.api.TOPICS.runnerMode, 'MOTION'],
  ]) {
    harness.api.applyMessage(snapshot,{topic,message:{data}},Date.now());
  }
  const tree=panelHarness('linux','RUNNING',false,undefined,0,[],snapshot).render();
  assert.ok(elements(tree).some(e=>e.props?.detail?.includes('SWING INPUT · AUDIT F42 · 0.13s')));
});

test('shared scalar decoder preserves finite signed floats and rejects invalid values', () => {
  const harness=panelHarness();
  const snapshot={lastReceived:{}, lifecycleConfig:{}};
  for (const [wire, expected] of [
    [-.125, -.125], [0, 0], [1.25, 1.25], [-42n, -42],
    [-9007199254740993n, undefined],
    [NaN, undefined], [Infinity, undefined], [-Infinity, undefined],
    ['42', undefined], [true, undefined], [null, undefined], [undefined, undefined],
  ]) {
    harness.api.applyMessage(snapshot,{topic:harness.api.TOPICS.ntpOffset,message:{data:wire}},100);
    assert.equal(snapshot.ntpOffsetMs,expected,`offset ${wire}`);
  }
});

test('a pruned robot catalog exposes exactly its two receive policies', () => {
  const catalog = ['model137000', 'model159000'];
  const field = {mode:'OPTITRACK', policy_model:catalog[0], policy_catalog:catalog,
    policy_models_age_s:0, policy_models_config_revision:1,
    policy_models:Object.fromEntries(catalog.map(name => [name, {available:true, reason:''}]))};
  const harness = panelHarness('linux','STOPPED',false,field,0,[],{lifecycleConfigRevision:1},{language:'en'});
  const rows = elements(harness.render()).filter(n => n.props?.role === 'option' && n.props?.className === 'c-pol');
  assert.deepEqual(rows.map(row => row.key).sort(), catalog);
  assert.ok(rows.every(row => !row.props.disabled));
});

test('the field catalog offers FT224 209000, FT211 213000, FT200 205000, FT172 199000, FT166 196000, FT158 221000 and FT128 163000 beside FT48 137000 and 14200 Best', () => {
  const catalog = ['model137000', 'model14200best', 'model163000', 'model196000', 'model199000', 'model205000', 'model209000', 'model213000', 'model221000'];
  const field = {mode:'OPTITRACK', policy_model:'model196000', policy_catalog:catalog,
    policy_models_age_s:0, policy_models_config_revision:1,
    policy_models:Object.fromEntries(catalog.map(name => [name, {available:true, reason:''}]))};
  const harness = panelHarness('linux','STOPPED',false,field,0,[],{lifecycleConfigRevision:1},{language:'en'});
  const rows = elements(harness.render()).filter(n => n.props?.role === 'option' && n.props?.className === 'c-pol');
  assert.deepEqual(rows.map(row => row.key).sort(), catalog);
  assert.ok(rows.every(row => !row.props.disabled));
});

 test('legacy field picker offers twenty-one models and gates 23700 on fresh installation and normal play', async () => {
  const best='14200 Best · Serve + receive';
  const harness=panelHarness('linux','STOPPED',false,{mode:'OPTITRACK', policy_model:'model14200best', policy_models_age_s:0, policy_models_config_revision:1, policy_models:{model14200best:{available:true,reason:''}}},0,[],{lifecycleConfigRevision:1},{language:'en'});
  const tree=harness.render();
  const selected=button(tree,best);
  assert.equal(selected.props.disabled,false);
  assert.equal(selected.props['aria-pressed'],true);
  const rows = elements(tree).filter(n => n.props?.role === 'option' && n.props?.className === 'c-pol');
  assert.equal(rows.length, 21);
  assert.equal(button(tree, "FT224 209000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT211 213000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT200 205000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT172 199000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT166 196000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT158 221000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT128 163000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT89 159000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "FT48 137000 · Receive only").props.disabled, true);
  assert.equal(button(tree, "54000 · Receive only").props.disabled, true);
  const mobile = '23700 Mobile · Receive only';
  assert.equal(button(tree,mobile).props.disabled,true);
  const field = {policy_model:'model14200best',policy_models_age_s:0,policy_models_config_revision:1,
    policy_models:{model23700:{available:true,receive_only:true,reason:''}}};
  const renderMobile = mode => panelHarness('linux','STOPPED',false,{...field,mode},0,[],{lifecycleConfigRevision:1},{language:'en'});
  const ready = renderMobile('OPTITRACK');
  button(ready.render(),mobile).props.onClick(); await Promise.resolve();
  assert.match(JSON.stringify(ready.calls.at(-1).payload),/model23700/);
  assert.equal(button(renderMobile('KERNEL').render(),mobile).props.disabled,true);
  selected.props.onClick();
  await Promise.resolve();
  assert.equal(harness.calls.length,1);
  assert.match(JSON.stringify(harness.calls[0].payload),/set_policy_model/);
  assert.match(JSON.stringify(harness.calls[0].payload),/model14200best/);
  const locked=panelHarness('linux','RUNNING',false,{mode:'OPTITRACK'},0,[],{lifecycleConfigRevision:1},{language:'en'}).render();
  assert.equal(button(locked,best).props.disabled,true);
});

test('only a verified installed 14200 Best is selectable, in both normal play and Kernel', () => {
  const best='14200 Best · Serve + receive';
  const installed={model14200best:{available:true,reason:''},model14600:{available:true,reason:''}};
  const render=(field)=>panelHarness('linux','STOPPED',false,{mode:'OPTITRACK',policy_models_age_s:1,policy_models_config_revision:1,policy_models:installed,...field},0,[],{lifecycleConfigRevision:1},{language:"en"}).render();
  assert.equal(button(render({}),best).props.disabled,false);
  for(const field of [{policy_models:undefined},{policy_models_age_s:31},{policy_models_age_s:null},{policy_models_config_revision:2}]) assert.equal(button(render(field),best).props.disabled,true);
  const broken=render({policy_models:{...installed,model14200best:{available:false,reason:'MDU model failed verification'}}});
  assert.equal(button(broken,best).props.disabled,true);
  assert.equal(button(broken,best).props.title,'MDU model failed verification');
  const kernel=render({mode:'KERNEL'});
  assert.equal(button(kernel,best).props.disabled,false);
  assert.equal(button(kernel,'14600'),undefined);
});

test('only 14200 Best is offered in the policy dropdown (operator request 2026-11-18)', () => {
  const best='14200 Best · Serve + receive';
  const text=(tree)=>JSON.stringify(elements(tree).map((n)=>typeof n.props?.children==='string'?n.props.children:''));
  const installed={model14200best:{available:true,reason:''},model19000:{available:true,reason:'',receive_only:true},
    model26500:{available:true,reason:'',receive_only:true},model400:{available:true,reason:''}};
  const harness=panelHarness('linux','STOPPED',false,{mode:'OPTITRACK',policy_model:'model19000',policy_models_age_s:0,policy_models_config_revision:1,policy_models:installed},0,[],{lifecycleConfigRevision:1},{language:'en'});
  const tree=harness.render();
  for (const gone of ['19000 GRU · Receive only','26500 · Receive only','400 · Serve + receive']) {
    assert.equal(elements(tree).some((n)=>n.type==='button'&&JSON.stringify(n.props.children).includes(gone)),false,gone);
  }
  assert.equal(button(tree,best).props.disabled,false);
  button(tree,best).props.onClick();
  assert.deepEqual(JSON.parse(harness.calls.at(-1).payload.parameters[0].value.string_value),{op:'set_policy_model',model:'model14200best'});
  // A model that is no longer offered is still named when the robot reports it.
  assert.match(text(tree),/The robot has 19000 GRU selected/);
});

// Hidden from the dropdown 2026-11-18 (hidden: true in POLICY_ROWS); re-enable when 19000 GRU / 26500 are shown again.
test.skip('19000 GRU is a separate receive-only option next to 14200 Best, never offered in Kernel', () => {
  const gru='19000 GRU · Receive only', best='14200 Best · Serve + receive';
  const text=(tree)=>JSON.stringify(elements(tree).map((n)=>typeof n.props?.children==='string'?n.props.children:''));
  const installed={model14200best:{available:true,reason:''},model19000:{available:true,reason:'',receive_only:true}};
  const render=(field)=>panelHarness('linux','STOPPED',false,{mode:'OPTITRACK',policy_models_age_s:1,policy_models_config_revision:1,policy_models:installed,...field},0,[],{lifecycleConfigRevision:1},{language:'en'}).render();
  const normal=render({policy_model:'model14200best'});
  assert.equal(button(normal,best).props.disabled,false);
  assert.equal(button(normal,gru).props.disabled,false);
  const harness=panelHarness('linux','STOPPED',false,{mode:'OPTITRACK',policy_model:'model14200best',policy_models_age_s:0,policy_models_config_revision:1,policy_models:installed},0,[],{lifecycleConfigRevision:1},{language:'en'});
  button(harness.render(),gru).props.onClick();
  assert.deepEqual(JSON.parse(harness.calls.at(-1).payload.parameters[0].value.string_value),{op:'set_policy_model',model:'model19000'});
  assert.doesNotMatch(text(render({policy_model:'model19000'})),/The robot has 19000 GRU selected/);
  assert.equal(button(render({policy_models:{...installed,model19000:{available:false,reason:'policy bundle not installed: model19000'}}}),gru).props.disabled,true);
});

test.skip('26500 is its own receive-only option beside 19000 GRU and 14200 Best', () => {
  const row='26500 · Receive only';
  const installed={model14200best:{available:true,reason:''},model19000:{available:true,reason:'',receive_only:true},model26500:{available:true,reason:'',receive_only:true}};
  const harness=panelHarness('linux','STOPPED',false,{mode:'OPTITRACK',policy_model:'model19000',policy_models_age_s:0,policy_models_config_revision:1,policy_models:installed},0,[],{lifecycleConfigRevision:1},{language:'en'});
  const tree=harness.render();
  for(const name of [row,'19000 GRU · Receive only','14200 Best · Serve + receive']) assert.equal(button(tree,name).props.disabled,false);
  button(tree,row).props.onClick();
  assert.deepEqual(JSON.parse(harness.calls.at(-1).payload.parameters[0].value.string_value),{op:'set_policy_model',model:'model26500'});
});

test('14200 Best shows the installed bundle and flags another selected model', () => {
  const text=(tree)=>JSON.stringify(elements(tree).map((n)=>typeof n.props?.children==='string'?n.props.children:''));
  const render=(field)=>panelHarness('linux','STOPPED',false,{mode:'OPTITRACK',policy_models_age_s:1,policy_models_config_revision:1,policy_models:{model14200best:{available:true,reason:''}},...field},0,[],{lifecycleConfigRevision:1},{language:'en'}).render();
  assert.match(text(render({policy_model:'model14200best',csv:{name:'v23-14200-best.csv',sha256:'14c75e8e2f17234e26d2498c7b75da9b2f2b8aad48f8e31659901c56fa856630',frames:468,hz:100}})),/Bundle best-v1/);
  assert.match(text(render({policy_model:'model14200best',csv:{name:'v23-14200-best.csv',sha256:'fa37dd8ffc89390163d30cda29ebea47c4e56db4317ceafcc4d33fcd971ff4c9',frames:468,hz:100}})),/Bundle earlier-staged/);
  assert.match(text(render({policy_model:'model14200best',csv:null})),/Bundle not identified/);
  assert.equal(elements(render({policy_model:'model17400'})).find(n=>n.key==='model17400' && n.props?.role==='option').props['aria-selected'],true);
  // installed but not selected: the catalog's own serve CSV identifies the bundle
  assert.match(text(render({policy_model:'model14600',policy_models:{model14200best:{available:true,reason:'',serve_csv:{name:'v23-14200-best.csv',sha256:'14c75e8e2f17234e26d2498c7b75da9b2f2b8aad48f8e31659901c56fa856630'}}}})),/Bundle best-v1/);
});

test('no run mode choice; a robot in Kernel mode with a real mocap system gets only the way back', async () => {
  const buttons=(tree,word)=>elements(tree).filter((n)=>n.type==='button'&&n.props.onClick&&JSON.stringify(n.props.children??'').includes(word));
  const harness=(mode)=>panelHarness('linux','STOPPED',false,{mode,policy_model:'model14200best'},0,[],{lifecycleConfigRevision:1,lifecycleConfig:{mocap_source:'motive',motive_ip:'192.0.2.50'}},{language:'en'});
  const normal=harness('OPTITRACK').render();
  assert.equal(buttons(normal,'Kernel').length,0);
  assert.equal(elements(normal).some((n)=>n.props?.['data-card']==='mode'),false);
  const kernel=harness('KERNEL');
  const tree=kernel.render();
  assert.equal(elements(tree).filter((n)=>n.props?.['data-card']==='mode').length,1);
  buttons(tree,'Normal play')[0].props.onClick(); for (let i=0;i<6;i++) await Promise.resolve();
  assert.deepEqual(kernel.calls.map((c)=>JSON.parse(c.payload.parameters[0].value.string_value)),[{op:'set_mode',mode:'OPTITRACK'}]);
});

const buttonsWith=(tree,word)=>elements(card(tree,'hw')[0]).filter((n)=>n.type==='button'&&JSON.stringify(n.props.children??'').includes(`"${word}"`));
const card=(tree,name)=>elements(tree).filter((n)=>n.props?.['data-card']===name);
const texts=(node)=>elements(node).flatMap((n)=>[n.props?.children].flat()).filter((c)=>typeof c==='string').join(' ');
const TRANSITION={version:1,branch_frame:110,policy_ready_s:0.76,policy_blend_s:0.15,policy_sha256:'5'.repeat(64),clips:{STAND_TO_SERVE:{frames:501,duration_s:5},SERVE_TO_STAND:{frames:358,duration_s:3.57},SERVE_TO_POLICY:{frames:87,duration_s:0.86}}};
const BEST_CSV={name:'v23-14200-best.csv',sha256:'14c75e8e2f17234e26d2498c7b75da9b2f2b8aad48f8e31659901c56fa856630'};
const PLAY_MODELS={model14200best:{available:true,reason:'',kernel_only:true,serve_csv:{...BEST_CSV,segments:TRANSITION}},model205000:{available:true,reason:'',receive_only:true}};
const serveTest=(state,field={})=>panelHarness('linux',state,false,{mode:'KERNEL',policy_model:'model14200best',mocap_policy_model:'model205000',last_mocap_source:'motive',policy_models:PLAY_MODELS,csv:{...BEST_CSV,frames:946,hz:100,segments:TRANSITION},...field},0,[],
  {lifecycleConfigRevision:7,lifecycleConfig:{mocap_source:'none',motive_ip:'192.0.2.50',hdu_wifi_ip:'192.0.2.20',laptop_wifi_ip:'192.0.2.10'}},{language:'en'});

test('mocap None: the button names the system used last and saves it again, nothing else changes', async () => {
  const stopped=serveTest('STOPPED');
  const row=card(stopped.render(),'mocapconn')[0];
  const connect=elements(row).find((n)=>n.type==='button');
  assert.equal(connect.props.children,'Connect OptiTrack');
  assert.equal(connect.props.disabled,false);
  connect.props.onClick(); for (let i=0;i<6;i++) await Promise.resolve();
  assert.equal(stopped.calls.length,1);
  const sent=Object.fromEntries(stopped.calls[0].payload.parameters.map((p)=>[p.name,p.value.string_value]));
  assert.deepEqual([sent.mocap_source,sent.motive_ip,sent.hdu_wifi_ip],['motive','192.0.2.50','192.0.2.20']);
  const running=elements(card(serveTest('RUNNING').render(),'mocapconn')[0]).find((n)=>n.type==='button');
  assert.equal(running.props.disabled,true);
  assert.match(running.props.title,/STOP first/);
});

test('mocap None keeps the mocap system choice in Setup, so ChingMu can be picked by hand', () => {
  const tree=serveTest('STOPPED').render();
  for (const name of ['Motive','ChingMu','None']) assert.equal(buttonsWith(tree,name).length>0,true,name);
});

test('the banner names the model that has no serve to policy transition', () => {
  const banner=(h)=>card(h.render(),'serve-transition').map(texts).join('');
  // Serve test: judged on the model that plays once mocap is connected again.
  assert.match(banner(serveTest('STOPPED')),/no serve → policy transition/);
  assert.equal(banner(serveTest('STOPPED',{mocap_policy_model:'model14200best'})),'');
  // Normal play: a receive-only model cannot serve, so there is nothing to warn about.
  assert.equal(banner(serveTest('STOPPED',{mode:'OPTITRACK',policy_model:'model205000',mocap_policy_model:null,csv:null})),'');
  assert.match(banner(serveTest('STOPPED',{mode:'OPTITRACK',policy_model:'model14200best',mocap_policy_model:null,csv:{...BEST_CSV,frames:468,hz:100}})),/may be abrupt/);
});

test('old saved robot target does not restore a pending switch or masquerade as live identity', () => {
 const live='192.168.200.202';
 const h=panelHarness('linux','STOPPED',false,undefined,0,[],{
  lifecycleConfig:{hdu_wifi_ip:'192.168.8.196'},
  configRuntimeSeen:true,configRuntime:{services:[],mocapProcesses:[],robotIdentity:{machine_id:'a'.repeat(32),boot_id:'b'.repeat(36),connection:{hdu_ip:live,laptop_ip:'192.168.100.89'}}},
  lastReceived:{'/hope/lifecycle/state':Date.now(),'/hope/lifecycle/config/status':Date.now()},
 },{robotTarget:'192.168.8.182'});
 const tree=h.render();const all=elements(tree);
 assert.equal(all.find(n=>n.type==='fieldset' && n.props.className==='robot-controls').props.disabled,false);
 const status=all.find(n=>n.props?.role==='status').props.children;
 assert.ok(status.includes(live));assert.ok(!status.includes('192.168.8.182'));assert.ok(!status.includes('正在切换'));
});

test('fresh status with an empty robot address says address unknown rather than no data', () => {
 const h=panelHarness('linux','STOPPED',false,undefined,0,[],{
  lifecycleConfig:{hdu_wifi_ip:''},
  lastReceived:{'/hope/lifecycle/state':Date.now(),'/hope/lifecycle/config/hdu_wifi_ip':Date.now()},
 },{robotTarget:'192.168.8.182'});
 const status=elements(h.render()).find(n=>n.props?.role==='status').props.children;
 assert.ok(status.includes('STOPPED'));assert.ok(status.includes('连接身份尚未验证'));assert.ok(!status.includes('192.168.8.182'));
});

test('language switch persists independently and preserves unsaved controls without service calls', () => {
 const initial = {robotTarget:'192.168.200.202',ballYFilterDraft:{enabled:false,min:'-1.3',max:'-0.55'},ballYFilterDraftEdited:true,other:'keep'};
 const h=panelHarness('linux','STOPPED',false,undefined,0,[],{},initial);
 let tree=h.render();
 const target=elements(tree).find(n=>n.props?.['aria-label']==='Robot connection IP');
 target.props.onChange({target:{value:'192.168.200.203'}});
 button(tree,'Mac').props.onClick();
 button(h.render(),'English').props.onClick();
 tree=h.render();
 assert.equal(button(tree,'English').props['aria-pressed'],true);
 assert.equal(button(tree,'Mac').props['aria-pressed'],true);
 assert.equal(elements(tree).find(n=>n.props?.['aria-label']==='Robot connection IP').props.value,'192.168.200.203');
 assert.equal(button(tree,'Confirm current connection').props.disabled,false);
 assert.deepEqual(JSON.parse(JSON.stringify(h.savedStates.at(-1))),{...initial,language:'en'});
 assert.equal(h.calls.length,0);
 button(tree,'Chinese').props.onClick();
 assert.equal(button(h.render(),'中文').props['aria-pressed'],true);
 assert.equal(h.calls.length,0);
 const reopened=panelHarness('linux','STOPPED',false,undefined,0,[],{}, {...initial,language:'en'});
 assert.equal(button(reopened.render(),'English').props['aria-pressed'],true);
});

test('pending notice and confirmation prompts follow language changes', async () => {
 const h=panelHarness('linux','FAILED');
 let tree=h.render();
 elements(tree).find(n=>n.props?.['aria-label']==='Robot connection IP').props.onChange({target:{value:'192.168.200.203'}});
 // A mismatched draft is rejected locally; its notice must not freeze in Chinese.
 const configInput=elements(tree).find(n=>n.type==='input' && n.props.value==='192.0.2.10');
 configInput.props.onChange({target:{value:'192.0.2.11'}});
 // Generate a local IPv4 validation error using the actual connection callback.
 elements(h.render()).find(n=>n.props?.['aria-label']==='Robot connection IP').props.onChange({target:{value:'bad'}});
 button(h.render(),'确认当前连接').props.onClick();
 button(h.render(),'English').props.onClick();
 tree=h.render();
 const notice=elements(tree).find(n=>n.props?.className==='operator-notice ');
 assert.match(JSON.stringify(notice),/Enter a valid local IPv4/);
 assert.doesNotMatch(JSON.stringify(notice),/请输入/);
 await button(tree,'▶ Retry start · clean up first').props.onClick();
 assert.match(JSON.stringify(elements(h.render()).find(n=>n.props?.role==='dialog')),/Clean up the failed session/);
 assert.doesNotMatch(JSON.stringify(elements(h.render()).find(n=>n.props?.role==='dialog')),/[\u3400-\u9fff]/);
 assert.equal(h.calls.length,0);
 button(h.render(),'Chinese').props.onClick();
 await button(h.render(),'▶ 重试启动 · 先自动清理').props.onClick();
 assert.match(JSON.stringify(elements(h.render()).find(n=>n.props?.role==='dialog')),/清理上次失败会话/);
});

function serveHarness() {
  return panelHarness('linux', 'RUNNING', false, undefined, 0, [], {}, {language:'en'});
}
function serveFrame(h, {ui = 1, computer = 1, boot = 42, session = 'test', role = 'SERVER',
  mode = 'PD_STAND', serve = 'IDLE', required = 1, seq = 1,
  pelvis = true, mocapRequired = 1} = {}) {
  const values = {
    runnerAlive: true, runnerBoot: boot, runnerFault: false, runnerMode: mode,
    localRole: role, serveCapability: 'AVAILABLE', serveState: serve, lifecycleSession: session,
    baseFresh: pelvis, tfReady: pelvis,
    mocapSafety: [1, boot, 2279734720943415, seq, mocapRequired, 1, 0, 0, 0, 0, required, ui, computer, 0, 0],
  };
  h.frame(Object.entries(values).map(([key, data]) => ({topic:h.api.TOPICS[key], message:{data}})));
}
function action(tree, label) {
  return elements(tree).find(n => n.props?.label === label);
}

function consoleKeyboard(h) {
  const shortcutHarness = require('./shortcutHarness.cjs');
  return shortcutHarness(shortcut => {
    const tree = h.render();
    const controls = elements(tree).filter(n => n.props?.shortcut === shortcut);
    const switching = elements(tree).some(n => n.type === 'fieldset' && n.props.disabled);
    return controls.map(control => ({matches: () => switching || control.props.disabled || control.props.busy,
      click: control.props.onClick}));
  }, () => elements(h.render()).some(n => n.props?.role === 'dialog'));
}

test('Console shortcuts use the actual Init/Ready/Passive services and local intents', async () => {
  const h = serveHarness(); h.render(); serveFrame(h, {role:'RECEIVER'});
  const keyboard = consoleKeyboard(h);
  keyboard.down('i'); keyboard.up('i');
  keyboard.down('r'); keyboard.up('r');
  keyboard.down('ArrowLeft'); keyboard.down('ArrowRight');
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(h.calls.map(call => call.service), [
    '/hope/runner/enter_pd_stand', '/hope/runner/enter_motion', '/hope/runner/emergency_passive',
  ]);
  assert.deepEqual(h.localRequests, ['STOP','READY','STOP']);
});

test('ArrowUp uses the rigid stand service without a button and rejects stale Runner state', async () => {
  const h=serveHarness(); h.render(); serveFrame(h,{role:'RECEIVER',mode:'WALK_STAND'});
  const tree=h.render();
  assert.equal(elements(tree).some(n=>n.type==='button' && n.props['data-runner-shortcut']==='rigidStand'),false);
  h.keyboard.down('ArrowUp'); h.keyboard.down('ArrowUp',{repeat:true}); h.keyboard.up('ArrowUp');
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(h.calls.map(c=>c.service),['/hope/runner/enter_rigid_pd_stand']);
  assert.deepEqual(h.localRequests,['STOP']);
  h.advance(2000); h.keyboard.down('ArrowUp');
  assert.equal(h.calls.length,1);
});

test('Ready shortcut respects Runner role/mode, stale state, fault and request busy gates', () => {
  for (const state of [{role:'SERVER'}, {mode:'PASSIVE'}, {mode:'MOTION'}, {stale:true}, {fault:true}]) {
    const h = serveHarness(); h.render(); serveFrame(h, {role:'RECEIVER',...state});
    if (state.stale) h.advance(1600);
    if (state.fault) h.frame([{topic:h.api.TOPICS.runnerFault,message:{data:true}}]);
    consoleKeyboard(h).down('r');
    assert.equal(h.calls.length, 0, JSON.stringify(state));
  }
  const h = serveHarness(); h.render(); serveFrame(h, {role:'RECEIVER'});
  const keyboard = consoleKeyboard(h);
  keyboard.down('r'); keyboard.up('r'); keyboard.down('r');
  assert.equal(h.calls.length, 1);
});

test('S starts the current Serve stage without a dialog and needs a fresh press for stage two', async () => {
  const h = serveHarness(); h.render(); serveFrame(h);
  assert.ok(action(h.render(), 'Stand'));
  const keyboard = consoleKeyboard(h);
  keyboard.down('s');
  assert.equal(elements(h.render()).some(n=>n.props?.role==='dialog'), false);
  assert.deepEqual(h.calls.map(call=>call.service), ['/hope/runner/prepare_serve']);
  await new Promise(resolve=>setImmediate(resolve));
  serveFrame(h,{mode:'SERVE',serve:'WAIT_READY_TO_SERVE'});
  keyboard.down('s', {repeat:true});
  assert.equal(h.calls.length,1);
  keyboard.up('s'); keyboard.down('s');
  await new Promise(resolve=>setImmediate(resolve));
  assert.deepEqual(h.calls.map(call=>call.service), ['/hope/runner/prepare_serve','/hope/runner/ready_to_serve']);
  assert.deepEqual(h.localRequests,['SERVE','SERVE']);
  assert.equal(elements(h.render()).some(n=>n.props?.role==='dialog'), false);
});

test('S does nothing between Serve stages or for a receiver', () => {
  for (const frame of [{role:'RECEIVER'}, {mode:'PASSIVE'}, {mode:'SERVE',serve:'PREPARING'},
    {mode:'SERVE',serve:'SERVING'}, {serve:'FAULT'}]) {
    const h=serveHarness(); h.render(); serveFrame(h,frame);
    consoleKeyboard(h).down('s');
    assert.equal(h.calls.length,0,JSON.stringify(frame));
  }
});

test('immediate Serve keeps click-time state/identity checks and synchronous duplicate protection', () => {
  for (const change of [h=>h.advance(1001), h=>serveFrame(h,{role:'RECEIVER'}),
    h=>serveFrame(h,{serve:'PREPARING'}), h=>serveFrame(h,{boot:43}),
    h=>serveFrame(h,{session:'other'}), h=>h.frame([],true)]) {
    const h=serveHarness(); h.render(); serveFrame(h);
    const oldClick=action(h.render(),'Raise & load').props.onClick;
    change(h); oldClick();
    assert.equal(h.calls.length,0);
  }
  const h=serveHarness(); h.render(); serveFrame(h);
  const click=action(h.render(),'Raise & load').props.onClick;
  click(); click();
  assert.equal(h.calls.length,1);
});

test('Passive remains available on a Runner fault; stale Runner disables every shortcut', () => {
  const h = serveHarness(); h.render(); serveFrame(h);
  h.frame([{topic:h.api.TOPICS.runnerFault,message:{data:true}}]);
  const keyboard = consoleKeyboard(h);
  keyboard.down('i'); keyboard.up('i');
  keyboard.down('ArrowRight'); keyboard.down('ArrowLeft');
  assert.deepEqual(h.calls.map(call => call.service), ['/hope/runner/emergency_passive']);
  keyboard.up('ArrowRight'); keyboard.up('ArrowLeft');
  h.advance(1600);
  keyboard.down('i'); keyboard.down('s'); keyboard.down('r'); keyboard.down('ArrowLeft'); keyboard.down('ArrowRight');
  assert.equal(h.calls.length, 1);
});

test('confirmation stays open with telemetry and no heartbeat publication; one explicit submit', async () => {
  const h = serveHarness(); h.render(); serveFrame(h);
  action(h.render(), 'Open gripper').props.onClick();
  for(let seq=2;seq<=26;seq++) {
    h.advance(200); serveFrame(h, {seq});
    assert.ok(elements(h.render()).some(n=>n.props?.role==='dialog'));
  }
  assert.equal(h.published.length,0); // telemetry updates never publish operator heartbeats
  assert.equal(h.calls.length,0);
  const confirm=button(h.render(),'Confirm and send');
  assert.equal(confirm.props.disabled,false);
  confirm.props.onClick(); confirm.props.onClick();
  await Promise.resolve();
  assert.equal(h.calls.length,1);
  assert.equal(h.calls[0].service,'/hope/runner/open_gripper');
  assert.ok(!elements(h.render()).some(n=>n.props?.role==='dialog'));
});

test('missing UI and computer heartbeats do not block explicit submission', () => {
  const h=serveHarness(); h.render(); serveFrame(h);
  action(h.render(),'Open gripper').props.onClick();
  serveFrame(h,{ui:0,computer:0,seq:2});
  assert.equal(button(h.render(),'Confirm and send').props.disabled,false);
  assert.equal(h.calls.length,0);
  button(h.render(),'Confirm and send').props.onClick();
  assert.equal(h.calls.length,1);
  assert.equal(h.published.length,0);
});

test('cancel invalidates an old confirmation callback without sending a request', () => {
  const h=serveHarness(); h.render(); serveFrame(h,{ui:0,computer:0});
  action(h.render(),'Open gripper').props.onClick();
  const oldConfirm=button(h.render(),'Confirm and send');
  button(h.render(),'Cancel').props.onClick();
  oldConfirm.props.onClick();
  assert.equal(h.calls.length,0);
  assert.ok(!elements(h.render()).some(n=>n.props?.role==='dialog'));
});

test('stale status, role changes, new boot/session and seek invalidate pending gripper consent', () => {
  for(const change of [h=>h.advance(1001), h=>serveFrame(h,{role:'RECEIVER',seq:2}),
    h=>serveFrame(h,{boot:43,seq:2}), h=>serveFrame(h,{session:'other',seq:2}),
    h=>h.frame([],true)]) {
    const h=serveHarness(); h.render(); serveFrame(h);
    action(h.render(),'Open gripper').props.onClick();
    const confirm=button(h.render(),'Confirm and send');
    change(h); confirm.props.onClick();
    assert.equal(h.calls.length,0);
  }
});

test('Serve sends immediately without confirmation or operator heartbeats', () => {
  const h=serveHarness(); h.render(); serveFrame(h,{mode:'SERVE',serve:'WAIT_READY_TO_SERVE',required:0,ui:0,computer:0});
  const serve=action(h.render(),'Serve');
  assert.ok(serve); serve.props.onClick();
  assert.equal(elements(h.render()).some(n=>n.props?.role==='dialog'), false);
  assert.equal(h.calls.length,1);
  assert.equal(h.calls[0].service,'/hope/runner/ready_to_serve');
});


test('local Serve intent survives rejected robot request; remote feedback never sends local intents', async () => {
  const h=serveHarness();h.setRobotAccepted(false);h.render();serveFrame(h);
  action(h.render(),'Raise & load').props.onClick();
  await new Promise(resolve=>setImmediate(resolve));
  assert.deepEqual(h.localRequests,['SERVE']);
  assert.equal(h.calls.length,1);
  for(const mode of ['PD_STAND','MOTION','SERVE','PASSIVE']) {
    serveFrame(h,{mode,serve:'FAULT'});h.render();
  }
  await new Promise(resolve=>setImmediate(resolve));
  assert.deepEqual(h.localRequests,['SERVE']);
});

test('local endpoint failure never blocks the existing robot request', async () => {
  const h=serveHarness();h.setLocalOffline(true);h.render();serveFrame(h);
  action(h.render(),'Raise & load').props.onClick();
  await new Promise(resolve=>setImmediate(resolve));
  assert.equal(h.calls.length,1);assert.deepEqual(h.localRequests,[]);
  assert.ok(elements(h.render()).some(n=>n.props?.role==='alert'));
});

// ---- 2.0 behavior changes ----
const flush = () => new Promise(resolve => setImmediate(resolve));
const services = h => h.calls.map(call => call.service);
function allowRoleChange(h, allowed = true) {
  h.frame([{topic:h.api.TOPICS.roleChangeAllowed, message:{data:allowed}}]);
}

test('Receive as SERVER switches role first, waits for the reported RECEIVER role, then sends Ready', async () => {
  const h = serveHarness(); h.render(); serveFrame(h); allowRoleChange(h);
  const receive = action(h.render(), 'Receive');
  assert.equal(receive.props.disabled, false);
  receive.props.onClick();
  await flush();
  assert.deepEqual(services(h), ['/hope/runner/set_receiver']);
  // Accepted but not yet reported: Ready is not sent on the service reply alone.
  h.advance(50); serveFrame(h, {seq:2}); await flush();
  assert.deepEqual(services(h), ['/hope/runner/set_receiver']);
  h.advance(50); serveFrame(h, {role:'RECEIVER', seq:3}); await flush();
  assert.deepEqual(services(h), ['/hope/runner/set_receiver', '/hope/runner/enter_motion']);
  assert.deepEqual(h.localRequests, ['READY']);
});

test('Raise as RECEIVER switches role first, then uses the unchanged immediate Start to Serve path', async () => {
  const h = serveHarness(); h.render(); serveFrame(h, {role:'RECEIVER'}); allowRoleChange(h);
  const raise = action(h.render(), 'Raise & load');
  assert.equal(raise.props.disabled, false);
  raise.props.onClick();
  await flush();
  assert.deepEqual(services(h), ['/hope/runner/set_server']);
  h.advance(50); serveFrame(h, {role:'SERVER', seq:2}); await flush();
  assert.deepEqual(services(h), ['/hope/runner/set_server', '/hope/runner/prepare_serve']);
  assert.equal(elements(h.render()).some(n => n.props?.role === 'dialog'), false);
});

test('role switching is never attempted when the Runner does not allow it', async () => {
  for (const allowed of [false, undefined]) {
    const h = serveHarness(); h.render(); serveFrame(h);
    if (allowed != undefined) allowRoleChange(h, allowed);
    const receive = action(h.render(), 'Receive');
    assert.equal(receive.props.disabled, true);
    receive.props.onClick(); await flush();
    assert.equal(h.calls.length, 0);
    consoleKeyboard(h).down('r'); await flush();
    assert.equal(h.calls.length, 0);
  }
});

test('auto role switch keeps every other Ready / Start to Serve gate', () => {
  const node = (tree, shortcut, index = 0) => elements(tree).filter(n => n.props?.shortcut === shortcut)[index];
  for (const state of [{mode:'MOTION'}, {mode:'PASSIVE'}, {mode:'TELEOP'}]) {
    const h = serveHarness(); h.render(); serveFrame(h, state); allowRoleChange(h);
    assert.equal(node(h.render(), 'ready').props.disabled, true, JSON.stringify(state));
  }
  for (const state of [{mode:'PASSIVE'}, {serve:'PREPARING'}, {serve:'FAULT'}]) {
    const h = serveHarness(); h.render(); serveFrame(h, {role:'RECEIVER', ...state}); allowRoleChange(h);
    assert.equal(node(h.render(), 'serve').props.disabled, true, JSON.stringify(state));
  }
  const h = serveHarness(); h.render(); serveFrame(h); allowRoleChange(h);
  h.frame([{topic:h.api.TOPICS.runnerFault, message:{data:true}}]);
  assert.equal(node(h.render(), 'ready').props.disabled, true);
});

test('a rejected role change, an intervening command or a changed Runner state sends no follow-up', async () => {
  const rejected = serveHarness(); rejected.setRobotAccepted(false);
  rejected.render(); serveFrame(rejected); allowRoleChange(rejected);
  action(rejected.render(), 'Receive').props.onClick(); await flush();
  rejected.advance(50); serveFrame(rejected, {role:'RECEIVER', seq:2}); await flush();
  assert.deepEqual(services(rejected), ['/hope/runner/set_receiver']);

  const superseded = serveHarness(); superseded.render(); serveFrame(superseded); allowRoleChange(superseded);
  action(superseded.render(), 'Receive').props.onClick(); await flush();
  action(superseded.render(), 'PASSIVE').props.onClick(); await flush();
  superseded.advance(50); serveFrame(superseded, {role:'RECEIVER', seq:2}); await flush();
  assert.deepEqual(services(superseded), ['/hope/runner/set_receiver', '/hope/runner/emergency_passive']);

  const changed = serveHarness(); changed.render(); serveFrame(changed); allowRoleChange(changed);
  action(changed.render(), 'Receive').props.onClick(); await flush();
  changed.advance(50); serveFrame(changed, {role:'RECEIVER', mode:'PASSIVE', seq:2}); await flush();
  assert.deepEqual(services(changed), ['/hope/runner/set_receiver']);

  // Already SERVER: Raise is the unchanged immediate 1.9 path, no role request.
  const direct = serveHarness(); direct.render(); serveFrame(direct); allowRoleChange(direct);
  action(direct.render(), 'Raise & load').props.onClick(); await flush();
  assert.deepEqual(services(direct), ['/hope/runner/prepare_serve']);
});

test('PASSIVE is one click with no dialog; the teleop bar cannot request Teleop', async () => {
  const h = serveHarness(); h.render(); serveFrame(h);
  action(h.render(), 'PASSIVE').props.onClick();
  assert.equal(elements(h.render()).some(n => n.props?.role === 'dialog'), false);
  await flush();
  assert.deepEqual(services(h), ['/hope/runner/emergency_passive']);
  const source = fs.readFileSync(path.join(__dirname, '../src/HopeA3Console.tsx'), 'utf8');
  assert.ok(!source.includes('invoke("teleop")'));
});

test('actual Confirm callback keeps Host window and invokes no robot service', () => {
 const ip='192.168.200.202';
 const h=panelHarness('linux','STOPPED',false,undefined,0,[],{
  configRuntimeSeen:true,
  configRuntime:{hostConnection:{hdu_ip:ip,laptop_ip:'192.168.100.89'},
   robotIdentity:{machine_id:'a'.repeat(32),boot_id:'b'.repeat(36)},mocapProcesses:[],services:[]},
  lastReceived:{'/hope/lifecycle/config/status':Date.now()},
 },{robotTarget:ip});
 for(let i=0;i<3;i++) button(h.render(),'确认当前连接').props.onClick();
 assert.equal(h.calls.length,0);
 assert.equal(h.savedStates.at(-1).robotTarget,ip);
 const notice=elements(h.render()).find(n=>n.props?.className==='operator-notice ');
 assert.match(JSON.stringify(notice),/保持当前窗口/);
 h.advance(1600);
 button(h.render(),'确认当前连接').props.onClick();
 const stale=elements(h.render()).find(n=>n.props?.className==='operator-notice ');
 assert.match(JSON.stringify(stale),/等待当前连接的实时机器人身份/);
 assert.equal(h.calls.length,0);
});

test('pelvis-dependent Ready and both Serve stages fail closed at render and dispatch', async () => {
  for (const [role, mode, serve, label, key] of [
    ['RECEIVER','PD_STAND','IDLE','Ready','r'],
    ['SERVER','PD_STAND','IDLE','Start to Serve · Raise hand','s'],
    ['SERVER','SERVE','WAIT_READY_TO_SERVE','Serve · Play','s'],
  ]) {
    const h=serveHarness(); h.render(); serveFrame(h,{role,mode,serve});
    // 2.x state graph: Ready = receive node, Start to Serve = raise node, Serve = serve node.
    const nodeId = key==='r' ? 'receive' : serve==='IDLE' ? 'raise' : 'serve';
    const find=()=>elements(h.render()).find(n=>n.props?.id === nodeId && n.props?.shortcut !== undefined);
    const active=find(); assert.ok(active, label); assert.equal(active.props.disabled,false,label);
    const oldClick=active.props.onClick;
    serveFrame(h,{role,mode,serve,pelvis:false});
    assert.equal(find().props.disabled,true,label);
    const keyboard=consoleKeyboard(h); keyboard.down(key); keyboard.up(key);
    oldClick(); await Promise.resolve();
    assert.equal(h.calls.length,0,label); assert.equal(h.localRequests.length,0,label);
    serveFrame(h,{role,mode,serve}); h.advance(501);
    oldClick(); assert.equal(h.calls.length,0,`${label} stale click`);
  }
});

test('pelvis-independent Runner mode is exempt only with fresh matching safety evidence', () => {
  const h=serveHarness(); h.render(); serveFrame(h,{role:'RECEIVER',pelvis:false,mocapRequired:0});
  const ready=()=>elements(h.render()).find(n=>n.props?.shortcut==='ready');
  assert.equal(ready().props.disabled,false);
  h.advance(1001); assert.equal(ready().props.disabled,true);
  serveFrame(h,{role:'RECEIVER',pelvis:false,mocapRequired:0});
  h.frame([{topic:h.api.TOPICS.runnerBoot,message:{data:43}}]);
  assert.equal(ready().props.disabled,true);
});

test('MOTION cannot show completed Ready after pelvis disappears', () => {
  const h=serveHarness();h.render();serveFrame(h,{role:'RECEIVER',mode:'MOTION',pelvis:false});
  // 2.x: the receive node is not shown as the reached (current) state without a fresh pelvis.
  assert.equal(elements(h.render()).find(n=>n.props?.shortcut==='ready').props.current,false);
});

test('fresh Host pelvis cannot override missing Runner pelvis; bounded hold follows Runner admission', () => {
  const h=serveHarness(); h.render(); serveFrame(h,{role:'RECEIVER'});
  const ready=()=>elements(h.render()).find(n=>n.props?.shortcut==='ready');
  for (const [fresh,held,blocked] of [[0,0,true],[1,0,false],[0,1,false]]) {
    h.frame([{topic:h.api.TOPICS.mocapSafety,
      message:{data:[1,42,2279734720943415,2,1,fresh,0,0,held,25,0,1,1,0,0]}}]);
    assert.equal(ready().props.disabled,blocked);
  }
});

test('D uses the Reposition button and respects missing pose, dock telemetry and busy mode', async () => {
  const h = serveHarness(); h.render();
  serveFrame(h, {mode:'WALK_STAND'});
  const keyboard = consoleKeyboard(h);
  const press = () => { keyboard.down('d'); keyboard.up('d'); };
  const dock = [1,42,0,0,0,0,0,0,0,0,0,-0.5,-0.7625,0,0.01];
  press();
  h.frame([{topic:h.api.TOPICS.dockState, message:{data:dock}}]);
  serveFrame(h, {mode:'WALK_STAND', pelvis:false}); press();
  serveFrame(h, {mode:'DOCK'}); press();
  assert.deepEqual(services(h), []);
  serveFrame(h, {mode:'WALK_STAND'}); keyboard.down('d'); keyboard.down('d', {repeat:true});
  await flush();
  assert.deepEqual(services(h), ['/hope/runner/enter_dock']);
});

function dockFrame(h, phase, result, reason = 0, boot = 42) {
  h.frame([{topic:h.api.TOPICS.dockState, message:{data:[
    1,boot,phase,0,0,0,0,0,1,result,reason,-0.5,-0.7625,0,0.01
  ]}}]);
}

async function beginReceiveDock(role = 'RECEIVER') {
  const h = serveHarness(); h.render(); serveFrame(h,{mode:'MOTION',role});
  dockFrame(h,5,2); // Previous walk already DONE.
  const keyboard = consoleKeyboard(h);
  keyboard.down('d'); keyboard.up('d'); await flush();
  assert.deepEqual(services(h), ['/hope/runner/enter_pd_stand']);
  h.advance(50); serveFrame(h,{mode:'WALK_STAND',role}); await flush();
  assert.deepEqual(services(h), ['/hope/runner/enter_pd_stand','/hope/runner/enter_dock']);
  h.advance(50); serveFrame(h,{mode:'DOCK',role}); await flush();
  assert.equal(h.calls.length,2);
  dockFrame(h,2,1); await flush();
  return {h,keyboard};
}

test('D while receiving waits for the new walk and Stand, then sends Ready exactly once', async () => {
  for (const role of ['RECEIVER','SERVER']) {
    const {h} = await beginReceiveDock(role);
    dockFrame(h,5,2); await flush();
    assert.equal(h.calls.length,2);
    allowRoleChange(h); h.advance(50); serveFrame(h,{mode:'WALK_STAND',role}); await flush();
    if (role === 'SERVER') {
      assert.equal(services(h).at(-1),'/hope/runner/set_receiver');
      h.advance(50); serveFrame(h,{mode:'WALK_STAND',role:'RECEIVER'}); await flush();
    }
    assert.equal(services(h).at(-1),'/hope/runner/enter_motion');
    dockFrame(h,5,2); serveFrame(h,{mode:'MOTION',role:'RECEIVER'}); await flush();
    dockFrame(h,7,1); await flush();
    const receive = () => elements(h.render()).find(n => n.props?.shortcut === 'ready');
    assert.equal(receive().props.current, false);
    dockFrame(h,8,2); await flush();
    assert.equal(receive().props.current, true);
    assert.deepEqual(h.localRequests,['STOP','READY']);
    assert.equal(services(h).filter(s=>s==='/hope/runner/enter_motion').length,1);
  }
});

test('a stopped, failed, disconnected or superseded receive walk cannot resume play', async () => {
  for (const cancel of ['stand','failure','boot','pose','stale','seek','estop']) {
    const {h,keyboard} = await beginReceiveDock();
    if (cancel==='stand') { keyboard.down('i'); keyboard.up('i'); }
    if (cancel==='failure') dockFrame(h,6,3,6);
    if (cancel==='boot') serveFrame(h,{mode:'DOCK',boot:43});
    if (cancel==='pose') serveFrame(h,{mode:'DOCK',pelvis:false});
    if (cancel==='stale') { h.advance(2500); h.frame([]); }
    if (cancel==='seek') h.frame([],true);
    if (cancel==='estop') h.frame([{topic:h.api.TOPICS.estopLatched,message:{data:true}}]);
    await flush();
    dockFrame(h,5,2); serveFrame(h,{mode:'WALK_STAND',role:'RECEIVER'}); await flush();
    assert.ok(!services(h).includes('/hope/runner/enter_motion'),cancel);
  }
});

test('after docking into Walk Stand, R or S selects its role and starts only the requested stage', async () => {
  for (const [key,before,after,roleService,playService] of [
    ['r','SERVER','RECEIVER','set_receiver','enter_motion'],
    ['s','RECEIVER','SERVER','set_server','prepare_serve'],
  ]) {
    const h=serveHarness(); h.render(); serveFrame(h,{mode:'WALK_STAND',role:before});
    dockFrame(h,5,2); allowRoleChange(h);
    const keyboard=consoleKeyboard(h); keyboard.down(key); keyboard.up(key); await flush();
    assert.deepEqual(services(h),['/hope/runner/'+roleService]);
    h.advance(50); serveFrame(h,{mode:'WALK_STAND',role:after}); await flush();
    assert.deepEqual(services(h),['/hope/runner/'+roleService,'/hope/runner/'+playService]);
  }
});

test('no mode offers a restore-automatic-arms control or calls its service', async () => {
  for (const mode of ['PD_STAND','WALK_STAND','TELEOP','DOCK','PASSIVE','MOTION']) {
    const h=serveHarness(); h.render(); serveFrame(h,{mode});
    h.frame([{topic:h.api.TOPICS.lifecycleState,message:{data:'RUNNING'}}]);
    assert.equal(elements(h.render()).filter(n=>n.props?.['data-runner-shortcut']==='restoreArms').length,0,mode);
    const keyboard=consoleKeyboard(h); keyboard.down('a'); keyboard.up('a'); await flush();
    assert.equal(services(h).includes('/hope/runner/restore_stand_arms'),false,mode);
  }
});

test('R then D resumes Receive after split dock telemetry during the walk', async () => {
  const h=serveHarness(); h.render(); serveFrame(h,{mode:'MOTION',role:'RECEIVER'});
  h.frame([{topic:h.api.TOPICS.lifecycleState,message:{data:'RUNNING'}}]);
  dockFrame(h,5,2);
  const keyboard=consoleKeyboard(h); keyboard.down('d'); keyboard.up('d'); await flush();
  serveFrame(h,{mode:'PD_STAND',role:'RECEIVER'}); await flush();
  dockFrame(h,2,1); dockFrame(h,5,2); await flush();
  assert.equal(services(h).at(-1),'/hope/runner/enter_dock');
  serveFrame(h,{mode:'DOCK',role:'RECEIVER'});
  h.frame([{topic:h.api.TOPICS.lastAction,message:{data:'ENTER_DOCK'}}]);
  serveFrame(h,{mode:'WALK_STAND',role:'RECEIVER'}); await flush();
  assert.equal(services(h).at(-1),'/hope/runner/enter_motion');
  serveFrame(h,{mode:'PD_STAND',role:'RECEIVER'}); await flush();
  serveFrame(h,{mode:'MOTION',role:'RECEIVER'}); await flush();
  assert.deepEqual(h.localRequests,['STOP','READY']);
  assert.equal(services(h).filter(s=>s==='/hope/runner/enter_motion').length,1);
});

test('23700 shows speed104 in the picker and the selected option only for its reported digest', () => {
  const expected = '1b4adc3494d67d48cb548d0b5fc3b118df9079082f2135d49e5bc815480b821c';
  const field = {mode:'OPTITRACK', policy_model:'model23700', policy_models_config_revision:1,
    policy_models_age_s:1,policy_models:{model23700:{available:true,receive_only:true}}};
  for (const [digest,age,available,showBest] of [[expected,0,true,true],['0'.repeat(64),0,true,false],
      [undefined,0,true,false],[expected,5000,true,false],[expected,0,false,false]]) {
    const now = Date.now();
    const extra = {lifecycleConfigRevision:1,configRuntime:{applied:true,services:[],mocapProcesses:[],
      revision:1,policyDigests:{model23700:digest}},lastReceived:{'/hope/lifecycle/config/status':now-age,
      '/hope/lifecycle/state':now,'/hope/field/status':now}};
    const tree = panelHarness('linux','RUNNING',false,{...field,policy_models:{model23700:{available,receive_only:true}}},0,[],extra,{language:'en'}).render();
    const rows = elements(tree).filter(e=>e.props?.role==='option');
    const selected = rows.find(e=>e.props['aria-selected']);
    assert.ok(selected);
    assert.equal(selected.props['aria-label'].includes('speed104'),showBest);
    const current=elements(tree).find(e=>e.props?.className==='c-pick-cur');
    assert.equal(current.props.title.includes('speed104'),showBest);
  }
});

test('Body tilt shows the source of the selected model and is locked while running', () => {
  let harness;
  const buttons = (state, value, model = 'model205000') => {
    harness = panelHarness('linux',state,false,{mode:'OPTITRACK',policy_model:model,policy_models_age_s:1,policy_models_config_revision:1,
      policy_models:{model205000:{available:true,reason:'',receive_only:true,base_tilt_from_imu:value}}},0,[],
      {lifecycleConfigRevision:1});
    return elements(harness.render()).filter(e=>e.type==='button' && ['动捕','骨盆 IMU'].includes([e.props.children].flat()[0]))
  };
  const tilt = (...args) => buttons(...args).map(e=>[e.props['aria-pressed'],e.props.disabled]);
  assert.deepEqual(tilt('STOPPED',false),[[true,false],[false,false]]);
  assert.deepEqual(tilt('STOPPED',true),[[false,false],[true,false]]);
  assert.deepEqual(tilt('RUNNING',true),[[false,true],[true,true]]);
  for (const none of [null,undefined]) { assert.deepEqual(tilt('STOPPED',none),[]); }
  assert.deepEqual(tilt('STOPPED',true,'model199000'),[]);
  buttons('STOPPED',false)[1].props.onClick();
  assert.equal(harness.calls[0].service,'/hope/field/command');
  assert.deepEqual(JSON.parse(harness.calls[0].payload.parameters[0].value.string_value),
    {op:'set_base_tilt',model:'model205000',enabled:true});
});

test('FT89 tuning controls use fresh feedback and keep an in-flight change pending', () => {
  const t = Date.now();
  const field = {mode:'OPTITRACK',policy_model:'model159000'};
  const reads = {'/hope/field/status':t,'/planner/diagnostics':t,'/hope/planner/ft89_features':t};
  const setup = (model, times) => {
    // Every render takes a while: move the reads forward by the time spent so far (keeping their ages), or the later
    // models' checks see them older than the 2.5 s freshness window.
    const shift = Date.now() - t;
    const lastReceived = Object.fromEntries(Object.entries(times).map(([topic, at]) => [topic, at + shift]));
    const panel = panelHarness('linux','RUNNING',false,{...field,policy_model:model},0,[],
      {incomingFeatures:{active:15,requested:13},ft48IncomingFeatures:{active:1,requested:1},lastReceived});
    const box = elements(panel.render()).find(node => node.type?.name === 'IncomingFeatures');
    assert.ok(box);
    return box;
  };
  const box = setup('model159000',reads);
  assert.equal(box.props.available,true);
  const html = require('react-dom/server').renderToStaticMarkup(box);
  const inputs = html.match(/<input[^>]+role="switch"[^>]*>/g) || [];
  assert.deepEqual(inputs.map(tag => [tag.includes('checked=""'), tag.includes('disabled=""')]),
    [[true,false],[false,false],[true,false],[true,false],[false,false],[false,false],[false,false]]);
  assert.equal((html.match(/<small>/g) || []).length,1);
  // The three later switches are extra mask bits (16, 32, 64): a saved four-switch state leaves them off.
  assert.match(html,/本方落台估旋/); assert.match(html,/落台后先验修正/); assert.match(html,/对方半台先弹算新发球/);
  const later = panelHarness('linux','RUNNING',false,field,0,[],
    {incomingFeatures:{active:111,requested:127},lastReceived:reads});
  const laterHtml = require('react-dom/server').renderToStaticMarkup(
    elements(later.render()).find(node => node.type?.name === 'IncomingFeatures'));
  assert.deepEqual((laterHtml.match(/<input[^>]+role="switch"[^>]*>/g) || []).map(tag => tag.includes('checked=""')),
    [true,true,true,true,true,true,true]);
  assert.equal((laterHtml.match(/<small>/g) || []).length,1);
  assert.equal(setup('model137000',reads).props.available,false);
  const ft48 = setup('model137000',{...reads,'/hope/planner/ft48_features':t});
  assert.equal(ft48.props.available,true);
  assert.equal(ft48.props.state.requested,1);
  // FT128 163000 runs FT48's packetizer: it reads the FT48 feature topic, never FT89's.
  assert.equal(setup('model163000',reads).props.available,false);
  const ft128 = setup('model163000',{...reads,'/hope/planner/ft48_features':t});
  assert.equal(ft128.props.available,true);
  assert.equal(ft128.props.state.requested,1);
  // FT158 221000 also runs FT48's packetizer and reads the FT48 feature topic.
  assert.equal(setup('model221000',reads).props.available,false);
  const ft158 = setup('model221000',{...reads,'/hope/planner/ft48_features':t});
  assert.equal(ft158.props.available,true);
  assert.equal(ft158.props.state.requested,1);
  // FT166 196000 runs the same FT48 packetizer and feature topic.
  assert.equal(setup('model196000',reads).props.available,false);
  const ft166 = setup('model196000',{...reads,'/hope/planner/ft48_features':t});
  assert.equal(ft166.props.available,true);
  assert.equal(ft166.props.state.requested,1);
  // FT172 199000 runs the same FT48 packetizer and feature topic.
  assert.equal(setup('model199000',reads).props.available,false);
  const ft172 = setup('model199000',{...reads,'/hope/planner/ft48_features':t});
  assert.equal(ft172.props.available,true);
  assert.equal(ft172.props.state.requested,1);
  // FT200 205000 runs the same FT48 packetizer and feature topic.
  assert.equal(setup('model205000',reads).props.available,false);
  const ft200 = setup('model205000',{...reads,'/hope/planner/ft48_features':t});
  assert.equal(ft200.props.available,true);
  assert.equal(ft200.props.state.requested,1);
  assert.equal(box.props.state.requested,13);
  assert.equal(setup('model159000',{...reads,'/hope/planner/ft89_features':t-5000,'/hope/planner/ft48_features':t}).props.available,false);
  assert.equal(setup('model159000',{...reads,'/hope/planner/ft89_features':t-5000}).props.available,false);
});

test('hit tuning controls have distinct keys, so a robot switch cannot duplicate them', () => {
  const t = Date.now();
  const panel = panelHarness('linux','RUNNING',false,{mode:'OPTITRACK',policy_model:'model137000'},0,[],
    {lastReceived:{'/hope/field/status':t,'/planner/diagnostics':t,'/hope/planner/ft48_features':t}});
  const body = elements(panel.render()).find(node => node.props?.className === 'c-tune-body' &&
    [].concat(node.props.children).some(child => child?.type?.name === 'HitSpeedScaleControls'));
  assert.ok(body);
  const children = [].concat(body.props.children).filter(child => child && typeof child === 'object');
  assert.deepEqual(children.map(child => child.type?.name),
    ['HitSpeedScaleControls','FlightTimeControls','PlaneModeControls','BallYFilterControls','IncomingFeatures']);
  const keys = children.map(child => child.key);
  assert.ok(keys.every(key => key !== null && key !== undefined));
  assert.equal(new Set(keys).size, keys.length, keys.join(' | '));
});
