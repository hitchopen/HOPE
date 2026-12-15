const test = require('node:test');
const assert = require('node:assert/strict');
const load = require('./loadSource.cjs');
const { appendTrail, currentShot, smoothCurve, trackDots, NO_SHOT } = load('liveShotTrack');
const { viewCamera, previewLane } = load('liveSceneViews');
const { project, SHOULDER_CAMERA, validOrbitCamera } = load('live3dMath');
const { simplifyMesh, parseBinaryStl, boxMesh } = load('live3dMesh');
const { LiveSceneStore, LIVE_SCENE_TOPICS } = load('liveSceneStore');
const plain = value => JSON.parse(JSON.stringify(value));

// 200 Hz ball: in from x=2.6, one bounce at x=0.6, struck at x=0, back out to x=1.5.
function rally() {
  const points = [];
  const z = x => x > .6 ? .02 + (x - .6) * (3.2 - x) * .6 : .02 + (.6 - x) * .8;
  for (let x = 2.6; x > 0; x -= .02) points.push([x, -.7, z(x)]);
  const back = [];
  for (let x = .02; x < 1.5; x += .02) back.push([x, -.8, .5 + .2 * x]);
  return [...points, ...back];
}

test('the sliding window is joined without repeats, and a finished flight stays', () => {
  const all = rally();
  let trail = [];
  for (let end = 40; end <= all.length; end += 17) trail = appendTrail(trail, [all.slice(Math.max(0, end - 90), end)]);
  trail = appendTrail(trail, [all.slice(-90)]);
  assert.deepEqual(plain(trail.map(t => t.p)), all);
  assert.equal(trail.some(t => t.gap), false);
  assert.equal(appendTrail(trail, [all.slice(-90)]), trail);
});

test('a flight in, its bounce and the return are told apart', () => {
  const shot = currentShot(appendTrail([], [rally()]));
  assert.ok(Math.abs(shot.incoming[0].p[0] - 2.6) < .05);
  assert.ok(shot.incoming[shot.incoming.length - 1].p[0] < .05);
  assert.equal(shot.bounces.length, 1);
  assert.ok(Math.abs(shot.bounces[0][0] - .6) < .03);
  assert.ok(shot.outgoing.length > 20);
  assert.equal(shot.incomingCurves.length, 2);
  assert.equal(currentShot([]), NO_SHOT);
});

test('an unseen stretch is left open', () => {
  const points = rally().filter(p => !(p[1] === -.7 && p[0] > 1.2 && p[0] < 1.6));
  const cut = points.findIndex(p => p[0] <= 1.2);
  const shot = currentShot(appendTrail([], [points.slice(0, cut), points.slice(cut)]));
  for (const curve of shot.incomingCurves)
    for (let i = 1; i < curve.length; i++) assert.ok(Math.abs(curve[i][0] - curve[i - 1][0]) < .1);
  for (const dot of trackDots(shot.incomingCurves)) assert.ok(dot[0] <= 1.25 || dot[0] >= 1.55);
});

test('smoothing removes jitter, keeps the ends and stays on the flight', () => {
  const truth = i => [2 - i * .02, -.7, .4 + i * .005 * 1.5 - 4.905 * (i * .005) ** 2];
  const noisy = Array.from({ length: 100 }, (_, i) => truth(i).map(v => v + (i % 2 ? .006 : -.006)));
  const drawn = smoothCurve(noisy);
  assert.deepEqual(plain(drawn[0]), noisy[0]);
  assert.deepEqual(plain(drawn[99]), noisy[99]);
  for (let i = 10; i < 90; i++) drawn[i].forEach((v, axis) => assert.ok(Math.abs(v - truth(i)[axis]) < .005));
});

test('table and robot are inside the view, whatever the panel shape', () => {
  for (const size of [[1410, 1480], [1410, 935], [864, 900], [1264, 842], [620, 1000]].map(([width, height]) => ({ width, height }))) {
    const camera = viewCamera(size, SHOULDER_CAMERA);
    for (const p of [[0, 0, 0], [2.74, -1.525, 0], [0, -1.525, 0], [2.74, 0, 0], [-.65, -.7, .95], [-.65, -.7, -.76]]) {
      const [x, y] = project(camera.viewProjection, p, size.width, size.height);
      assert.ok(x > 0 && x < size.width && y > 0 && y < size.height, `${size.width}x${size.height} ${p} -> ${x},${y}`);
    }
  }
});

test('a saved camera is checked before use', () => {
  assert.equal(validOrbitCamera(SHOULDER_CAMERA), SHOULDER_CAMERA);
  for (const bad of [undefined, {}, { ...SHOULDER_CAMERA, distance: NaN }, { ...SHOULDER_CAMERA, target: [0, 0] }]) assert.equal(validOrbitCamera(bad), undefined);
});

test('the Console accept-range draft is drawn only when it is on and valid', () => {
  const draft = { enabled: true, min: '-1.3', max: '-0.55', kernelMode: false };
  assert.deepEqual(plain(previewLane(draft)), [-.55, -1.3]);
  for (const off of [undefined, { ...draft, enabled: false }, { ...draft, kernelMode: true }, { ...draft, min: 'x' }, { ...draft, min: '1' }]) assert.equal(previewLane(off), undefined);
});

test('meshes are thinned without changing their size', () => {
  const box = boxMesh([0, 0, 0], [1, 1, 1]);
  const soup = [];
  for (let i = 0; i < box.positions.length; i += 9) {
    const t = [0, 3, 6].map(k => Array.from(box.positions.slice(i + k, i + k + 3)));
    const n = 24, at = (a, b) => t[0].map((v, k) => v + (t[1][k] - v) * a / n + (t[2][k] - v) * b / n);
    for (let a = 0; a < n; a++) for (let b = 0; a + b < n; b++) {
      soup.push(at(a, b), at(a + 1, b), at(a, b + 1));
      if (a + b < n - 1) soup.push(at(a + 1, b), at(a + 1, b + 1), at(a, b + 1));
    }
  }
  const stl = new ArrayBuffer(84 + soup.length / 3 * 50), view = new DataView(stl);
  view.setUint32(80, soup.length / 3, true);
  soup.forEach((p, i) => p.forEach((v, k) => view.setFloat32(84 + Math.floor(i / 3) * 50 + 12 + (i % 3) * 12 + k * 4, v, true)));
  const thin = simplifyMesh(parseBinaryStl(stl), .1);
  assert.ok(thin.triangles < soup.length / 3 / 2 && thin.triangles >= 12);
  assert.ok(Math.abs(Math.max(...thin.positions) - .5) < .05 && Math.abs(Math.min(...thin.positions) + .5) < .05);
  assert.throws(() => parseBinaryStl(new ArrayBuffer(10)));
});

test('robot parts follow their own frames, and a removed marker disappears', () => {
  const store = new LiveSceneStore();
  const q = { x: 0, y: 0, z: 0, w: 1 }, part = (id, action = 0) => ({ header: { frame_id: 'hope_live_robot/a' }, ns: 'robot', id, action,
    pose: { position: { x: 0, y: 0, z: 1 }, orientation: q }, scale: { x: 1, y: 1, z: 1 }, color: { r: 1, g: 1, b: 1, a: 1 }, mesh_resource: 'http://127.0.0.1/a.stl' });
  store.apply(LIVE_SCENE_TOPICS.robot, { markers: [part(0)] }, 1);
  assert.equal(store.items().length, 0);
  store.apply(LIVE_SCENE_TOPICS.tf, { transforms: [{ child_frame_id: 'hope_live_robot/a', transform: { translation: { x: 2, y: 3, z: 4 }, rotation: q } }] }, 1);
  assert.deepEqual(Array.from(store.items()[0].model.slice(12, 15)), [2, 3, 5]);
  store.apply(LIVE_SCENE_TOPICS.robot, { markers: [part(0, 2)] }, 1);
  assert.equal(store.items().length, 0);
});

test('the frozen-robot notice stays steady while data keeps arriving between clock ticks', () => {
  const { poseNotice, settleNotice } = load('liveTelemetry');
  const value = at => ({ timestamp_s: at / 1000, display_pose_held: true });
  const run = kindAt => {
    const shown = [];
    let notice = { shown: undefined, next: undefined, since: 0 };
    for (let at = 100000; at < 110000; at += 500) { notice = settleNotice(notice, kindAt(at), at); shown.push(notice.shown); }
    return shown;
  };
  const changes = shown => shown.filter((v, i) => i > 0 && v !== shown[i - 1]).length;
  // Telemetry every 100 ms, always a little newer than the last tick: shown once, then left alone.
  const steady = run(at => poseNotice(value(at - 30), at - 20, at));
  assert.equal(steady[steady.length - 1], 'held');
  assert.equal(changes(steady), 1);
  // A half-second gap now and then neither shows nor hides it.
  assert.equal(changes(run(at => at % 3000 === 0 ? 'held' : undefined)), 0);
  assert.equal(changes(run(at => at % 3000 === 0 ? undefined : 'held')), 1);
  // Old telemetry says nothing about the robot.
  assert.equal(poseNotice(value(100000), 100000, 102000), undefined);
});
