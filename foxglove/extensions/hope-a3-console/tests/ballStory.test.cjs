const test = require('node:test');
const assert = require('node:assert/strict');
const load = require('./loadSource.cjs');
const { ballStory, readable, rememberPlay, strikeWords } = load('ballStory');
const { createTranslator } = load('i18n');
const zh = createTranslator('zh'), en = createTranslator('en');
const snapshot = (play = {}, extra = {}) => ({ timestamp_s: 1, session_id: 'a', generation: 3, shot: 3, robot_available: true,
  robot_age_ms: 5, play_state_age_ms: 10, target_xyz: null, frozen: null, policy_frozen: null, ...extra,
  play_state: play && { state: 'INVALID', reason: 'startup', observation_missing: false, forwarding: false, ...play } });
const tell = (value, memory, t = zh) => ballStory(value, memory, t);

test('each flight is one sentence, and the detail says what is known about it', () => {
  const coming = tell(snapshot({ state: 'OPPONENT_RALLY', reason: 'observed_incoming_return', forwarding: true }));
  assert.deepEqual([coming.tone, coming.title, coming.detail], ['incoming', '来球：对方打回来', '正在算击球点']);
  const ready = tell(snapshot({ state: 'OPPONENT_SERVE', reason: 'x' }, { target_xyz: [0, -1, .2] }));
  assert.deepEqual([ready.title, ready.detail], ['来球：对方发球', '击球点已算出']);
  const out = tell(snapshot({ state: 'RALLY', reason: 'observed_racket_return', receiver_bounces: 0 }));
  assert.deepEqual([out.tone, out.title, out.detail], ['outgoing', '我方打出，飞向对方', '还没落台']);
  assert.equal(tell(snapshot({ state: 'RALLY', reason: 'x', receiver_bounces: 1 })).detail, '已落在对方台面');
  assert.match(out.raw, /RALLY · observed_racket_return/);
});

test('waiting, stopped and missing data are not shown as a flight', () => {
  const theirs = tell(snapshot({ state: 'OPPONENT_SERVE', reason: 'waiting_for_ball', receive_armed: true, observation_missing: true }));
  assert.deepEqual([theirs.tone, theirs.title, theirs.detail], ['idle', '等对方发球', '还没看到球']);
  assert.equal(tell(snapshot({ state: 'SERVE', reason: 'waiting_for_launch', serve_armed: true })).title, '等我方发球');
  assert.equal(tell(snapshot({ state: 'RALLY', local_stopped: true })).title, '已停止接球');
  assert.equal(tell(undefined).title, '没有数据');
  assert.equal(tell(snapshot(null)).title, '还没有球的判断');
  assert.equal(tell(snapshot({ state: 'RALLY' }, { play_state_age_ms: 1500 })).title, '还没有球的判断');
  assert.equal(tell(snapshot()).title, '等球');
});

test('losing an incoming ball stands out; losing one after our hit does not', () => {
  assert.equal(tell(snapshot({ state: 'OPPONENT_RALLY', observation_missing: true })).tone, 'lost');
  const after = tell(snapshot({ state: 'RALLY', observation_missing: true, receiver_bounces: 1 }));
  assert.deepEqual([after.tone, after.title, after.detail], ['idle', '看不到球', '刚才：我方打出，已落在对方台面']);
});

test('the end of a point names whose ball it was', () => {
  const ended = (from, reason) => {
    const memory = rememberPlay(undefined, snapshot({ state: from, reason: 'x' }));
    const value = snapshot({ state: 'INVALID', reason });
    return tell(value, rememberPlay(memory, value)).title;
  };
  assert.equal(ended('RALLY', 'no_receiver_bounce'), '我方的球出界');
  assert.equal(ended('OPPONENT_RALLY', 'missed_table_or_return'), '对方的球出界');
  assert.equal(ended('RALLY', 'net_rebound'), '我方的球没过网');
  assert.equal(ended('OPPONENT_SERVE', 'return_bounced_on_striker_side'), '对方的球没过网');
  assert.equal(ended('OPPONENT_RALLY', 'second_receiver_bounce'), '我方没接到');
  assert.equal(ended('RALLY', 'second_receiver_bounce'), '对方没接到');
  assert.equal(ended('RALLY', 'held_ball'), '球停住了');
  // Opened in the middle of a point: never guess whose ball it was.
  assert.equal(tell(snapshot({ state: 'INVALID', reason: 'no_receiver_bounce' })).title, '这一球结束');
});

test('the last strike survives the next ball but not a new session', () => {
  const struck = snapshot({ state: 'RALLY' }, { policy_frozen: { generation: 3, timestamp_s: 1, racket_xyz: [0, 0, 0], delta_xyz: [-.049, .041, -.005], sample_age_ms: 8.7 } });
  const memory = rememberPlay(undefined, struck);
  const next = rememberPlay(memory, { ...snapshot({ state: 'OPPONENT_RALLY' }), generation: 4 });
  assert.equal(next.strike.generation, 3);
  assert.equal(next.side, 'theirs');
  assert.equal(rememberPlay(next, { ...snapshot(), session_id: 'b' }).strike, undefined);
});

test('strike offsets are words seen from the robot', () => {
  const off = strikeWords([-.049, .041, -.005], zh);
  assert.equal(off.words, '靠后 49 · 偏左 41 · 偏低 5');
  assert.equal(off.totalMm.toFixed(0), '64');
  assert.equal(strikeWords([.01, -.02, .0001], en).words, '10 forward · 20 right');
  assert.equal(strikeWords([0, 0, 0], zh).words, '和目标重合');
  assert.equal(strikeWords(null, zh), undefined);
  assert.equal(strikeWords([NaN, 0, 0], zh), undefined);
});

test('table numbers are short, with a real minus and no negative zero', () => {
  assert.deepEqual([readable(-.0311, 2), readable(91.23, 0), readable(-.004, 2), readable(0, 0)], ['−0.03', '91', '0.00', '0']);
  for (const v of [null, undefined, NaN, Infinity]) assert.equal(readable(v, 2), '—');
});

test('the robot card names the mode in one word and keeps unknown modes visible', () => {
  const { liveRunnerShort } = load('liveTelemetry');
  const mode = (runner_mode, runner_age_ms = 10) => liveRunnerShort({ ...snapshot(), runner_mode, runner_age_ms }, zh);
  assert.deepEqual([mode('MOTION'), mode('SERVE'), mode('PD_STAND')], ['接球', '发球', '站立']);
  assert.equal(mode('MOTION', 1500), '状态未知');
  assert.equal(mode('UNKNOWN'), '状态未知');
  assert.equal(mode('SHADOW'), 'SHADOW');
});
