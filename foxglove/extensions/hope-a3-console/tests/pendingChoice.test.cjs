const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const { choiceConfirmed, fieldReplyLimitMs, isPendingChoice } = require('./loadSource.cjs')('pendingChoice');

test('a clicked choice stays pending until the robot reads back that exact value', () => {
  const pending = { kind: 'policy', value: 'model205000' };
  assert.equal(choiceConfirmed(pending, {}), false);
  assert.equal(choiceConfirmed(pending, { policy: 'model196000', ball: 'model205000' }), false);
  assert.equal(choiceConfirmed(pending, { policy: 'model205000' }), true);
});
test('only the clicked button is marked', () => {
  const pending = { kind: 'ball', value: 'ppq002' };
  assert.equal(isPendingChoice(pending, 'ball', 'ppq002'), true);
  assert.equal(isPendingChoice(pending, 'ball', 'ppq004'), false);
  assert.equal(isPendingChoice(pending, 'policy', 'ppq002'), false);
  assert.equal(isPendingChoice(undefined, 'ball', 'ppq002'), false);
});
test('pending never replaces the selected state that comes from the robot', () => {
  const source = fs.readFileSync(path.join(__dirname, '../src/HopeA3Console.tsx'), 'utf8');
  assert.match(source, /aria-pressed=\{ballDisplay\.value === model\.value\}/);
  assert.match(source, /const selected = field\?\.policy_model === row\.model;/);
});
test('a lost robot reply releases the Setup controls', () => {
  for (const op of ['set_policy_model', 'set_ball_model', 'set_mode', 'set_base_tilt']) { assert.equal(fieldReplyLimitMs(op), 15000); }
  for (const op of ['upload_csv', 'record_on', 'reconnect_mocap']) { assert.equal(fieldReplyLimitMs(op), 90000); }
  const source = fs.readFileSync(path.join(__dirname, '../src/HopeA3Console.tsx'), 'utf8');
  assert.match(source, /timeoutAfter\(fieldReplyLimitMs\(String\(payload\.op\)\)\)/);
});
test('configuration edits never lock the Setup choices, a save in progress does', () => {
  const source = fs.readFileSync(path.join(__dirname, '../src/HopeA3Console.tsx'), 'utf8');
  const lock = source.match(/const assetEditable =[^;]*;/)[0];
  assert.doesNotMatch(lock, /configTouched/);
  assert.match(lock, /awaitingConfig == undefined && busy\.applyLifecycleConfig !== true/);
});
