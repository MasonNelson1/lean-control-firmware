const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const {test} = require('node:test');

// tuning.js without a page: the link controller and the rider file.
const context = vm.createContext({TextDecoder, TextEncoder, Uint8Array, DataView, setTimeout, clearTimeout, Promise});
for (const file of ['config-protocol.js', 'tuning-score.js', 'tuning.js'])
  vm.runInContext(fs.readFileSync(path.join(__dirname, '..', file), 'utf8'), context);
const {ConfigWire, TuningPage} = vm.runInContext('({ConfigWire, TuningPage})', context);
const {commands} = ConfigWire;

const f32 = v => { const b = new Uint8Array(4); new DataView(b.buffer).setFloat32(0, v, true); return b; };
// A chair: holds values, answers Read/Set/Save, can lose replies or refuse.
function chair({values = {97: 0.2}, loseSetReplies = 0, loseAll = false, refuse = 0, dropRequests = 0} = {}) {
  const log = [];
  const link = {
    async request(command, body = new Uint8Array()) {
      const id = body.length >= 2 ? body[0] | body[1] << 8 : 0;
      log.push([command, id]);
      if (command === commands.set) {
        if (refuse) { const e = new Error('refused'); e.status = refuse; throw e; }
        if (dropRequests > 0) { dropRequests--; throw new Error('No configuration reply. Check the connection and wheelchair firmware.'); }
        values[id] = new DataView(body.buffer, body.byteOffset + 2, 4).getFloat32(0, true);
        if (loseAll || loseSetReplies-- > 0) throw new Error('No configuration reply. Check the connection and wheelchair firmware.');
        return new ConfigWire.Reader(f32(values[id]));
      }
      if (command === commands.read) {
        if (!(id in values)) { const e = new Error('unavailable'); e.status = 3; throw e; }
        return new ConfigWire.Reader(f32(values[id]));
      }
      if (command === commands.save) return new ConfigWire.Reader(new Uint8Array());
      throw new Error('unexpected command ' + command);
    }
  };
  return {link, log, values};
}
const controller = (c, mode = 'DISARM') => TuningPage.createController({link: c.link, mode: () => mode, sleep: async () => {}});
const sets = log => log.filter(([c]) => c === commands.set).length;

test('an acknowledged change is read back and saved', async () => {
  const c = chair();
  const r = await controller(c).change(97, Math.fround(0.25));
  assert.equal(r.result, 'acknowledged');
  assert.equal(r.matches, true);
  assert.equal(r.saved, 'acknowledged');
  assert.deepEqual(c.log.map(([cmd]) => cmd), [commands.set, commands.read, commands.save]);
});

test('a lost reply is settled by reading back, not by sending again', async () => {
  const c = chair({loseSetReplies: 1});
  const r = await controller(c).write(97, Math.fround(0.3));
  assert.equal(r.result, 'acknowledged');
  assert.match(r.why, /reply lost/);
  assert.equal(sets(c.log), 1);
});

test('a lost request is sent again until acknowledged', async () => {
  const c = chair({dropRequests: 2});
  const r = await controller(c).write(97, Math.fround(0.3));
  assert.equal(r.result, 'acknowledged');
  assert.equal(r.tries, 3);
  assert.ok(Math.abs(c.values[97] - 0.3) < 1e-6);
});

test('a refusal stops at once and says so', async () => {
  const c = chair({refuse: 5});
  const r = await controller(c).write(97, 0.3);
  assert.equal(r.result, 'refused');
  assert.equal(r.tries, 1);
  assert.match(r.why, /refused/);
});

test('no answer at all gives up after six tries and says so', async () => {
  const c = chair({dropRequests: 100});
  const r = await controller(c).write(97, 0.3);
  assert.equal(r.result, 'no answer');
  assert.equal(r.tries, 6);
});

test('nothing is sent outside DISARM or with stale telemetry', async () => {
  for (const mode of ['LEAN', 'REMOTE', 'ASSIST', null]) {
    const c = chair();
    const r = await controller(c, mode).change(97, 0.3);
    assert.equal(r.result, 'not sent', String(mode));
    assert.equal(c.log.length, 0);
  }
});

test('the regen limit and the bench test are never sent', async () => {
  for (const id of [110, 111]) {
    const c = chair({values: {111: 7.5}});
    const r = await controller(c).write(id, 5);
    assert.equal(r.result, 'not sent');
    assert.equal(c.log.length, 0);
  }
  assert.ok(!TuningPage.encodeRider({rider: 'x', values: {111: 7.5, 97: 0.2}}).includes('"111"'));
});

test('sending a rider file stops when the chair leaves DISARM', async () => {
  const c = chair({values: {97: 0.2, 123: 0.2}});
  let mode = 'DISARM';
  const ctl = TuningPage.createController({link: c.link, mode: () => mode, sleep: async () => {}});
  const results = await ctl.sendAll([[97, Math.fround(0.25)], [123, Math.fround(0.3)]], () => { mode = 'LEAN'; });
  assert.equal(results.length, 2);
  assert.equal(results[1][1].result, 'not sent');
  assert.ok(Math.abs(c.values[123] - 0.2) < 1e-6);
});

test('rider files round-trip and refuse anything outside the routine', () => {
  const text = TuningPage.encodeRider({rider: 'Parker', values: {97: Math.fround(0.25), 30: [0.5, 0.25], 92: Math.fround(1.88)}, weight: 655, choices: []});
  const back = TuningPage.decodeRider(text);
  assert.equal(back.rider, 'Parker');
  assert.equal(back.values[97], Math.fround(0.25));
  assert.deepEqual(Array.from(back.values[30]), [0.5, 0.25]); // an array from the vm's realm
  const data = JSON.parse(text);
  assert.throws(() => TuningPage.decodeRider(JSON.stringify({...data, values: {111: 5}})), /never changes/);
  assert.throws(() => TuningPage.decodeRider(JSON.stringify({...data, values: {10: 5}})), /not part of the routine/);
  assert.throws(() => TuningPage.decodeRider(JSON.stringify({...data, values: {97: 9}})), /from 0 to 3/);
  assert.throws(() => TuningPage.decodeRider('{"format":"lean-config"}'), /Not a rider file/);
  assert.equal(TuningPage.riderFileName('Mason N.', new Date('2026-12-08T20:00:00Z')), 'lean-rider-mason-n-2026-12-08.json');
});

test('every rider setting has the wire type the firmware declares (DriveSettings.cpp)', () => {
  const source = fs.readFileSync(path.join(__dirname, '..', '..', 'src', 'config', 'DriveSettings.cpp'), 'utf8');
  for (const id of vm.runInContext('TuningScore.riderSettings', context)) {
    const k = TuningPage.known[id];
    assert.ok(k, `known ${id}`);
    if (id === 70) { assert.ok(source.includes('PidProfile normalPid(normal, 70,'), 'the low-speed time constant is the first PID field'); continue; }
    const kind = k.type === ConfigWire.types.profile ? 'ProfileField<2>' : 'ConfigField<float>';
    const line = source.split(/\r?\n/).find(l => l.includes(`(registry(), ${id},`));
    assert.ok(line && line.includes(kind), `setting ${id} is a ${kind}`);
  }
});
